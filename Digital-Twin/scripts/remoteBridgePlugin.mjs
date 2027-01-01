import { createHash } from 'node:crypto';
import { networkInterfaces } from 'node:os';

const WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11';

/**
 * Compute RFC 6455 Sec-WebSocket-Accept header value.
 * @param {string} secWebSocketKey
 * @returns {string}
 */
export function computeWsAcceptKey(secWebSocketKey) {
  return createHash('sha1').update(`${secWebSocketKey}${WS_GUID}`).digest('base64');
}

/**
 * Encode an unmasked server-to-client RFC 6455 text frame (opcode 0x1).
 * @param {string} text
 * @returns {Buffer}
 */
export function encodeWsTextFrame(text) {
  const payload = Buffer.from(text, 'utf8');
  const len = payload.length;

  let header;
  if (len < 126) {
    header = Buffer.allocUnsafe(2);
    header[0] = 0x81; // FIN + text
    header[1] = len;
  } else if (len < 65536) {
    header = Buffer.allocUnsafe(4);
    header[0] = 0x81;
    header[1] = 126;
    header.writeUInt16BE(len, 2);
  } else {
    header = Buffer.allocUnsafe(10);
    header[0] = 0x81;
    header[1] = 127;
    header.writeBigUInt64BE(BigInt(len), 2);
  }

  return Buffer.concat([header, payload]);
}

/**
 * Encode an unmasked server-to-client RFC 6455 control frame (e.g. 0x8 close, 0xA pong).
 * @param {number} opcode
 * @param {Buffer} [payloadBuf]
 * @returns {Buffer}
 */
export function encodeWsControlFrame(opcode, payloadBuf = Buffer.alloc(0)) {
  const len = Math.min(payloadBuf.length, 125);
  const header = Buffer.allocUnsafe(2);
  header[0] = 0x80 | (opcode & 0x0f);
  header[1] = len;
  return len > 0 ? Buffer.concat([header, payloadBuf.subarray(0, len)]) : header;
}

/**
 * Decode complete RFC 6455 frames from a TCP byte buffer.
 * Handles masked client frames, 7/16/64-bit payload lengths, and partial/coalesced chunks.
 * @param {Buffer} buffer
 * @returns {{ frames: Array<{ opcode: number, payload: Buffer }>, remaining: Buffer }}
 */
export function decodeWsFrames(buffer) {
  const frames = [];
  let offset = 0;

  while (offset + 2 <= buffer.length) {
    const firstByte = buffer[offset];
    const secondByte = buffer[offset + 1];
    const opcode = firstByte & 0x0f;
    const isMasked = (secondByte & 0x80) !== 0;
    let payloadLen = secondByte & 0x7f;
    let cursor = offset + 2;

    if (payloadLen === 126) {
      if (cursor + 2 > buffer.length) break;
      payloadLen = buffer.readUInt16BE(cursor);
      cursor += 2;
    } else if (payloadLen === 127) {
      if (cursor + 8 > buffer.length) break;
      const bigLen = buffer.readBigUInt64BE(cursor);
      if (bigLen > BigInt(16 * 1024 * 1024)) {
        // Guard against absurd/corrupted frames
        return { frames, remaining: Buffer.alloc(0) };
      }
      payloadLen = Number(bigLen);
      cursor += 8;
    }

    let maskKey = null;
    if (isMasked) {
      if (cursor + 4 > buffer.length) break;
      maskKey = buffer.subarray(cursor, cursor + 4);
      cursor += 4;
    }

    if (cursor + payloadLen > buffer.length) break;

    const rawPayload = buffer.subarray(cursor, cursor + payloadLen);
    const payload = Buffer.allocUnsafe(payloadLen);
    if (maskKey) {
      for (let i = 0; i < payloadLen; i++) {
        payload[i] = rawPayload[i] ^ maskKey[i & 3];
      }
    } else {
      rawPayload.copy(payload);
    }

    frames.push({ opcode, payload });
    offset = cursor + payloadLen;
  }

  return {
    frames,
    remaining: offset > 0 ? buffer.subarray(offset) : buffer,
  };
}

/**
 * Return non-internal IPv4 LAN addresses for displaying connection hints.
 * @returns {string[]}
 */
export function getLanIpv4Addresses() {
  const result = [];
  const ifaces = networkInterfaces();
  for (const entries of Object.values(ifaces)) {
    if (!entries) continue;
    for (const entry of entries) {
      if (entry.family === 'IPv4' && !entry.internal) {
        result.push(entry.address);
      }
    }
  }
  return Array.from(new Set(result));
}

function sendJson(res, status, data) {
  const body = JSON.stringify(data);
  res.writeHead(status, {
    'Content-Type': 'application/json; charset=utf-8',
    'Cache-Control': 'no-store',
  });
  res.end(body);
}

function safeWrite(socket, buf) {
  try {
    if (!socket.destroyed && socket.writable) {
      socket.write(buf);
    }
  } catch {
    // Socket closed mid-write
  }
}

/**
 * Zero-dependency Vite plugin adding a LAN WebSocket + HTTP relay for the
 * Android FK/IK Remote Controller app.
 *
 * WebSocket: ws://<host>:5173/ws/remote?role=twin|controller
 * HTTP:
 *   GET  /api/remote/info
 *   GET  /api/remote/state
 *   POST /api/remote/command
 */
export function createRemoteBridgePlugin() {
  return {
    name: 'digital-twin-remote-bridge',
    configureServer(server) {
      /** @type {Set<import('node:stream').Duplex>} */
      const twinSockets = new Set();
      /** @type {Set<import('node:stream').Duplex>} */
      const controllerSockets = new Set();
      /** @type {string | null} */
      let latestStateJson = null;

      const broadcast = (targets, text) => {
        if (targets.size === 0) return;
        const frame = encodeWsTextFrame(text);
        for (const sock of targets) {
          safeWrite(sock, frame);
        }
      };

      const readPort = () => {
        const addr = server.httpServer?.address();
        if (addr && typeof addr === 'object' && typeof addr.port === 'number') {
          return addr.port;
        }
        return server.config.server.port ?? 5173;
      };

      // HTTP middleware for /api/remote/*
      server.middlewares.use((req, res, next) => {
        const rawUrl = req.url ?? '';
        if (!rawUrl.startsWith('/api/remote/')) {
          next();
          return;
        }

        res.setHeader('Access-Control-Allow-Origin', '*');
        res.setHeader('Access-Control-Allow-Methods', 'GET, POST, OPTIONS');
        res.setHeader('Access-Control-Allow-Headers', 'Content-Type');

        if (req.method === 'OPTIONS') {
          res.writeHead(204);
          res.end();
          return;
        }

        const url = new URL(rawUrl, 'http://localhost');

        if (req.method === 'GET' && url.pathname === '/api/remote/info') {
          sendJson(res, 200, {
            protocol: 'robot-remote-v1',
            port: readPort(),
            hosts: getLanIpv4Addresses(),
            twinConnected: twinSockets.size > 0,
            controllerCount: controllerSockets.size,
          });
          return;
        }

        if (req.method === 'GET' && url.pathname === '/api/remote/state') {
          if (!latestStateJson) {
            res.writeHead(204);
            res.end();
            return;
          }
          res.writeHead(200, {
            'Content-Type': 'application/json; charset=utf-8',
            'Cache-Control': 'no-store',
          });
          res.end(latestStateJson);
          return;
        }

        if (req.method === 'POST' && url.pathname === '/api/remote/command') {
          const chunks = [];
          let total = 0;
          req.on('data', (chunk) => {
            total += chunk.length;
            if (total <= 65536) {
              chunks.push(chunk);
            }
          });
          req.on('end', () => {
            if (total > 65536) {
              sendJson(res, 413, { ok: false, error: 'Payload too large' });
              return;
            }
            const raw = Buffer.concat(chunks).toString('utf8');
            let parsed;
            try {
              parsed = JSON.parse(raw);
            } catch {
              sendJson(res, 400, { ok: false, error: 'Invalid JSON body' });
              return;
            }
            if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
              sendJson(res, 400, { ok: false, error: 'JSON body must be an object' });
              return;
            }
            broadcast(twinSockets, JSON.stringify(parsed));
            sendJson(res, 200, { ok: true, delivered: twinSockets.size });
          });
          return;
        }

        sendJson(res, 404, { ok: false, error: 'Unknown remote endpoint' });
      });

      // WebSocket upgrade handler — strictly scoped to /ws/remote so Vite HMR is untouched
      server.httpServer?.on('upgrade', (req, socket, head) => {
        const rawUrl = req.url ?? '';
        let url;
        try {
          url = new URL(rawUrl, 'http://localhost');
        } catch {
          return;
        }
        if (url.pathname !== '/ws/remote') {
          return;
        }

        const wsKey = req.headers['sec-websocket-key'];
        if (typeof wsKey !== 'string' || !wsKey) {
          socket.destroy();
          return;
        }

        const role = url.searchParams.get('role') === 'twin' ? 'twin' : 'controller';
        const acceptKey = computeWsAcceptKey(wsKey);

        socket.write(
          [
            'HTTP/1.1 101 Switching Protocols',
            'Upgrade: websocket',
            'Connection: Upgrade',
            `Sec-WebSocket-Accept: ${acceptKey}`,
            '',
            '',
          ].join('\r\n'),
        );

        const ownSet = role === 'twin' ? twinSockets : controllerSockets;
        ownSet.add(socket);

        if (role === 'controller' && latestStateJson) {
          safeWrite(socket, encodeWsTextFrame(latestStateJson));
        }

        let buf = head && head.length > 0 ? Buffer.from(head) : Buffer.alloc(0);

        const handleText = (text) => {
          const trimmed = text.trim();
          if (!trimmed) return;

          if (role === 'twin') {
            try {
              const obj = JSON.parse(trimmed);
              if (obj && typeof obj === 'object' && obj.type === 'state') {
                latestStateJson = trimmed;
              }
            } catch {
              // Forward raw string if valid text
            }
            broadcast(controllerSockets, trimmed);
          } else {
            try {
              const obj = JSON.parse(trimmed);
              if (obj && typeof obj === 'object' && obj.type === 'ping') {
                safeWrite(
                  socket,
                  encodeWsTextFrame(
                    JSON.stringify({
                      type: 'pong',
                      t: obj.t ?? Date.now(),
                    }),
                  ),
                );
                if (latestStateJson) {
                  safeWrite(socket, encodeWsTextFrame(latestStateJson));
                }
                return;
              }
            } catch {
              // Ignore malformed JSON from controller
              return;
            }
            broadcast(twinSockets, trimmed);
          }
        };

        const processBuffer = () => {
          if (buf.length === 0) return;
          const { frames, remaining } = decodeWsFrames(buf);
          buf = remaining;

          for (const frame of frames) {
            if (frame.opcode === 0x8) {
              // Close
              safeWrite(socket, encodeWsControlFrame(0x8));
              socket.end();
              return;
            }
            if (frame.opcode === 0x9) {
              // Ping -> Pong
              safeWrite(socket, encodeWsControlFrame(0xa, frame.payload));
              continue;
            }
            if (frame.opcode === 0x1) {
              handleText(frame.payload.toString('utf8'));
            }
          }
        };

        processBuffer();

        socket.on('data', (chunk) => {
          buf = buf.length === 0 ? Buffer.from(chunk) : Buffer.concat([buf, chunk]);
          processBuffer();
        });

        const cleanup = () => {
          ownSet.delete(socket);
        };
        socket.on('close', cleanup);
        socket.on('end', cleanup);
        socket.on('error', cleanup);
      });
    },
  };
}
