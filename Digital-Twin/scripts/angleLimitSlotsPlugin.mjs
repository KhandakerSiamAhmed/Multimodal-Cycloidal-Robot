import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REL_FILE_PATH = '03_CONFIGURATIONS/joints/path_angle_limit_slots.json';
const ABS_FILE_PATH = path.resolve(__dirname, '../../03_CONFIGURATIONS/joints/path_angle_limit_slots.json');
const API_PATH = '/api/config/angle-limit-slots';
const MAX_BODY_BYTES = 1024 * 1024; // 1 MB

function sendJson(res, statusCode, payload) {
  res.statusCode = statusCode;
  res.setHeader('Content-Type', 'application/json; charset=utf-8');
  res.setHeader('Cache-Control', 'no-store');
  res.end(JSON.stringify(payload, null, 2));
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    let total = 0;
    req.on('data', (chunk) => {
      total += chunk.length;
      if (total > MAX_BODY_BYTES) {
        reject(new Error('Request body exceeds 1 MB limit.'));
        req.destroy();
        return;
      }
      chunks.push(chunk);
    });
    req.on('end', () => resolve(Buffer.concat(chunks).toString('utf8')));
    req.on('error', reject);
  });
}

function attachMiddleware(middlewares) {
  middlewares.use(API_PATH, async (req, res, next) => {
    const method = (req.method || 'GET').toUpperCase();
    if (method === 'GET') {
      try {
        if (!existsSync(ABS_FILE_PATH)) {
          sendJson(res, 200, {
            schemaVersion: 1,
            updatedAt: null,
            slots: [],
            exists: false,
            filePath: REL_FILE_PATH,
          });
          return;
        }
        const raw = JSON.parse(readFileSync(ABS_FILE_PATH, 'utf8'));
        const slots = Array.isArray(raw?.slots) ? raw.slots : [];
        sendJson(res, 200, {
          schemaVersion: 1,
          updatedAt: typeof raw?.updatedAt === 'string' ? raw.updatedAt : null,
          slots,
          exists: true,
          filePath: REL_FILE_PATH,
        });
      } catch (err) {
        sendJson(res, 500, {
          ok: false,
          error: err instanceof Error ? err.message : String(err),
        });
      }
      return;
    }

    if (method === 'PUT') {
      try {
        const text = await readBody(req);
        const raw = JSON.parse(text);
        if (!raw || typeof raw !== 'object' || raw.schemaVersion !== 1 || !Array.isArray(raw.slots)) {
          sendJson(res, 400, {
            ok: false,
            error: 'Invalid payload: expected { schemaVersion: 1, slots: [...] }.',
          });
          return;
        }
        const out = {
          schemaVersion: 1,
          updatedAt:
            typeof raw.updatedAt === 'string' ? raw.updatedAt : new Date().toISOString(),
          slots: raw.slots,
        };
        mkdirSync(path.dirname(ABS_FILE_PATH), { recursive: true });
        writeFileSync(ABS_FILE_PATH, `${JSON.stringify(out, null, 2)}\n`, 'utf8');
        sendJson(res, 200, {
          ok: true,
          count: out.slots.length,
          filePath: REL_FILE_PATH,
        });
      } catch (err) {
        sendJson(res, 400, {
          ok: false,
          error: err instanceof Error ? err.message : String(err),
        });
      }
      return;
    }

    if (method === 'OPTIONS') {
      res.statusCode = 204;
      res.end();
      return;
    }

    if (method !== 'GET' && method !== 'PUT') {
      sendJson(res, 405, { ok: false, error: `Method ${method} not allowed.` });
      return;
    }
    next();
  });
}

/**
 * Zero-dependency Vite plugin persisting Pick & Place joint angle limit slots
 * to `03_CONFIGURATIONS/joints/path_angle_limit_slots.json`.
 */
export function createAngleLimitSlotsPlugin() {
  return {
    name: 'angle-limit-slots-storage',
    configureServer(server) {
      attachMiddleware(server.middlewares);
    },
    configurePreviewServer(server) {
      attachMiddleware(server.middlewares);
    },
  };
}
