import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import { Document, NodeIO } from '@gltf-transform/core';

const require = createRequire(import.meta.url);
const __dirname = path.dirname(fileURLToPath(import.meta.url));
const APP_ROOT = path.resolve(__dirname, '..');
const WORKSPACE_ROOT = path.resolve(APP_ROOT, '..');
const MODELS_ROOT = path.join(APP_ROOT, 'public', 'models');
const CATALOG_PATH = path.join(MODELS_ROOT, 'catalog.json');

function printHelp() {
  console.log(`Usage: node scripts/convert-step.mjs [options]

Options:
  --input <dir>         Directory containing STEP files (default: ../CAD/Step Files)
  --root <stepFile>     Root assembly STEP file (default: DigitalTwinCurrent Assembly.STEP)
  --asset-id <id>       Asset identifier (default: current_assembly)
  --rev <rev>           Revision folder name (default: rev_A)
  --origin-part <file>  Part STEP whose underside centre anchors World (0,0,0)
                        (default: DigitalTwinbottomPlate.STEP for current_assembly)
  --force               Allow overwriting an existing revision output folder
  -h, --help            Show this help and exit
`);
}

function parseCliArgs(argv) {
  const args = {
    input: path.join(WORKSPACE_ROOT, 'CAD', 'Step Files'),
    root: 'DigitalTwinCurrent Assembly.STEP',
    assetId: 'current_assembly',
    rev: 'rev_A',
    originPart: null,
    force: false,
  };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a === '-h' || a === '--help') {
      printHelp();
      process.exit(0);
    } else if (a === '--force') {
      args.force = true;
    } else if (a === '--input' && argv[i + 1]) {
      args.input = path.resolve(argv[++i]);
    } else if (a === '--root' && argv[i + 1]) {
      args.root = argv[++i];
    } else if (a === '--asset-id' && argv[i + 1]) {
      args.assetId = argv[++i];
    } else if (a === '--rev' && argv[i + 1]) {
      args.rev = argv[++i];
    } else if (a === '--origin-part' && argv[i + 1]) {
      args.originPart = argv[++i];
    } else {
      throw new Error(`Unknown or incomplete argument: "${a}". Run with --help for usage.`);
    }
  }
  if (args.originPart === null && args.assetId === 'current_assembly') {
    args.originPart = 'DigitalTwinbottomPlate.STEP';
  }
  return args;
}

const CLI = parseCliArgs(process.argv.slice(2));
const STEP_DIR = CLI.input;
const ROOT_STEP_FILE = CLI.root;
const ASSET_ID = CLI.assetId;
const REVISION = CLI.rev;
const ORIGIN_PART_FILE = CLI.originPart;
const OUT_DIR = path.join(MODELS_ROOT, ASSET_ID, REVISION);

const MM_TO_M = 0.001;
const TESS_PARAMS = {
  linearUnit: 'millimeter',
  linearDeflectionType: 'bounding_box_ratio',
  linearDeflection: 0.0025,
  angularDeflection: 0.35,
};

// ---------------- Math helpers (column-major 4x4 matrices) ----------------

function vecSub(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}
function vecDot(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
function vecCross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}
function vecLen(a) {
  return Math.hypot(a[0], a[1], a[2]);
}
function vecNorm(a) {
  const l = vecLen(a);
  if (l < 1e-12) throw new Error(`Cannot normalize zero-length vector: ${a}`);
  return [a[0] / l, a[1] / l, a[2] / l];
}

function matIdentity() {
  return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

function matFromAxes(origin, axisX, axisY, axisZ) {
  return [
    axisX[0], axisX[1], axisX[2], 0,
    axisY[0], axisY[1], axisY[2], 0,
    axisZ[0], axisZ[1], axisZ[2], 0,
    origin[0], origin[1], origin[2], 1,
  ];
}

function matMul(a, b) {
  const out = new Array(16);
  for (let col = 0; col < 4; col++) {
    const b0 = b[col * 4];
    const b1 = b[col * 4 + 1];
    const b2 = b[col * 4 + 2];
    const b3 = b[col * 4 + 3];
    for (let row = 0; row < 4; row++) {
      out[col * 4 + row] =
        a[row] * b0 +
        a[4 + row] * b1 +
        a[8 + row] * b2 +
        a[12 + row] * b3;
    }
  }
  return out;
}

// Inverse of a pure rigid SE(3) matrix [R t; 0 1]
function matRigidInverse(m) {
  const r00 = m[0], r10 = m[1], r20 = m[2];
  const r01 = m[4], r11 = m[5], r21 = m[6];
  const r02 = m[8], r12 = m[9], r22 = m[10];
  const tx = m[12], ty = m[13], tz = m[14];
  return [
    r00, r01, r02, 0,
    r10, r11, r12, 0,
    r20, r21, r22, 0,
    -(r00 * tx + r10 * ty + r20 * tz),
    -(r01 * tx + r11 * ty + r21 * tz),
    -(r02 * tx + r12 * ty + r22 * tz),
    1,
  ];
}

function transformPoint(m, p) {
  return [
    m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12],
    m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
    m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14],
  ];
}

// Extract unit quaternion [x, y, z, w] from pure rotation part of column-major 4x4 matrix
function matToQuat(m) {
  const m00 = m[0], m10 = m[1], m20 = m[2];
  const m01 = m[4], m11 = m[5], m21 = m[6];
  const m02 = m[8], m12 = m[9], m22 = m[10];
  const trace = m00 + m11 + m22;
  let x, y, z, w;
  if (trace > 0) {
    const s = 0.5 / Math.sqrt(trace + 1.0);
    w = 0.25 / s;
    x = (m21 - m12) * s;
    y = (m02 - m20) * s;
    z = (m10 - m01) * s;
  } else if (m00 > m11 && m00 > m22) {
    const s = 2.0 * Math.sqrt(1.0 + m00 - m11 - m22);
    w = (m21 - m12) / s;
    x = 0.25 * s;
    y = (m01 + m10) / s;
    z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const s = 2.0 * Math.sqrt(1.0 + m11 - m00 - m22);
    w = (m02 - m20) / s;
    x = (m01 + m10) / s;
    y = 0.25 * s;
    z = (m12 + m21) / s;
  } else {
    const s = 2.0 * Math.sqrt(1.0 + m22 - m00 - m11);
    w = (m10 - m01) / s;
    x = (m02 + m20) / s;
    y = (m12 + m21) / s;
    z = 0.25 * s;
  }
  const len = Math.hypot(x, y, z, w);
  return [x / len, y / len, z / len, w / len];
}

function matFromTranslationQuat(t, q) {
  const [x, y, z, w] = q;
  const xx = x * x, yy = y * y, zz = z * z;
  const xy = x * y, xz = x * z, yz = y * z;
  const wx = w * x, wy = w * y, wz = w * z;
  return [
    1 - 2 * (yy + zz), 2 * (xy + wz),     2 * (xz - wy),     0,
    2 * (xy - wz),     1 - 2 * (xx + zz), 2 * (yz + wx),     0,
    2 * (xz + wy),     2 * (yz - wx),     1 - 2 * (xx + yy), 0,
    t[0],              t[1],              t[2],              1,
  ];
}

// ---------------- Helpers ----------------

function sha256File(filePath) {
  const buf = fs.readFileSync(filePath);
  return crypto.createHash('sha256').update(buf).digest('hex').toUpperCase();
}

function slugifyProductName(name) {
  const stripped = name.replace(/^DigitalTwin/i, '');
  const slug = stripped
    .replace(/([a-z])([A-Z])/g, '$1_$2')
    .replace(/([A-Za-z])(\d)/g, '$1_$2')
    .replace(/(\d)([A-Za-z])/g, '$1_$2')
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '_')
    .replace(/^_+|_+$/g, '');
  return slug || 'part';
}

function parseStepEntities(text) {
  const dataStart = text.indexOf('DATA;');
  const dataEnd = text.lastIndexOf('ENDSEC;');
  if (dataStart < 0 || dataEnd < 0) {
    throw new Error('Invalid STEP file: missing DATA; / ENDSEC;');
  }
  const body = text.slice(dataStart + 5, dataEnd);
  const entities = new Map();
  const re = /#(\d+)\s*=\s*([^;]*);/gs;
  let m;
  while ((m = re.exec(body)) !== null) {
    entities.set(m[1], m[2].replace(/\s+/g, ' ').trim());
  }
  return entities;
}

function parseTuple3(str) {
  const parts = str.split(',').map((s) => Number(s.trim()));
  if (parts.length !== 3 || parts.some((n) => !Number.isFinite(n))) {
    throw new Error(`Invalid 3-tuple in STEP: "${str}"`);
  }
  return parts;
}

function buildPlacementMatrix(entities, axisId) {
  const raw = entities.get(axisId);
  if (!raw) throw new Error(`Missing AXIS2_PLACEMENT_3D #${axisId}`);
  const m = raw.match(/^AXIS2_PLACEMENT_3D\s*\(\s*'[^']*'\s*,\s*#(\d+)\s*,\s*#(\d+)\s*,\s*#(\d+)\s*\)/);
  if (!m) throw new Error(`Unexpected AXIS2_PLACEMENT_3D #${axisId}: ${raw}`);

  const ptRaw = entities.get(m[1]);
  const ptM = ptRaw?.match(/^CARTESIAN_POINT\s*\(\s*'[^']*'\s*,\s*\(([^)]+)\)\s*\)/);
  if (!ptM) throw new Error(`Unexpected CARTESIAN_POINT #${m[1]}: ${ptRaw}`);

  const zRaw = entities.get(m[2]);
  const zM = zRaw?.match(/^DIRECTION\s*\(\s*'[^']*'\s*,\s*\(([^)]+)\)\s*\)/);
  if (!zM) throw new Error(`Unexpected DIRECTION #${m[2]}: ${zRaw}`);

  const xRaw = entities.get(m[3]);
  const xM = xRaw?.match(/^DIRECTION\s*\(\s*'[^']*'\s*,\s*\(([^)]+)\)\s*\)/);
  if (!xM) throw new Error(`Unexpected DIRECTION #${m[3]}: ${xRaw}`);

  const originMm = parseTuple3(ptM[1]);
  const z = vecNorm(parseTuple3(zM[1]));
  const refX = parseTuple3(xM[1]);
  const dot = vecDot(refX, z);
  const x = vecNorm(vecSub(refX, [z[0] * dot, z[1] * dot, z[2] * dot]));
  const y = vecCross(z, x);

  return matFromAxes(
    [originMm[0] * MM_TO_M, originMm[1] * MM_TO_M, originMm[2] * MM_TO_M],
    x,
    y,
    z,
  );
}

// Build whitespace-insensitive lookup because SolidWorks collapses double spaces inside STEP refs
const stepFilesOnDisk = fs.readdirSync(STEP_DIR).filter((f) => /\.STEP$/i.test(f));
const stepFileLookup = new Map();
for (const f of stepFilesOnDisk) {
  stepFileLookup.set(f, f);
  stepFileLookup.set(f.replace(/\s+/g, ' ').toLowerCase(), f);
}

function resolveStepFileName(refName) {
  const direct = stepFileLookup.get(refName);
  if (direct) return direct;
  const norm = stepFileLookup.get(refName.replace(/\s+/g, ' ').toLowerCase());
  if (norm) return norm;
  throw new Error(`Referenced STEP file not found on disk: "${refName}" in ${STEP_DIR}`);
}

function parseStepAssembly(fileName) {
  const resolvedName = resolveStepFileName(fileName);
  const fullPath = path.join(STEP_DIR, resolvedName);
  if (!fs.existsSync(fullPath)) {
    throw new Error(`Referenced STEP file not found: ${fullPath}`);
  }
  const text = fs.readFileSync(fullPath, 'utf8');
  const entities = parseStepEntities(text);

  // Extract document file names (fallback to APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT)
  const docFileNames = new Map();
  for (const [id, val] of entities) {
    const dm = val.match(/^DOCUMENT_FILE\s*\(\s*'([^']*)'/);
    if (dm && dm[1].trim()) {
      docFileNames.set(id, dm[1].trim());
    }
  }
  for (const [, val] of entities) {
    const am = val.match(/^APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT\s*\(\s*'([^']+)'\s*,.*?\(\s*#(\d+)\s*\)\s*\)/);
    if (am && !docFileNames.has(am[2])) {
      docFileNames.set(am[2], am[1].trim());
    }
  }

  // PROPERTY_DEFINITION('document property', '', #docFile)
  const propDefToDocFile = new Map();
  for (const [id, val] of entities) {
    const pm = val.match(/^PROPERTY_DEFINITION\s*\(\s*'document property'\s*,\s*'[^']*'\s*,\s*#(\d+)\s*\)/);
    if (pm) propDefToDocFile.set(id, pm[1]);
  }

  // PROPERTY_DEFINITION_REPRESENTATION(#propDef, #shapeRep) -> external STEP filename
  const shapeRepToFile = new Map();
  for (const [, val] of entities) {
    const rm = val.match(/^PROPERTY_DEFINITION_REPRESENTATION\s*\(\s*#(\d+)\s*,\s*#(\d+)\s*\)/);
    if (rm && propDefToDocFile.has(rm[1])) {
      const docId = propDefToDocFile.get(rm[1]);
      const extFile = docFileNames.get(docId);
      if (extFile) shapeRepToFile.set(rm[2], extFile);
    }
  }

  // SHAPE_REPRESENTATION names
  const shapeRepNames = new Map();
  for (const [id, val] of entities) {
    const sm = val.match(/^SHAPE_REPRESENTATION\s*\(\s*'([^']*)'/);
    if (sm) shapeRepNames.set(id, sm[1]);
  }

  // PRODUCT_DEFINITION_SHAPE -> NAUO name
  const pdsToNauo = new Map();
  const nauoNames = new Map();
  for (const [id, val] of entities) {
    const nm = val.match(/^NEXT_ASSEMBLY_USAGE_OCCURRENCE\s*\(\s*'([^']*)'/);
    if (nm) nauoNames.set(id, nm[1]);
  }
  for (const [id, val] of entities) {
    const pm = val.match(/^PRODUCT_DEFINITION_SHAPE\s*\(\s*'[^']*'\s*,\s*'[^']*'\s*,\s*#(\d+)\s*\)/);
    if (pm && nauoNames.has(pm[1])) pdsToNauo.set(id, nauoNames.get(pm[1]));
  }

  // CONTEXT_DEPENDENT_SHAPE_REPRESENTATION children
  const children = [];
  for (const [, val] of entities) {
    const cm = val.match(/^CONTEXT_DEPENDENT_SHAPE_REPRESENTATION\s*\(\s*#(\d+)\s*,\s*#(\d+)\s*\)/);
    if (!cm) continue;
    const rrRaw = entities.get(cm[1]);
    const rrM = rrRaw?.match(
      /REPRESENTATION_RELATIONSHIP\s*\(\s*'[^']*'\s*,\s*'[^']*'\s*,\s*#(\d+)\s*,\s*#(\d+)\s*\)\s*REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION\s*\(\s*#(\d+)\s*\)/,
    );
    if (!rrM) {
      throw new Error(`Unexpected REPRESENTATION_RELATIONSHIP #${cm[1]} in ${fileName}: ${rrRaw}`);
    }
    const childShapeRepId = rrM[2];
    const idtRaw = entities.get(rrM[3]);
    const idtM = idtRaw?.match(/^ITEM_DEFINED_TRANSFORMATION\s*\(\s*'[^']*'\s*,\s*'[^']*'\s*,\s*#(\d+)\s*,\s*#(\d+)\s*\)/);
    if (!idtM) {
      throw new Error(`Unexpected ITEM_DEFINED_TRANSFORMATION #${rrM[3]} in ${fileName}: ${idtRaw}`);
    }
    const tParent = buildPlacementMatrix(entities, idtM[1]);
    const tChild = buildPlacementMatrix(entities, idtM[2]);
    const childToParent = matMul(tParent, matRigidInverse(tChild));
    const childFileRaw = shapeRepToFile.get(childShapeRepId);
    if (!childFileRaw) {
      throw new Error(
        `Could not resolve external STEP file for child shape rep #${childShapeRepId} (${shapeRepNames.get(childShapeRepId)}) in ${fileName}`,
      );
    }
    const childFile = resolveStepFileName(childFileRaw);
    const nauo = pdsToNauo.get(cm[2]) ?? 'NAUO0';
    const nauoNum = Number((nauo.match(/(\d+)/) ?? ['0', '0'])[1]);
    children.push({
      nauo,
      nauoNum,
      childFile,
      name: shapeRepNames.get(childShapeRepId) ?? childFile.replace(/\.STEP$/i, ''),
      matrix: childToParent,
    });
  }

  children.sort((a, b) => a.nauoNum - b.nauoNum || a.nauo.localeCompare(b.nauo));
  const rootName = fileName.replace(/\.STEP$/i, '');
  return { fileName, rootName, children };
}

// ---------------- Walk assembly tree ----------------

const sourceHashes = {};
const nodes = [];
const assemblyCache = new Map();
const uniquePartFiles = new Set();

function recordHash(fileName) {
  if (!sourceHashes[fileName]) {
    sourceHashes[fileName] = sha256File(path.join(STEP_DIR, fileName));
  }
}

function getParsedAssembly(fileName) {
  if (!assemblyCache.has(fileName)) {
    assemblyCache.set(fileName, parseStepAssembly(fileName));
  }
  return assemblyCache.get(fileName);
}

function walkNode(fileName, parentId, nodeName, localMatrix, usedSiblingSlugs) {
  recordHash(fileName);
  const parsed = getParsedAssembly(fileName);
  const isAssembly = parsed.children.length > 0;

  let baseSlug = slugifyProductName(nodeName);
  let slug = baseSlug;
  let counter = 2;
  while (usedSiblingSlugs.has(slug)) {
    slug = `${baseSlug}_${counter++}`;
  }
  usedSiblingSlugs.add(slug);

  const id = parentId ? `${parentId}/${slug}` : slug;
  const nodeRecord = {
    id,
    name: nodeName,
    partFile: isAssembly ? null : fileName,
    parentId,
    localMatrix,
    importedMatrix: localMatrix, // Updated for root after world alignment
    children: [],
  };
  nodes.push(nodeRecord);

  if (isAssembly) {
    const childSlugs = new Set();
    for (const child of parsed.children) {
      const childNode = walkNode(child.childFile, id, child.name, child.matrix, childSlugs);
      nodeRecord.children.push(childNode.id);
    }
  } else {
    uniquePartFiles.add(fileName);
  }
  return nodeRecord;
}

// ---------------- Part tessellation via occt-import-js ----------------

function normalizeColor(c) {
  if (!Array.isArray(c) || c.length < 3) return [0.65, 0.68, 0.72];
  const needsScale = c[0] > 1.001 || c[1] > 1.001 || c[2] > 1.001;
  const s = needsScale ? 1 / 255 : 1;
  return [
    Math.min(1, Math.max(0, c[0] * s)),
    Math.min(1, Math.max(0, c[1] * s)),
    Math.min(1, Math.max(0, c[2] * s)),
  ];
}

function colorKey(rgb) {
  return rgb.map((v) => Math.round(v * 1000)).join(',');
}

function computeFaceNormal(p0, p1, p2) {
  const e1 = vecSub(p1, p0);
  const e2 = vecSub(p2, p0);
  const n = vecCross(e1, e2);
  const l = vecLen(n);
  if (l < 1e-18) return [0, 0, 1];
  return [n[0] / l, n[1] / l, n[2] / l];
}

function tessellatePart(occt, fileName) {
  const fullPath = path.join(STEP_DIR, fileName);
  const fileBuffer = new Uint8Array(fs.readFileSync(fullPath));
  const result = occt.ReadStepFile(fileBuffer, TESS_PARAMS);
  if (!result || !result.success || !Array.isArray(result.meshes) || result.meshes.length === 0) {
    throw new Error(`occt-import-js failed to tessellate ${fileName}`);
  }

  // Group triangles by RGB color so each distinct color becomes one glTF primitive
  const groups = new Map();
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  let totalTriangles = 0;

  function addTriangle(rgb, i0, i1, i2, posArr, normArr) {
    const key = colorKey(rgb);
    let grp = groups.get(key);
    if (!grp) {
      grp = { rgb, positions: [], normals: [], indices: [], vertMap: new Map() };
      groups.set(key, grp);
    }
    const idxs = [i0, i1, i2];
    const p0 = [posArr[i0 * 3] * MM_TO_M, posArr[i0 * 3 + 1] * MM_TO_M, posArr[i0 * 3 + 2] * MM_TO_M];
    const p1 = [posArr[i1 * 3] * MM_TO_M, posArr[i1 * 3 + 1] * MM_TO_M, posArr[i1 * 3 + 2] * MM_TO_M];
    const p2 = [posArr[i2 * 3] * MM_TO_M, posArr[i2 * 3 + 1] * MM_TO_M, posArr[i2 * 3 + 2] * MM_TO_M];

    for (const p of [p0, p1, p2]) {
      if (p[0] < minX) minX = p[0]; if (p[0] > maxX) maxX = p[0];
      if (p[1] < minY) minY = p[1]; if (p[1] > maxY) maxY = p[1];
      if (p[2] < minZ) minZ = p[2]; if (p[2] > maxZ) maxZ = p[2];
    }

    const fn = computeFaceNormal(p0, p1, p2);
    const pts = [p0, p1, p2];
    for (let k = 0; k < 3; k++) {
      const idx = idxs[k];
      const mapKey = `${meshIdxOffset}:${idx}`;
      let localIdx = grp.vertMap.get(mapKey);
      if (localIdx === undefined) {
        localIdx = grp.positions.length / 3;
        grp.vertMap.set(mapKey, localIdx);
        grp.positions.push(pts[k][0], pts[k][1], pts[k][2]);
        if (normArr && normArr.length >= (idx + 1) * 3) {
          const nx = normArr[idx * 3];
          const ny = normArr[idx * 3 + 1];
          const nz = normArr[idx * 3 + 2];
          const nl = Math.hypot(nx, ny, nz);
          if (nl > 1e-8) {
            grp.normals.push(nx / nl, ny / nl, nz / nl);
          } else {
            grp.normals.push(fn[0], fn[1], fn[2]);
          }
        } else {
          grp.normals.push(fn[0], fn[1], fn[2]);
        }
      }
      grp.indices.push(localIdx);
    }
    totalTriangles++;
  }

  let meshIdxOffset = 0;
  for (const mesh of result.meshes) {
    meshIdxOffset++;
    const posArr = mesh.attributes?.position?.array;
    const normArr = mesh.attributes?.normal?.array ?? null;
    const idxArr = mesh.index?.array;
    if (!posArr || !idxArr || idxArr.length < 3) continue;

    const triCount = Math.floor(idxArr.length / 3);
    const defaultRgb = normalizeColor(mesh.color);
    const assigned = new Uint8Array(triCount);

    if (Array.isArray(mesh.brep_faces)) {
      for (const face of mesh.brep_faces) {
        const start = Math.max(0, face.first | 0);
        const end = Math.min(triCount - 1, face.last | 0);
        const rgb = face.color ? normalizeColor(face.color) : defaultRgb;
        for (let t = start; t <= end; t++) {
          if (assigned[t]) continue;
          assigned[t] = 1;
          addTriangle(rgb, idxArr[t * 3], idxArr[t * 3 + 1], idxArr[t * 3 + 2], posArr, normArr);
        }
      }
    }

    for (let t = 0; t < triCount; t++) {
      if (assigned[t]) continue;
      addTriangle(defaultRgb, idxArr[t * 3], idxArr[t * 3 + 1], idxArr[t * 3 + 2], posArr, normArr);
    }
  }

  if (totalTriangles === 0) {
    throw new Error(`No triangles produced for ${fileName}`);
  }

  // Collect flat vertex array for accurate world-space bounding box checks
  const sampleVertices = [];
  for (const grp of groups.values()) {
    for (let i = 0; i < grp.positions.length; i += 3) {
      sampleVertices.push([grp.positions[i], grp.positions[i + 1], grp.positions[i + 2]]);
    }
  }

  return {
    fileName,
    groups: Array.from(groups.values()),
    triangleCount: totalTriangles,
    localBounds: { min: [minX, minY, minZ], max: [maxX, maxY, maxZ] },
    vertices: sampleVertices,
  };
}

function emptyBounds() {
  return {
    min: [Infinity, Infinity, Infinity],
    max: [-Infinity, -Infinity, -Infinity],
  };
}

function expandBounds(bounds, p) {
  if (p[0] < bounds.min[0]) bounds.min[0] = p[0];
  if (p[1] < bounds.min[1]) bounds.min[1] = p[1];
  if (p[2] < bounds.min[2]) bounds.min[2] = p[2];
  if (p[0] > bounds.max[0]) bounds.max[0] = p[0];
  if (p[1] > bounds.max[1]) bounds.max[1] = p[1];
  if (p[2] > bounds.max[2]) bounds.max[2] = p[2];
}

function boundsCenter(b) {
  return [
    (b.min[0] + b.max[0]) / 2,
    (b.min[1] + b.max[1]) / 2,
    (b.min[2] + b.max[2]) / 2,
  ];
}

function boundsToMm(b) {
  const r = (v) => Math.round(v * 1000 * 100) / 100;
  return {
    min: b.min.map(r),
    max: b.max.map(r),
  };
}

function fmtMm(v) {
  return `${(v * 1000).toFixed(2)} mm`;
}

// ---------------- Main ----------------

async function main() {
  const existingManifestPath = path.join(OUT_DIR, 'manifest.json');
  if (fs.existsSync(existingManifestPath) && !CLI.force) {
    throw new Error(
      `Revision "${ASSET_ID}@${REVISION}" already exists at ${OUT_DIR}. Never overwrite old revisions silently — pass a new --rev (e.g. --rev rev_B) or --force to regenerate.`,
    );
  }

  const t0 = Date.now();
  console.log(`Parsing assembly tree from ${ROOT_STEP_FILE} (${ASSET_ID}@${REVISION})...`);
  const rootRecord = walkNode(ROOT_STEP_FILE, null, ROOT_STEP_FILE.replace(/\.STEP$/i, ''), matIdentity(), new Set());

  const leafNodes = nodes.filter((n) => n.partFile !== null);
  console.log(`Tree walked: ${nodes.length} total nodes, ${leafNodes.length} part instances, ${uniquePartFiles.size} unique part files.`);

  if (leafNodes.length === 0) {
    throw new Error(`No part instances found in ${ROOT_STEP_FILE}.`);
  }
  if (ASSET_ID === 'current_assembly' && REVISION === 'rev_A') {
    if (leafNodes.length !== 33 || uniquePartFiles.size !== 30 || nodes.length !== 38) {
      throw new Error(
        `Unexpected rev_A assembly counts: expected 38 nodes / 33 instances / 30 unique parts, got ${nodes.length} / ${leafNodes.length} / ${uniquePartFiles.size}`,
      );
    }
  }

  console.log('Initializing occt-import-js...');
  const initOcct = require('occt-import-js');
  const occt = await initOcct();

  const partCache = new Map();
  let totalTris = 0;
  const sortedPartFiles = Array.from(uniquePartFiles).sort();
  for (let i = 0; i < sortedPartFiles.length; i++) {
    const pf = sortedPartFiles[i];
    const tess = tessellatePart(occt, pf);
    partCache.set(pf, tess);
    totalTris += tess.triangleCount;
    console.log(`  [${String(i + 1).padStart(2, ' ')}/${sortedPartFiles.length}] ${pf} -> ${tess.triangleCount} tris (${tess.groups.length} color group(s))`);
  }
  console.log(`Tessellated ${sortedPartFiles.length} unique parts (${totalTris} unique triangles).`);

  // Compute cumulative SW-frame matrices (in metres) before applying root world alignment
  const nodeById = new Map(nodes.map((n) => [n.id, n]));
  const worldSwMatrices = new Map();
  function computeWorldSw(node) {
    const parentMat = node.parentId ? worldSwMatrices.get(node.parentId) : matIdentity();
    const m = matMul(parentMat, node.localMatrix);
    worldSwMatrices.set(node.id, m);
    for (const cid of node.children) computeWorldSw(nodeById.get(cid));
  }
  computeWorldSw(rootRecord);

  // Anchor World origin: underside centre of --origin-part if found, else whole assembly bottom centre
  const originNode = ORIGIN_PART_FILE
    ? leafNodes.find((n) => n.partFile === ORIGIN_PART_FILE)
    : null;
  const originReference = originNode
    ? `Centre of underside of ${originNode.name}`
    : `Centre of underside of ${rootRecord.name}`;

  const anchorSwBounds = emptyBounds();
  if (originNode) {
    const oSwMat = worldSwMatrices.get(originNode.id);
    const oPart = partCache.get(originNode.partFile);
    for (const v of oPart.vertices) {
      expandBounds(anchorSwBounds, transformPoint(oSwMat, v));
    }
  } else {
    for (const ln of leafNodes) {
      const m = worldSwMatrices.get(ln.id);
      const p = partCache.get(ln.partFile);
      for (const v of p.vertices) {
        expandBounds(anchorSwBounds, transformPoint(m, v));
      }
    }
  }
  const cSw = [
    (anchorSwBounds.min[0] + anchorSwBounds.max[0]) / 2,
    anchorSwBounds.min[1], // underside in SW Y-up
    (anchorSwBounds.min[2] + anchorSwBounds.max[2]) / 2,
  ];

  // Root transform: Rx(+90°) maps SW (x, y, z) -> World (x, -z, y), then translate so cSw -> (0, 0, 0)
  const qRoot = [Math.SQRT1_2, 0, 0, Math.SQRT1_2];
  const tRoot = [-cSw[0], cSw[2], -cSw[1]];
  const mRoot = matFromTranslationQuat(tRoot, qRoot);
  rootRecord.localMatrix = mRoot;
  rootRecord.importedMatrix = mRoot;

  // Recompute final World-frame matrices for verification
  const worldMatrices = new Map();
  function computeWorld(node) {
    const parentMat = node.parentId ? worldMatrices.get(node.parentId) : matIdentity();
    const m = matMul(parentMat, node.localMatrix);
    worldMatrices.set(node.id, m);
    for (const cid of node.children) computeWorld(nodeById.get(cid));
  }
  computeWorld(rootRecord);

  function computeNodeWorldBounds(targetNode) {
    const b = emptyBounds();
    function visit(n) {
      if (n.partFile) {
        const mat = worldMatrices.get(n.id);
        const part = partCache.get(n.partFile);
        for (const v of part.vertices) expandBounds(b, transformPoint(mat, v));
      } else {
        for (const cid of n.children) visit(nodeById.get(cid));
      }
    }
    visit(targetNode);
    return b;
  }

  const anchorWorldBounds = computeNodeWorldBounds(originNode ?? rootRecord);
  const bpCenter = boundsCenter(anchorWorldBounds);
  const totalWorldBounds = computeNodeWorldBounds(rootRecord);
  const totalSize = vecSub(totalWorldBounds.max, totalWorldBounds.min);

  console.log(`\n--- World-frame self-verification (Z-up, origin = ${originReference}) ---`);
  console.log(`anchor bounds X: [${fmtMm(anchorWorldBounds.min[0])}, ${fmtMm(anchorWorldBounds.max[0])}] (centre ${fmtMm(bpCenter[0])})`);
  console.log(`anchor bounds Y: [${fmtMm(anchorWorldBounds.min[1])}, ${fmtMm(anchorWorldBounds.max[1])}] (centre ${fmtMm(bpCenter[1])})`);
  console.log(`anchor bounds Z: [${fmtMm(anchorWorldBounds.min[2])}, ${fmtMm(anchorWorldBounds.max[2])}]`);
  console.log(`Total assembly bounds X: [${fmtMm(totalWorldBounds.min[0])}, ${fmtMm(totalWorldBounds.max[0])}] (size ${fmtMm(totalSize[0])})`);
  console.log(`Total assembly bounds Y: [${fmtMm(totalWorldBounds.min[1])}, ${fmtMm(totalWorldBounds.max[1])}] (size ${fmtMm(totalSize[1])})`);
  console.log(`Total assembly bounds Z: [${fmtMm(totalWorldBounds.min[2])}, ${fmtMm(totalWorldBounds.max[2])}] (size ${fmtMm(totalSize[2])})`);

  for (const checkId of [
    'current_assembly/base_assembly/shaft',
    'current_assembly/base_assembly/full/output_carrier',
    'current_assembly/shoulder_assembly/gt_2_20_t',
    'current_assembly/shoulder_assembly/2020_mount_new',
    'current_assembly/shoulder_assembly',
  ]) {
    const n = nodeById.get(checkId);
    if (n) {
      const c = boundsCenter(computeNodeWorldBounds(n));
      console.log(`  centre(${n.id}) = (${fmtMm(c[0])}, ${fmtMm(c[1])}, ${fmtMm(c[2])})`);
    }
  }

  // Strict self-check assertions
  if (Math.abs(anchorWorldBounds.min[2]) > 0.0005 || Math.abs(bpCenter[0]) > 0.0005 || Math.abs(bpCenter[1]) > 0.0005) {
    throw new Error(`Anchor alignment failed: minZ=${fmtMm(anchorWorldBounds.min[2])}, cx=${fmtMm(bpCenter[0])}, cy=${fmtMm(bpCenter[1])}`);
  }
  for (let axis = 0; axis < 3; axis++) {
    if (totalSize[axis] < 0.005 || totalSize[axis] > 5.0) {
      throw new Error(`Plausibility check failed on axis ${axis}: total size = ${fmtMm(totalSize[axis])}`);
    }
  }

  // ---------------- Build glTF Document ----------------
  console.log('\nBuilding GLB...');
  const doc = new Document();
  const buffer = doc.createBuffer();
  const scene = doc.createScene('DigitalTwinCurrentAssembly');
  const materialCache = new Map();
  const gltfMeshCache = new Map();

  function getOrCreateMaterial(rgb) {
    const key = colorKey(rgb);
    let mat = materialCache.get(key);
    if (!mat) {
      mat = doc
        .createMaterial(`mat_${key}`)
        .setBaseColorFactor([rgb[0], rgb[1], rgb[2], 1])
        .setMetallicFactor(0.25)
        .setRoughnessFactor(0.55);
      materialCache.set(key, mat);
    }
    return mat;
  }

  function getOrCreateMesh(partFile) {
    let mesh = gltfMeshCache.get(partFile);
    if (!mesh) {
      const part = partCache.get(partFile);
      mesh = doc.createMesh(partFile.replace(/\.STEP$/i, ''));
      for (const grp of part.groups) {
        const posAccessor = doc
          .createAccessor()
          .setType('VEC3')
          .setArray(new Float32Array(grp.positions))
          .setBuffer(buffer);
        const normAccessor = doc
          .createAccessor()
          .setType('VEC3')
          .setArray(new Float32Array(grp.normals))
          .setBuffer(buffer);
        const idxAccessor = doc
          .createAccessor()
          .setType('SCALAR')
          .setArray(new Uint32Array(grp.indices))
          .setBuffer(buffer);
        const prim = doc
          .createPrimitive()
          .setAttribute('POSITION', posAccessor)
          .setAttribute('NORMAL', normAccessor)
          .setIndices(idxAccessor)
          .setMaterial(getOrCreateMaterial(grp.rgb));
        mesh.addPrimitive(prim);
      }
      gltfMeshCache.set(partFile, mesh);
    }
    return mesh;
  }

  const gltfNodeMap = new Map();
  for (const n of nodes) {
    const gNode = doc.createNode(n.id);
    gNode.setExtras({
      nodeId: n.id,
      displayName: n.name,
      partFile: n.partFile,
    });
    const t = [n.localMatrix[12], n.localMatrix[13], n.localMatrix[14]];
    const q = matToQuat(n.localMatrix);
    gNode.setTranslation(t);
    gNode.setRotation(q);
    if (n.partFile) {
      gNode.setMesh(getOrCreateMesh(n.partFile));
    }
    gltfNodeMap.set(n.id, gNode);
  }

  for (const n of nodes) {
    const gNode = gltfNodeMap.get(n.id);
    if (n.parentId === null) {
      scene.addChild(gNode);
    } else {
      gltfNodeMap.get(n.parentId).addChild(gNode);
    }
  }

  fs.mkdirSync(OUT_DIR, { recursive: true });
  const glbPath = path.join(OUT_DIR, 'model.glb');
  const io = new NodeIO();
  await io.write(glbPath, doc);

  const glbSize = fs.statSync(glbPath).size;
  const manifest = {
    assetId: ASSET_ID,
    revision: REVISION,
    sourceUnits: 'mm',
    sourceHashes,
    partInstanceCount: leafNodes.length,
    uniquePartCount: uniquePartFiles.size,
    worldAlignment: {
      originReference,
      swToWorldRotation: 'Rx(+90 deg): SW (x, y, z) -> World (x, -z, y), scale 0.001',
      bottomPlateBoundsMm: boundsToMm(anchorWorldBounds),
      totalAssemblyBoundsMm: boundsToMm(totalWorldBounds),
    },
    nodes: nodes.map((n) => ({
      id: n.id,
      name: n.name,
      partFile: n.partFile,
      parentId: n.parentId,
      importedMatrix: n.importedMatrix.map((v) => Math.round(v * 1e9) / 1e9),
    })),
  };

  const manifestPath = path.join(OUT_DIR, 'manifest.json');
  fs.writeFileSync(manifestPath, JSON.stringify(manifest, null, 2));

  // Upsert entry into public/models/catalog.json while preserving existing revisions
  let catalog = {
    defaultAsset: { assetId: ASSET_ID, revision: REVISION },
    assets: [],
  };
  if (fs.existsSync(CATALOG_PATH)) {
    try {
      catalog = JSON.parse(fs.readFileSync(CATALOG_PATH, 'utf8'));
    } catch {
      console.warn(`Warning: could not parse existing ${CATALOG_PATH}, recreating.`);
    }
  }
  if (!Array.isArray(catalog.assets)) catalog.assets = [];
  let assetEntry = catalog.assets.find((a) => a.assetId === ASSET_ID);
  if (!assetEntry) {
    assetEntry = { assetId: ASSET_ID, name: rootRecord.name, revisions: [] };
    catalog.assets.push(assetEntry);
  }
  const revEntry = {
    revision: REVISION,
    path: `/models/${ASSET_ID}/${REVISION}`,
    partInstanceCount: leafNodes.length,
    convertedAt: new Date().toISOString(),
  };
  const revIdx = assetEntry.revisions.findIndex((r) => r.revision === REVISION);
  if (revIdx >= 0) assetEntry.revisions[revIdx] = revEntry;
  else assetEntry.revisions.push(revEntry);
  fs.writeFileSync(CATALOG_PATH, JSON.stringify(catalog, null, 2));

  console.log(`\nWrote ${glbPath} (${(glbSize / (1024 * 1024)).toFixed(2)} MB)`);
  console.log(`Wrote ${manifestPath} (${nodes.length} nodes, ${Object.keys(sourceHashes).length} source hashes)`);
  console.log(`Updated ${CATALOG_PATH}`);
  console.log(`Done in ${((Date.now() - t0) / 1000).toFixed(2)} s.`);
}

main().catch((err) => {
  console.error('CONVERSION FAILED:', err);
  process.exit(1);
});
