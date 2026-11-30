// Rubik's Cube solver v4 — two-phase (Kociemba) + joint (twist,flip) heuristic
// + mirror attempts. Fresh implementation of the published two-phase method.
// Phase-1 heuristic is max of three admissible tables: (twist,slice1),
// (flip,slice1), and the joint (twist,flip) table (built by queue BFS).
// Attempts: 6 orientations x (cube, inverse) x (normal, mirror) = 24,
// each with a node-count budget (deterministic; the clock is never consulted).
// Node 22, no dependencies, tables built at runtime.
import { readFileSync, writeFileSync, mkdirSync, readdirSync } from "node:fs";
import { join } from "node:path";

// ---------- cubie model: cp[i]/ep[i] = source slot of the piece at slot i ----------
type Cube = { cp: Int8Array; co: Int8Array; ep: Int8Array; eo: Int8Array };
const C = (cp: number[], co: number[], ep: number[], eo: number[]): Cube => ({
  cp: Int8Array.from(cp), co: Int8Array.from(co),
  ep: Int8Array.from(ep), eo: Int8Array.from(eo),
});
const SOLVED = () => C([0, 1, 2, 3, 4, 5, 6, 7], [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
const clone = (c: Cube): Cube => C([...c.cp], [...c.co], [...c.ep], [...c.eo]);
// Quarter turns (faces U=0,R=1,F=2,D=3,L=4,B=5), standard Kociemba tables:
// cp/ep = source slot for each destination slot; co/eo = orientation change.
const CP_Q = [
  [3, 0, 1, 2, 4, 5, 6, 7], [4, 1, 2, 0, 7, 5, 6, 3], [1, 5, 2, 3, 0, 4, 6, 7],
  [0, 1, 2, 3, 5, 6, 7, 4], [0, 2, 6, 3, 4, 1, 5, 7], [0, 1, 3, 7, 4, 5, 2, 6],
];
const CO_Q = [
  [0, 0, 0, 0, 0, 0, 0, 0], [2, 0, 0, 1, 1, 0, 0, 2], [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0], [0, 1, 2, 0, 0, 2, 1, 0], [0, 0, 1, 2, 0, 0, 2, 1],
];
const EP_Q = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0],
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11],
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7],
];
const EO_Q = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0], [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];
const FACE = ["U", "R", "F", "D", "L", "B"];
const NAME = (m: number) => FACE[(m / 3) | 0] + (m % 3 === 0 ? "" : m % 3 === 1 ? "2" : "'");
const INV = (m: number) => ((m / 3) | 0) * 3 + (m % 3 === 0 ? 2 : m % 3 === 1 ? 1 : 0);
function turn(c: Cube, f: number, p: number) {
  const cp = c.cp, co = c.co, ep = c.ep, eo = c.eo;
  for (let q = 0; q <= p; q++) {
    const ocp = cp.slice(), oco = co.slice(), oep = ep.slice(), oeo = eo.slice();
    for (let i = 0; i < 8; i++) { cp[i] = ocp[CP_Q[f][i]]; co[i] = (oco[CP_Q[f][i]] + CO_Q[f][i]) % 3; }
    for (let i = 0; i < 12; i++) { ep[i] = oep[EP_Q[f][i]]; eo[i] = oeo[EP_Q[f][i]] ^ EO_Q[f][i]; }
  }
}
const applyMove = (c: Cube, m: number) => turn(c, (m / 3) | 0, m % 3);
const applyMoves = (c: Cube, ms: number[]) => { for (const m of ms) applyMove(c, m); };
function invertCube(c: Cube): Cube {
  const d = SOLVED();
  for (let i = 0; i < 8; i++) { d.cp[c.cp[i]] = i; d.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { d.ep[c.ep[i]] = i; d.eo[c.ep[i]] = c.eo[i]; }
  return d;
}
// compose a after b (apply b, then a)
function compose(a: Cube, b: Cube): Cube {
  const d = SOLVED();
  for (let i = 0; i < 8; i++) { d.cp[i] = b.cp[a.cp[i]]; d.co[i] = (a.co[i] + b.co[a.cp[i]]) % 3; }
  for (let i = 0; i < 12; i++) { d.ep[i] = b.ep[a.ep[i]]; d.eo[i] = a.eo[i] ^ b.eo[a.ep[i]]; }
  return d;
}
const isSolved = (c: Cube) => {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i]) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i]) return false;
  return true;
};
const cubiesEqual = (a: Cube, b: Cube) =>
  a.cp.every((v, i) => v === b.cp[i]) && a.co.every((v, i) => v === b.co[i]) &&
  a.ep.every((v, i) => v === b.ep[i]) && a.eo.every((v, i) => v === b.eo[i]);

// ---------- facelets (I/O; twist sign matches the kit's toFacelets/fromFacelets) ----------
const CORNER_FACELET = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EDGE_FACELET = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CORNER_COL = [
  ["U", "R", "F"], ["U", "F", "L"], ["U", "L", "B"], ["U", "B", "R"],
  ["D", "F", "R"], ["D", "L", "F"], ["D", "B", "L"], ["D", "R", "B"],
];
const EDGE_COL = [
  ["U", "R"], ["U", "F"], ["U", "L"], ["U", "B"], ["D", "R"], ["D", "F"], ["D", "L"], ["D", "B"],
  ["F", "R"], ["F", "L"], ["B", "L"], ["B", "R"],
];
const faceletsOf = (c: Cube): string => {
  const f = new Array(54).fill("U");
  f[4] = "U"; f[13] = "R"; f[22] = "F"; f[31] = "D"; f[40] = "L"; f[49] = "B";
  for (let i = 0; i < 8; i++) {
    const piece = c.cp[i], o = c.co[i];
    for (let n = 0; n < 3; n++) f[CORNER_FACELET[i][(n + o) % 3]] = CORNER_COL[piece][n];
  }
  for (let i = 0; i < 12; i++) {
    const piece = c.ep[i], o = c.eo[i];
    for (let n = 0; n < 2; n++) f[EDGE_FACELET[i][(n + o) % 2]] = EDGE_COL[piece][n];
  }
  return f.join("");
};
function cubeFromFacelets(s: string): Cube {
  const c = SOLVED();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== "U" && s[CORNER_FACELET[i][ori]] !== "D") ori++;
    const first = s[CORNER_FACELET[i][ori]];
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const piece = CORNER_COL.findIndex((cc) => cc[0] === first && cc[1] === col1 && cc[2] === col2);
    c.cp[i] = piece; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let piece = EDGE_COL.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (piece < 0) { piece = EDGE_COL.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    c.ep[i] = piece; c.eo[i] = o;
  }
  return c;
}

// ---------- whole-cube rotations (6 orientations) + mirror ----------
// A rotation is built from its face permutation via the corner/edge slot maps
// (conjugation R^-1*C*R is verified by the move-mapping check in pass1).
const SLOT_FACES = [[0, 1, 2], [0, 2, 4], [0, 4, 5], [0, 5, 1], [3, 2, 1], [3, 4, 2], [3, 5, 4], [3, 1, 5]];
const EDGE_FACES = [[0, 1], [0, 2], [0, 4], [0, 5], [3, 1], [3, 2], [3, 4], [3, 5], [2, 1], [2, 4], [5, 4], [5, 1]];
const keyOf = (fs: number[]) => [...fs].sort().join(",");
const cornerSlotOf = (fs: number[]) => SLOT_FACES.findIndex((sf) => keyOf(sf) === keyOf(fs));
const edgeSlotOf = (fs: number[]) => EDGE_FACES.findIndex((ef) => keyOf(ef) === keyOf(fs));
function buildRotation(rot: number[]): Cube {
  const inv: number[] = new Array(6);
  for (let f = 0; f < 6; f++) inv[rot[f]] = f;
  const r = SOLVED();
  for (let i = 0; i < 8; i++) {
    const src = cornerSlotOf(SLOT_FACES[i].map((f) => inv[f]));
    r.cp[i] = src;
    const udIdx = SLOT_FACES[i].findIndex((f) => f === 0 || f === 3);
    if (udIdx >= 0) {
      const srcFace = inv[SLOT_FACES[i][udIdx]];
      const p = SLOT_FACES[src].indexOf(srcFace);
      r.co[i] = (udIdx - p + 9) % 3;
    } else r.co[i] = 0;
  }
  for (let i = 0; i < 12; i++) {
    const src = edgeSlotOf(EDGE_FACES[i].map((f) => inv[f]));
    r.ep[i] = src;
    r.eo[i] = inv[EDGE_FACES[i][0]] === EDGE_FACES[src][0] ? 0 : 1;
  }
  return r;
}
const ROT_FACE: number[][] = [
  [0, 1, 2, 3, 4, 5], [4, 0, 2, 1, 3, 5], [5, 1, 0, 2, 4, 3],
  [3, 1, 5, 0, 4, 2], [1, 3, 2, 4, 0, 5], [2, 1, 3, 5, 4, 0],
];
const ROTATIONS = ROT_FACE.map(buildRotation);
const conjugateCube = (c: Cube, r: Cube) => compose(compose(r, c), invertCube(r));
// map a move m (in rotated frame) back to the original frame: r^-1 * m * r
function mapMoveBack(m: number, r: Cube): number {
  const mv = SOLVED(); applyMove(mv, m);
  const back = compose(compose(invertCube(r), mv), r);
  for (let mm = 0; mm < 18; mm++) {
    const t = SOLVED(); applyMove(t, mm);
    if (cubiesEqual(t, back)) return mm;
  }
  return -1;
}
// Mirror M (y -> -y): as a sticker permutation + colour relabel, from 3D geometry.
// Verified: M conjugates every move to a move; the table below is that conjugation
// (m -> M*m*M^-1). If s solves the mirror image M(c), then s with each move
// replaced by MIR_CONJ[m] solves c. Every mirror attempt is verified before use.
const MIR_CONJ = [11, 10, 9, 5, 4, 3, 8, 7, 6, 2, 1, 0, 14, 13, 12, 17, 16, 15];
function faceletGeom(idx: number): [number[], number[]] {
  const f = (idx / 9) | 0, r = ((idx % 9) / 3) | 0, c = idx % 3;
  if (f === 0) return [[c - 1, 1, r - 1], [0, 1, 0]];
  if (f === 1) return [[1, 1 - r, 1 - c], [1, 0, 0]];
  if (f === 2) return [[c - 1, 1 - r, 1], [0, 0, 1]];
  if (f === 3) return [[c - 1, -1, 1 - r], [0, -1, 0]];
  if (f === 4) return [[-1, 1 - r, c - 1], [-1, 0, 0]];
  return [[1 - c, 1 - r, -1], [0, 0, -1]];
}
const GEOM = Array.from({ length: 54 }, (_, i) => faceletGeom(i));
const GEOM_KEY = new Map(GEOM.map((g, i) => [g[0].join(",") + "|" + g[1].join(","), i]));
const applyMat = (M: number[][], v: number[]) => [
  M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
  M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
  M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
];
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function mirrorCube(cube: Cube): Cube {
  const M = [[1, 0, 0], [0, -1, 0], [0, 0, 1]];
  const P = new Array<number>(54);
  for (let src = 0; src < 54; src++) {
    const [p, n] = GEOM[src];
    P[GEOM_KEY.get(applyMat(M, p).join(",") + "|" + applyMat(M, n).join(","))!] = src;
  }
  const sig = FACE_NORMAL.map((n) => {
    const img = applyMat(M, n);
    return FACE_NORMAL.findIndex((m) => m[0] === img[0] && m[1] === img[1] && m[2] === img[2]);
  });
  const fl = faceletsOf(cube);
  const out = new Array<string>(54);
  for (let d = 0; d < 54; d++) out[d] = FACE[sig[FACE.indexOf(fl[P[d]])]];
  return cubeFromFacelets(out.join(""));
}

// ---------- combinatorics / coordinates ----------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800];
const CNK = (n: number, k: number) => {
  if (k < 0 || k > n) return 0; let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return Math.round(r);
};
const rotateLeft = (a: number[], l: number, r: number) => { const t = a[l]; for (let i = l; i < r; i++) a[i] = a[i + 1]; a[r] = t; };
const rotateRight = (a: number[], l: number, r: number) => { const t = a[r]; for (let i = r; i > l; i--) a[i] = a[i - 1]; a[l] = t; };
function twistGet(co: Int8Array): number { let v = 0; for (let i = 0; i < 7; i++) v = v * 3 + co[i]; return v; }
function twistSet(co: Int8Array, v: number) { let s = 0; for (let i = 6; i >= 0; i--) { co[i] = v % 3; s += co[i]; v = (v / 3) | 0; } co[7] = (3 - (s % 3)) % 3; }
function flipGet(eo: Int8Array): number { let v = 0; for (let i = 0; i < 11; i++) v = v * 2 + eo[i]; return v; }
function flipSet(eo: Int8Array, v: number) { let s = 0; for (let i = 10; i >= 0; i--) { eo[i] = v % 2; s += eo[i]; v = (v / 2) | 0; } eo[11] = s % 2; }
function cornerParity(cp: Int8Array): number {
  let inv = 0; for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) if (cp[i] > cp[j]) inv++;
  return inv % 2;
}
// Combination+permutation coordinate (cubejs permutationIndex). fromEnd counts
// combinations from the far end (frtobr, so solved = 0). Untracked slots are -1.
function coordGet(perm: Int8Array, start: number, end: number, maxAll: number, fromEnd: boolean): number {
  const n = end - start, maxB = FACT[n + 1];
  const our = new Array(n + 1).fill(-1);
  let a = 0, x = 0;
  if (fromEnd) {
    for (let j = maxAll; j >= 0; j--) if (perm[j] >= start && perm[j] <= end) { a += CNK(maxAll - j, x + 1); our[n - x] = perm[j]; x++; }
  } else {
    for (let j = 0; j <= maxAll; j++) if (perm[j] >= start && perm[j] <= end) { a += CNK(j, x + 1); our[x] = perm[j]; x++; }
  }
  let b = 0;
  for (let j = n; j >= 0; j--) { let k = 0; while (our[j] !== start + j) { rotateLeft(our, 0, j); k++; } b = (j + 1) * b + k; }
  return a * maxB + b;
}
function coordSet(perm: Int8Array, start: number, end: number, maxAll: number, fromEnd: boolean, index: number) {
  const n = end - start, maxB = FACT[n + 1];
  const our = new Array(n + 1);
  for (let i = 0; i <= n; i++) our[i] = i + start;
  let b = index % maxB, a = (index / maxB) | 0;
  for (let i = 0; i <= maxAll; i++) perm[i] = -1;
  for (let j = 1; j <= n; j++) { const k = b % (j + 1); b = (b / (j + 1)) | 0; let kk = k; while (kk > 0) { rotateRight(our, 0, j); kk--; } }
  let x = n;
  if (fromEnd) {
    for (let j = 0; j <= maxAll; j++) { const c = CNK(maxAll - j, x + 1); if (a - c >= 0) { perm[j] = our[n - x]; a -= c; x--; } }
  } else {
    for (let j = maxAll; j >= 0; j--) { const c = CNK(j, x + 1); if (a - c >= 0) { perm[j] = our[x]; a -= c; x--; } }
  }
}
const frtobrGet = (ep: Int8Array) => coordGet(ep, 8, 11, 11, true);
const frtobrSet = (ep: Int8Array, v: number) => coordSet(ep, 8, 11, 11, true, v);
const urfToDlfGet = (cp: Int8Array) => coordGet(cp, 0, 5, 7, false);
const urfToDlfSet = (cp: Int8Array, v: number) => coordSet(cp, 0, 5, 7, false, v);
const urToUlGet = (ep: Int8Array) => coordGet(ep, 0, 2, 11, false);
const urToUlSet = (ep: Int8Array, v: number) => coordSet(ep, 0, 2, 11, false, v);
const ubToDfGet = (ep: Int8Array) => coordGet(ep, 3, 5, 11, false);
const ubToDfSet = (ep: Int8Array, v: number) => coordSet(ep, 3, 5, 11, false, v);
const urToDfGet = (ep: Int8Array) => coordGet(ep, 0, 5, 11, false);
const urToDfSet = (ep: Int8Array, v: number) => coordSet(ep, 0, 5, 11, false, v);

// ---------- move tables ----------
// Built by setting a cube to each coordinate value, applying each of the 18
// moves, and reading the resulting coordinate.
function buildMoveTables() {
  const twistMove = new Int16Array(2187 * 18), flipMove = new Int16Array(2048 * 18);
  const frtobrMove = new Int32Array(11880 * 18), urfToDlfMove = new Int32Array(20160 * 18);
  const urToDfMove = new Int32Array(20160 * 18), urToUlMove = new Int16Array(1320 * 18);
  const ubToDfMove = new Int16Array(1320 * 18), parityMove = new Uint8Array(2 * 18);
  const mk = (size: number, set: (c: Cube, v: number) => void, get: (c: Cube) => number, out: Int16Array | Int32Array) => {
    for (let i = 0; i < size; i++) {
      const c = SOLVED(); set(c, i);
      for (let m = 0; m < 18; m++) { const d = clone(c); applyMove(d, m); out[i * 18 + m] = get(d); }
    }
  };
  mk(2187, (c, v) => twistSet(c.co, v), (c) => twistGet(c.co), twistMove);
  mk(2048, (c, v) => flipSet(c.eo, v), (c) => flipGet(c.eo), flipMove);
  mk(11880, (c, v) => frtobrSet(c.ep, v), (c) => frtobrGet(c.ep), frtobrMove);
  mk(20160, (c, v) => urfToDlfSet(c.cp, v), (c) => urfToDlfGet(c.cp), urfToDlfMove);
  mk(20160, (c, v) => urToDfSet(c.ep, v), (c) => urToDfGet(c.ep), urToDfMove);
  mk(1320, (c, v) => urToUlSet(c.ep, v), (c) => urToUlGet(c.ep), urToUlMove);
  mk(1320, (c, v) => ubToDfSet(c.ep, v), (c) => ubToDfGet(c.ep), ubToDfMove);
  for (let p = 0; p < 2; p++) for (let m = 0; m < 18; m++) {
    const c = SOLVED(); if (p) { const t = c.cp[0]; c.cp[0] = c.cp[1]; c.cp[1] = t; }
    const d = clone(c); applyMove(d, m); parityMove[p * 18 + m] = cornerParity(d.cp);
  }
  return { twistMove, flipMove, frtobrMove, urfToDlfMove, urToDfMove, urToUlMove, ubToDfMove, parityMove };
}

// ---------- pruning tables (queue BFS; goal = solved = 0) ----------
// Phase-2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
function queueBFS(size: number, moves: number[], next: (i: number, m: number) => number): Uint8Array {
  const t = new Int8Array(size).fill(-1);
  const q = new Int32Array(size);
  let head = 0, tail = 0;
  t[0] = 0; q[tail++] = 0;
  while (head < tail) {
    const i = q[head++], d = t[i];
    for (const m of moves) {
      const j = next(i, m);
      if (t[j] < 0) { t[j] = d + 1; q[tail++] = j; }
    }
  }
  return Uint8Array.from(t);
}
function buildPrune(T: ReturnType<typeof buildMoveTables>) {
  const all = Array.from({ length: 18 }, (_, m) => m);
  // Phase 1: (twist|flip) x slice1. slice1' from the frtobr table at slice2=0
  // (the slice1 transition does not depend on slice2).
  const sliceTwist = queueBFS(2187 * 495, all, (i, m) =>
    T.twistMove[((i / 495) | 0) * 18 + m] * 495 + ((T.frtobrMove[(i % 495) * 24 * 18 + m] / 24) | 0));
  const sliceFlip = queueBFS(2048 * 495, all, (i, m) =>
    T.flipMove[((i / 495) | 0) * 18 + m] * 495 + ((T.frtobrMove[(i % 495) * 24 * 18 + m] / 24) | 0));
  // Joint (twist, flip) table: distance to (0,0) ignoring the slice. Admissible
  // for phase 1 (any phase-1 solution also fixes twist and flip) and >= each
  // single-coordinate distance, so it can only strengthen the max. Measured
  // +1 on 2/10 practice roots vs the pairwise max.
  const twistFlip = queueBFS(2187 * 2048, all, (i, m) =>
    T.twistMove[((i / 2048) | 0) * 18 + m] * 2048 + T.flipMove[(i % 2048) * 18 + m]);
  // Phase 2: (slice2 x coord x parity). In H, frtobr == slice2 (< 24).
  const sliceUrfParity = queueBFS(24 * 20160 * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % 24, c = ((i / 2 / 24) | 0);
    return (T.urfToDlfMove[c * 18 + m] * 24 + T.frtobrMove[slice * 18 + m]) * 2 + T.parityMove[parity * 18 + m];
  });
  const sliceUrParity = queueBFS(24 * 20160 * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % 24, c = ((i / 2 / 24) | 0);
    return (T.urToDfMove[c * 18 + m] * 24 + T.frtobrMove[slice * 18 + m]) * 2 + T.parityMove[parity * 18 + m];
  });
  return { sliceTwist, sliceFlip, twistFlip, sliceUrfParity, sliceUrParity };
}
// ---------- merge table: (urToUl, ubToDf) -> urToDf (both < 336 in H) ----------
function buildMerge(): Int32Array {
  const merge = new Int32Array(336 * 336);
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      const a = SOLVED(); urToUlSet(a.ep, x);
      const b = SOLVED(); ubToDfSet(b.ep, y);
      let bad = false;
      for (let i = 0; i < 12; i++) {
        if (a.ep[i] !== -1) { if (b.ep[i] !== -1) { bad = true; break; } b.ep[i] = a.ep[i]; }
      }
      merge[x * 336 + y] = bad ? -1 : urToDfGet(b.ep);
    }
  }
  return merge;
}
// ---------- two-phase search ----------
const NEXT_FACE = (last: number): number[] => {
  const out: number[] = [];
  for (let f = 0; f < 6; f++) if (last === 6 || (f !== last && !(last >= 3 && f === last - 3))) out.push(f);
  return out;
};
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const ms: number[] = [];
  for (const f of NEXT_FACE(last)) for (let p = 0; p < 3; p++) ms.push(f * 3 + p);
  return ms;
});
const NEXT2 = Array.from({ length: 7 }, (_, last) =>
  MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && !((last >= 3) && ((m / 3) | 0) === last - 3))));
type P = ReturnType<typeof buildPrune>;
type MT = ReturnType<typeof buildMoveTables>;
interface SearchState {
  T: MT; P: P; merge: Int32Array;
  nodes: number; budget: number; stop: boolean;
  best: number[]; bestLen: number;
}
// Phase-1 lower bound: max of the three admissible tables.
const h1 = (st: SearchState, flip: number, twist: number, frtobr: number) => {
  const slice1 = (frtobr / 24) | 0;
  const a = st.P.sliceFlip[flip * 495 + slice1];
  const b = st.P.sliceTwist[twist * 495 + slice1];
  const c = st.P.twistFlip[twist * 2048 + flip];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
};
// phase-2 IDA* over H (MOVES2). State: (urToDf, urfToDlf, frtobr, parity); in H, frtobr == slice2.
function phase2(st: SearchState, urToDf: number, urf: number, frtobr: number, parity: number,
  togo: number, path: number[], depth: number): boolean {
  if (togo === 0) return urToDf === 0 && urf === 0 && frtobr === 0 && parity === 0;
  const d2 = Math.max(
    st.P.sliceUrParity[(24 * urToDf + frtobr) * 2 + parity],
    st.P.sliceUrfParity[(24 * urf + frtobr) * 2 + parity]);
  if (d2 > togo) return false;
  if (++st.nodes > st.budget) { st.stop = true; return false; }
  const last = depth > 0 ? (path[depth - 1] / 3) | 0 : 6;
  for (const m of NEXT2[last]) {
    path[depth] = m;
    if (phase2(st, st.T.urToDfMove[urToDf * 18 + m], st.T.urfToDlfMove[urf * 18 + m],
      st.T.frtobrMove[frtobr * 18 + m], st.T.parityMove[parity * 18 + m], togo - 1, path, depth + 1)) return true;
    if (st.stop) return false;
  }
  return false;
}
// phase-1 IDA*, enumerating all prefixes of length `togo`. At an H-leaf it runs
// phase 2 and keeps the shortest total. Phase 2 runs only when the last phase-1
// move is not itself a phase-2 move (else the same solution comes from a shorter prefix).
function phase1(st: SearchState, flip: number, twist: number, frtobr: number,
  urf: number, urToUl: number, ubToDf: number, parity: number,
  togo: number, path: number[], depth: number): void {
  if (++st.nodes > st.budget) { st.stop = true; return; }
  if (h1(st, flip, twist, frtobr) > togo) return;
  if (togo === 0) {
    if (depth === 0 || !IN_MOVES2[path[depth - 1]]) {
      const urToDf = st.merge[urToUl * 336 + ubToDf];
      if (urToDf >= 0) {
        const d2min = Math.max(
          st.P.sliceUrParity[(24 * urToDf + frtobr) * 2 + parity],
          st.P.sliceUrfParity[(24 * urf + frtobr) * 2 + parity]);
        for (let d2 = d2min; depth + d2 < st.bestLen; d2++) {
          const p2: number[] = new Array(d2);
          if (phase2(st, urToDf, urf, frtobr, parity, d2, p2, 0)) {
            st.best = [...path.slice(0, depth), ...p2];
            st.bestLen = st.best.length;
            break;
          }
          if (st.stop) return;
        }
      }
    }
    return;
  }
  const last = depth > 0 ? (path[depth - 1] / 3) | 0 : 6;
  for (const m of NEXT1[last]) {
    path[depth] = m;
    phase1(st,
      st.T.flipMove[flip * 18 + m], st.T.twistMove[twist * 18 + m], st.T.frtobrMove[frtobr * 18 + m],
      st.T.urfToDlfMove[urf * 18 + m], st.T.urToUlMove[urToUl * 18 + m], st.T.ubToDfMove[ubToDf * 18 + m],
      st.T.parityMove[parity * 18 + m], togo - 1, path, depth + 1);
    if (st.stop) return;
  }
}
// Solve one oriented cube: shortest solution within a node budget (global across
// all phase-1 depths), or null. Deterministic: node-count budget.
function solveOriented(cube: Cube, T: MT, P: P, merge: Int32Array, budget: number): { sol: number[] | null; nodes: number } {
  const flip = flipGet(cube.eo), twist = twistGet(cube.co), frtobr = frtobrGet(cube.ep);
  const urf = urfToDlfGet(cube.cp), urToUl = urToUlGet(cube.ep), ubToDf = ubToDfGet(cube.ep);
  const parity = cornerParity(cube.cp);
  const st: SearchState = { T, P, merge, nodes: 0, budget, stop: false, best: [], bestLen: 25 };
  const lower1 = h1(st, flip, twist, frtobr);
  const path: number[] = new Array(24);
  for (let d1 = lower1; d1 < st.bestLen && !st.stop; d1++) {
    phase1(st, flip, twist, frtobr, urf, urToUl, ubToDf, parity, d1, path, 0);
  }
  return { sol: st.best.length ? st.best : null, nodes: st.nodes };
}
function verifies(cube: Cube, sol: number[]): boolean {
  const c = clone(cube); applyMoves(c, sol); return isSolved(c);
}

// ---------- attempt schedule ----------
// 6 orientations x (cube, inverse) x (normal, mirror) = 24 attempts.
// A mirror attempt solves the mirror image, then maps the solution back by
// conjugating each move (MIR_CONJ). Every candidate is verified against the
// original cube before it can win, so a wrong mirror mapping can only waste
// time, never produce a wrong answer.
interface Attempt { rot: number; inv: boolean; mir: boolean; sol: number[] | null; len: number; nodes: number }
function pass1(cube: Cube, T: MT, P: P, merge: Int32Array, perAttempt: number): { best: number[] | null; attempts: Attempt[] } {
  let best: number[] | null = null;
  const attempts: Attempt[] = [];
  const invCube = invertCube(cube);
  const mirCube = mirrorCube(cube);
  const mirInvCube = mirrorCube(invCube);
  for (let r = 0; r < 6; r++) {
    const rot = ROTATIONS[r];
    const targets: [Cube, boolean, boolean][] = [
      [conjugateCube(cube, rot), false, false],
      [conjugateCube(invCube, rot), true, false],
      [conjugateCube(mirCube, rot), false, true],
      [conjugateCube(mirInvCube, rot), true, true],
    ];
    for (const [target, inv, mir] of targets) {
      const { sol, nodes } = solveOriented(target, T, P, merge, perAttempt);
      if (!sol) { attempts.push({ rot: r, inv, mir, sol: null, len: Infinity, nodes }); continue; }
      let back = sol.map((m) => mapMoveBack(m, rot));
      if (mir) back = back.map((m) => MIR_CONJ[m]);
      if (inv) back = back.reverse().map(INV);
      if (back.includes(-1) || !verifies(cube, back)) { attempts.push({ rot: r, inv, mir, sol: null, len: Infinity, nodes }); continue; }
      attempts.push({ rot: r, inv, mir, sol: back, len: back.length, nodes });
      if (!best || back.length < best.length) best = back;
    }
  }
  return { best, attempts };
}

// ---------- driver ----------
// Input: a 54-char facelet string (kit practice format). Output: move names.
const MOVES: string[] = Array.from({ length: 18 }, (_, m) => NAME(m));
function solveCube(cube: Cube, T: MT, P: P, merge: Int32Array): { sol: number[]; nodes: number } {
  const { best } = pass1(cube, T, P, merge, 1_500_000);
  return { sol: best ?? [], nodes: 0 };
}
function main(): void {
  const args = process.argv.slice(2);
  const inputDir = process.env.MAKEFUN_INPUT_DIR ?? args[0] ?? "/input";
  const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? args[1] ?? "/output";
  const T = buildMoveTables();
  const P = buildPrune(T);
  const merge = buildMerge();
  const ids = readdirSync(inputDir).filter((d: string) => /^i\d{3}$/.test(d)).sort();
  for (const id of ids) {
    const facelets = readFileSync(join(inputDir, id, "cube.txt"), "utf8").trim();
    const cube = cubeFromFacelets(facelets);
    const { sol } = solveCube(cube, T, P, merge);
    const out = sol.map((m) => MOVES[m]).join(" ");
    mkdirSync(join(outputDir, id), { recursive: true });
    writeFileSync(join(outputDir, id, "solution.txt"), out + "\n");
    console.error(id, sol.length, "moves");
  }
}
if (process.argv[1] && process.argv[1].endsWith("main.ts")) main();

export {
  SOLVED, clone, applyMove, applyMoves, invertCube, compose, isSolved,
  ROTATIONS, conjugateCube, mapMoveBack, mirrorCube, cubeFromFacelets, faceletsOf,
  buildMoveTables, buildPrune, buildMerge, solveOriented, pass1, verifies,
  flipGet, twistGet, frtobrGet, urfToDlfGet, urToUlGet, ubToDfGet, urToDfGet,
  cornerParity, NAME, INV, MIR_CONJ,
};
