// Rubik's Cube solver: two-phase (Kociemba) search, written from scratch.
// Node 22, no dependencies, no network, no clock, no randomness.
// Deterministic: fixed move order and fixed node budgets per cube.
//
// Cube model: 8 corners (permutation + orientation 0-2) and 12 edges
// (permutation + orientation 0-1). Corners URF UFL ULB UBR DFR DLF DBL DRB,
// edges UR UF UL UB DR DF DL DB FR FL BL BR. A move is face*3+power with
// faces U R F D L B and power 0 = quarter clockwise, 1 = half, 2 = quarter
// counter-clockwise (half-turn metric: every move costs 1).
//
// Phase 1 reaches subgroup H (corners oriented, edges oriented, the four
// UD-slice edges FR FL BL BR inside the UD slice) with all 18 moves.
// Phase 2 solves from inside H with {U,U2,U',D,D2,D',R2,L2,F2,B2}.
// Both phases are IDA* over pruning tables built at startup by BFS from
// the solved coordinate. The pruning is strengthened with combined tables:
// phase 1 uses (corner twist, edge flip) together, phase 2 uses
// (corner perm, slice perm) and (edge perm, slice perm) together.
// Work is budgeted in nodes, never in wall time.

import { chmodSync, mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model

const FACES = 'URFDLB';

// The six quarter turns as cubie permutations / orientation deltas.
// cp[to] = cubie that moves into position `to`; co[to] added (mod 3);
// ep/eo likewise (mod 2). Derived from the cube geometry.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// Kociemba facelet order: faces U R F D L B, nine facelets each.
const fidx = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fidx('U', 9), fidx('R', 1), fidx('F', 3)], [fidx('U', 7), fidx('F', 1), fidx('L', 3)],
  [fidx('U', 1), fidx('L', 1), fidx('B', 3)], [fidx('U', 3), fidx('B', 1), fidx('R', 3)],
  [fidx('D', 3), fidx('F', 9), fidx('R', 7)], [fidx('D', 1), fidx('L', 9), fidx('F', 7)],
  [fidx('D', 7), fidx('B', 9), fidx('L', 7)], [fidx('D', 9), fidx('R', 9), fidx('B', 7)],
];
const EDGE_FACELET = [
  [fidx('U', 6), fidx('R', 2)], [fidx('U', 8), fidx('F', 2)], [fidx('U', 4), fidx('L', 2)], [fidx('U', 2), fidx('B', 2)],
  [fidx('D', 6), fidx('R', 8)], [fidx('D', 2), fidx('F', 8)], [fidx('D', 4), fidx('L', 8)], [fidx('D', 8), fidx('B', 8)],
  [fidx('F', 6), fidx('R', 4)], [fidx('F', 4), fidx('L', 6)], [fidx('B', 6), fidx('L', 4)], [fidx('B', 4), fidx('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// A cubie state: cp/co (8), ep/eo (12). Solved = identity, all orientations 0.
function solvedState() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
           ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneState(s) {
  return { cp: s.cp.slice(), co: s.co.slice(), ep: s.ep.slice(), eo: s.eo.slice() };
}
function isSolved(s) {
  for (let i = 0; i < 8; i++) if (s.cp[i] !== i || s.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (s.ep[i] !== i || s.eo[i] !== 0) return false;
  return true;
}
// Apply move m (face*3+power) to state s, in place.
function applyMove(s, m) {
  const mv = BASIC[(m / 3) | 0];
  const times = (m % 3) + 1;
  for (let t = 0; t < times; t++) {
    const ncp = new Array(8); const nco = new Array(8);
    const nep = new Array(12); const neo = new Array(12);
    for (let i = 0; i < 8; i++) { ncp[i] = s.cp[mv.cp[i]]; nco[i] = (s.co[mv.cp[i]] + mv.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { nep[i] = s.ep[mv.ep[i]]; neo[i] = s.eo[mv.ep[i]] ^ mv.eo[i]; }
    s.cp = ncp; s.co = nco; s.ep = nep; s.eo = neo;
  }
}
function applyMoves(s, moves) { for (const m of moves) applyMove(s, m); return s; }

// Parse a 54-letter facelet string into a cubie state, or null if invalid.
function fromFacelets(str) {
  if (typeof str !== 'string' || !/^[URFDLB]{54}$/.test(str)) return null;
  for (let i = 0; i < 6; i++) if (str[9 * i + 4] !== FACES[i]) return null;
  const s = solvedState();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && str[CORNER_FACELET[i][ori]] !== 'U' && str[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = str[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = str[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === str[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    s.cp[i] = j; s.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = str[EDGE_FACELET[i][0]];
    const b = str[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    s.ep[i] = j; s.eo[i] = o;
  }
  return s;
}

// ------------------------------------------------------- coordinate encodings

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
// Binomial coefficients C(n,k), n <= 12, k <= 4.
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([1, 0, 0, 0, 0]);
  for (let k = 1; k <= 4; k++) CNK[n][k] = n < k ? 0 : CNK[n - 1][k - 1] + CNK[n - 1][k];
}
// Popcount for values < 256.
const POP = new Uint8Array(256);
for (let i = 1; i < 256; i++) POP[i] = POP[i >> 1] + (i & 1);

// Permutation (values 0..n-1) <-> Lehmer index.
function permToIndex(p) {
  let idx = 0;
  let used = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    const v = p[i];
    const c = v - POP[used & ((1 << v) - 1)];
    idx = idx * (n - i) + c;
    used |= 1 << v;
  }
  return idx;
}
function indexToPerm(idx, n, out) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = n - 1; i >= 0; i--) {
    const f = FACT[i];
    const c = (idx / f) | 0;
    idx -= c * f;
    out[n - 1 - i] = avail.splice(c, 1)[0];
  }
  return out;
}

// Slice-edge positions (sorted, 4 of 12) <-> rank 0..494.
function sliceRank(pos) { return CNK[pos[0]][1] + CNK[pos[1]][2] + CNK[pos[2]][3] + CNK[pos[3]][4]; }
function sliceUnrank(r) {
  const pos = [0, 0, 0, 0];
  let rem = r;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (CNK[p + 1][k] <= rem) p++;
    pos[k - 1] = p;
    rem -= CNK[p][k];
  }
  return pos;
}
const SLICE_SOLVED = sliceRank([8, 9, 10, 11]); // 494: the top rank, reached only when all four UD-slice edges sit in the last four positions

// Phase-1 coordinates of a cubie state: twist 0..2186, flip 0..2047, slice 0..494.
function coords1(s) {
  let tw = 0; for (let i = 6; i >= 0; i--) tw = tw * 3 + s.co[i];
  let fl = 0; for (let i = 10; i >= 0; i--) fl = fl * 2 + s.eo[i];
  const pos = [];
  for (let i = 0; i < 12; i++) if (s.ep[i] >= 8) pos.push(i);
  return [tw, fl, sliceRank(pos)];
}
// Phase-2 coordinates: corner perm 0..40319, non-slice edge perm 0..40319, slice perm 0..23.
function coords2(s) {
  const cpI = permToIndex(s.cp);
  const epI = permToIndex(s.ep.slice(0, 8));
  const slI = permToIndex([s.ep[8] - 8, s.ep[9] - 8, s.ep[10] - 8, s.ep[11] - 8]);
  return [cpI, epI, slI];
}

// ------------------------------------------------------------- tables (build)

let TW_M, FL_M, SL_M;       // phase-1 move tables (18 moves)
let SP;                     // phase-1 slice pruning table
let TF;                     // phase-1 combined (twist, flip) pruning table
let CP_M, EP_M, SL2_M;      // phase-2 move tables (10 moves)
let CP_SL, EP_SL;           // phase-2 combined (perm, slice) pruning tables

// Phase-2 moves: U U2 U' D D2 D' R2 L2 F2 B2.
const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const P2F = [0, 0, 0, 3, 3, 3, 1, 4, 2, 5];

function buildTables() {
  // Twist move table: 2187 x 18.
  TW_M = new Uint16Array(2187 * 18);
  {
    const co = new Array(8);
    for (let idx = 0; idx < 2187; idx++) {
      let v = idx; let sum = 0;
      for (let i = 0; i < 7; i++) { co[i] = v % 3; sum += co[i]; v = (v / 3) | 0; }
      co[7] = (3 - (sum % 3)) % 3;
      for (let m = 0; m < 18; m++) {
        const mv = BASIC[(m / 3) | 0];
        let cur = co;
        for (let t = 0; t <= m % 3; t++) {
          const nc = new Array(8);
          for (let i = 0; i < 8; i++) nc[i] = (cur[mv.cp[i]] + mv.co[i]) % 3;
          cur = nc;
        }
        let e = 0; for (let i = 6; i >= 0; i--) e = e * 3 + cur[i];
        TW_M[idx * 18 + m] = e;
      }
    }
  }
  // Flip move table: 2048 x 18.
  FL_M = new Uint16Array(2048 * 18);
  {
    const eo = new Array(12);
    for (let idx = 0; idx < 2048; idx++) {
      let v = idx; let sum = 0;
      for (let i = 0; i < 11; i++) { eo[i] = v % 2; sum += eo[i]; v = (v / 2) | 0; }
      eo[11] = sum % 2;
      for (let m = 0; m < 18; m++) {
        const mv = BASIC[(m / 3) | 0];
        let cur = eo;
        for (let t = 0; t <= m % 3; t++) {
          const ne = new Array(12);
          for (let i = 0; i < 12; i++) ne[i] = cur[mv.ep[i]] ^ mv.eo[i];
          cur = ne;
        }
        let e = 0; for (let i = 10; i >= 0; i--) e = e * 2 + cur[i];
        FL_M[idx * 18 + m] = e;
      }
    }
  }
  // Slice move table: 495 x 18.
  SL_M = new Uint16Array(495 * 18);
  for (let r = 0; r < 495; r++) {
    const pos = sliceUnrank(r);
    let mask = 0;
    for (const p of pos) mask |= 1 << p;
    for (let m = 0; m < 18; m++) {
      const mv = BASIC[(m / 3) | 0];
      let cur = mask;
      for (let t = 0; t <= m % 3; t++) {
        let nm = 0;
        for (let to = 0; to < 12; to++) if (cur & (1 << mv.ep[to])) nm |= 1 << to;
        cur = nm;
      }
      const ps = [];
      for (let i = 0; i < 12; i++) if (cur & (1 << i)) ps.push(i);
      SL_M[r * 18 + m] = sliceRank(ps);
    }
  }
  // Phase-2 move tables: corner perm, non-slice edge perm, slice perm.
  // A phase-2 move is composed on the full 12-edge permutation first: a
  // single quarter turn (e.g. F) leaves H, so it must never be applied
  // to the 8-edge restriction directly.
  CP_M = new Uint16Array(40320 * 10);
  EP_M = new Uint16Array(40320 * 10);
  SL2_M = new Uint8Array(24 * 10);
  {
    const cp = new Array(8); const ncp = new Array(8);
    for (let idx = 0; idx < 40320; idx++) {
      indexToPerm(idx, 8, cp);
      for (let j = 0; j < 10; j++) {
        const mv = BASIC[(P2[j] / 3) | 0];
        let cur = cp;
        for (let t = 0; t <= P2[j] % 3; t++) {
          for (let i = 0; i < 8; i++) ncp[i] = cur[mv.cp[i]];
          cur = ncp.slice();
        }
        CP_M[idx * 10 + j] = permToIndex(cur);
      }
    }
    const ep = new Array(8); const nep = new Array(8);
    const em = new Array(12); const nem = new Array(12);
    for (let idx = 0; idx < 40320; idx++) {
      indexToPerm(idx, 8, ep);
      for (let j = 0; j < 10; j++) {
        const mv = BASIC[(P2[j] / 3) | 0];
        for (let i = 0; i < 12; i++) em[i] = i;
        for (let t = 0; t <= P2[j] % 3; t++) {
          for (let i = 0; i < 12; i++) nem[i] = em[mv.ep[i]];
          for (let i = 0; i < 12; i++) em[i] = nem[i];
        }
        for (let i = 0; i < 8; i++) nep[i] = ep[em[i]];
        EP_M[idx * 10 + j] = permToIndex(nep);
      }
    }
    const sp = new Array(4); const nsp = new Array(4);
    for (let idx = 0; idx < 24; idx++) {
      indexToPerm(idx, 4, sp);
      for (let j = 0; j < 10; j++) {
        const mv = BASIC[(P2[j] / 3) | 0];
        for (let i = 0; i < 12; i++) em[i] = i;
        for (let t = 0; t <= P2[j] % 3; t++) {
          for (let i = 0; i < 12; i++) nem[i] = em[mv.ep[i]];
          for (let i = 0; i < 12; i++) em[i] = nem[i];
        }
        for (let i = 0; i < 4; i++) nsp[i] = sp[em[8 + i] - 8];
        SL2_M[idx * 10 + j] = permToIndex(nsp);
      }
    }
  }
  // Pruning tables by BFS from the solved coordinate (255 = unvisited).
  SP = buildPrune(495, SL_M, 18, SLICE_SOLVED);
  TF = buildPruneTF();
  CP_SL = buildPruneComb(CP_M);
  EP_SL = buildPruneComb(EP_M);
}

// BFS pruning table over a coordinate with a move table; returns Uint8Array.
function buildPrune(size, moveTable, nMoves, start) {
  const d = new Uint8Array(size).fill(255);
  d[start] = 0;
  const q = new Int32Array(size);
  let qh = 0; let qt = 0;
  q[qt++] = start;
  while (qh < qt) {
    const c = q[qh++];
    const dc = d[c] + 1;
    const base = c * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const n = moveTable[base + m];
      if (d[n] === 255) { d[n] = dc; q[qt++] = n; }
    }
  }
  return d;
}

// Combined (twist, flip) pruning: index tw*2048+fl, BFS with all 18 moves.
function buildPruneTF() {
  const N = 2187 * 2048;
  const d = new Uint8Array(N).fill(255);
  d[0] = 0;
  const q = new Int32Array(N);
  let qh = 0; let qt = 0;
  q[qt++] = 0;
  while (qh < qt) {
    const cur = q[qh++];
    const tw = (cur / 2048) | 0;
    const fl = cur - tw * 2048;
    const dc = d[cur] + 1;
    const b1 = tw * 18;
    const b2 = fl * 18;
    for (let m = 0; m < 18; m++) {
      const ni = TW_M[b1 + m] * 2048 + FL_M[b2 + m];
      if (d[ni] === 255) { d[ni] = dc; q[qt++] = ni; }
    }
  }
  return d;
}

// Combined (perm, slice) pruning for phase 2: index perm*24+sl, 10 moves.
function buildPruneComb(permM) {
  const N = 40320 * 24;
  const d = new Uint8Array(N).fill(255);
  d[0] = 0;
  const q = new Int32Array(N);
  let qh = 0; let qt = 0;
  q[qt++] = 0;
  while (qh < qt) {
    const cur = q[qh++];
    const pm = (cur / 24) | 0;
    const sl = cur - pm * 24;
    const dc = d[cur] + 1;
    const b1 = pm * 10;
    const b2 = sl * 10;
    for (let j = 0; j < 10; j++) {
      const ni = permM[b1 + j] * 24 + SL2_M[b2 + j];
      if (d[ni] === 255) { d[ni] = dc; q[qt++] = ni; }
    }
  }
  return d;
}

// ------------------------------------------------------------------- search

const BUDGET = {};
let nodes = 0;       // nodes spent on the current cube
let nodeLimit = 0;   // absolute node cap for the current search segment

// Node budgets per cube (tuned on practice + random scrambles).
const P1_COLLECT_CAP = 15000000; // phase-1 collection at one depth
const P2_SECURE_CAP = 6000000;   // one phase-2 solve while securing a solution
const P2_TRY_CAP = 400000;       // one phase-2 improvement attempt
const K1 = 150;                  // phase-1 solutions kept at minimal depth
const K2 = 1000;                  // phase-1 solutions kept at depth+1 / +2
const PER_CUBE_NODES = 60000000;
const SECURE_TRIES = 6;          // phase-1 sequences tried per depth while securing

// Phase-1 DFS: collect up to `want` solutions of at most `maxDepth` moves
// and at least `minDepth` moves (h == 0). Returns the collected solutions.
function dfs1(tw, fl, sl, depth, maxDepth, minDepth, prevFace, stack, found, want) {
  if (++nodes > nodeLimit) throw BUDGET;
  const h = TF[tw * 2048 + fl] > SP[sl] ? TF[tw * 2048 + fl] : SP[sl];
  if (h === 0) {
    if (depth >= minDepth) { found.push(stack.slice()); return found.length >= want; }
    return false;
  }
  if (depth + h > maxDepth) return false;
  for (let f = 0; f < 6; f++) {
    if (f === prevFace) continue;
    const b1 = tw * 18 + f * 3;
    const b2 = fl * 18 + f * 3;
    const b3 = sl * 18 + f * 3;
    for (let p = 0; p < 3; p++) {
      stack.push(f * 3 + p);
      if (dfs1(TW_M[b1 + p], FL_M[b2 + p], SL_M[b3 + p], depth + 1, maxDepth, minDepth, f, stack, found, want)) return true;
      stack.pop();
    }
  }
  return false;
}
function phase1Collect(tw, fl, sl, depth, want, minDepth) {
  const found = [];
  try {
    dfs1(tw, fl, sl, 0, depth, minDepth === undefined ? 0 : minDepth, -1, [], found, want);
  } catch (e) {
    // Node cap hit: keep the partial solutions found so far instead of
    // discarding them (a cap-hit must never lose a whole depth level).
    if (e !== BUDGET) throw e;
  }
  return found;
}

// Phase-2 DFS at a fixed depth limit; returns the move list or null.
function dfs2(cp, ep, sl, depth, maxDepth, prevFace, stack) {
  if (++nodes > nodeLimit) throw BUDGET;
  const a = CP_SL[cp * 24 + sl];
  const b = EP_SL[ep * 24 + sl];
  const h = a > b ? a : b;
  if (h === 0) return true;
  if (depth + h > maxDepth) return false;
  for (let j = 0; j < 10; j++) {
    const f = P2F[j];
    if (f === prevFace) continue;
    stack.push(P2[j]);
    if (dfs2(CP_M[cp * 10 + j], EP_M[ep * 10 + j], SL2_M[sl * 10 + j], depth + 1, maxDepth, f, stack)) return true;
    stack.pop();
  }
  return false;
}
function phase2Search(c0, maxDepth) {
  const a = CP_SL[c0[0] * 24 + c0[2]];
  const b = EP_SL[c0[1] * 24 + c0[2]];
  const h = a > b ? a : b;
  for (let d = h; d <= maxDepth; d++) {
    const stack = [];
    if (dfs2(c0[0], c0[1], c0[2], 0, d, -1, stack)) return stack;
  }
  return null;
}

// Run fn with a node cap of `cap` extra nodes; returns {ok, value}.
// ok=false means the cap was hit (fn aborted part-way).
function withCap(cap, fn) {
  const save = nodeLimit;
  nodeLimit = nodes + cap;
  try {
    const value = fn();
    nodeLimit = save;
    return { ok: true, value };
  } catch (e) {
    nodeLimit = save;
    if (e === BUDGET) return { ok: false, value: undefined };
    throw e;
  }
}

// Merge consecutive same-face moves (U U -> U2, U U' -> cancel, ...).
function simplify(moves) {
  const out = [];
  for (const m of moves) {
    const f = (m / 3) | 0;
    const p = m % 3;
    const top = out.length ? out[out.length - 1] : -1;
    if (top >= 0 && ((top / 3) | 0) === f) {
      const tot = ((top % 3) + 1 + (p + 1)) % 4;
      out.pop();
      if (tot === 1) out.push(f * 3);
      else if (tot === 2) out.push(f * 3 + 1);
      else if (tot === 3) out.push(f * 3 + 2);
    } else {
      out.push(m);
    }
  }
  return out;
}

function solveCube(start) {
  nodes = 0;
  const [tw0, fl0, sl0] = coords1(start);
  if (tw0 === 0 && fl0 === 0 && sl0 === SLICE_SOLVED) return [];
  const h0 = TF[tw0 * 2048 + fl0] > SP[sl0] ? TF[tw0 * 2048 + fl0] : SP[sl0];

  // Helper: phase-2 coordinates after a phase-1 sequence.
  const afterPhase1 = (seq) => coords2(applyMoves(cloneState(start), seq));

  // 1. Phase 1 at minimal depth: collect up to K1 distinct solutions.
  let d1 = h0;
  let sols1 = [];
  {
    const r = withCap(P1_COLLECT_CAP, () => {
      let found = [];
      for (let d = h0; d <= 12 && !found.length; d++) {
        found = phase1Collect(tw0, fl0, sl0, d, K1);
        d1 = d;
      }
      return found;
    });
    sols1 = r.value || [];
    if (!sols1.length) {
      const r2 = withCap(P1_COLLECT_CAP * 4, () => {
        let found = [];
        for (let d = h0; d <= 13 && !found.length; d++) {
          found = phase1Collect(tw0, fl0, sl0, d, K1);
          d1 = d;
        }
        return found;
      });
      sols1 = r2.value || [];
    }
  }
  if (!sols1.length) return []; // give up gracefully; still an answered file

  let best = null;
  let bestLen = Infinity;

  // Score each phase-1 sequence by its phase-2 lower bound; most promising first.
  const scoreSols = (sols) => {
    const scored = sols.map((seq) => {
      const c0 = afterPhase1(seq);
      const a = CP_SL[c0[0] * 24 + c0[2]];
      const b = EP_SL[c0[1] * 24 + c0[2]];
      return { seq, c0, h2: a > b ? a : b };
    });
    scored.sort((x, y) => x.h2 - y.h2);
    return scored;
  };

  // Improve: phase 2 on phase-1 solutions, only accepting strictly shorter
  // totals. The limit uses each sequence's own length. Most promising first,
  // so the best total drops early and later attempts get a tighter limit.
  const improve = (sols) => {
    const scored = scoreSols(sols);
    for (const { seq, c0, h2 } of scored) {
      if (nodes >= PER_CUBE_NODES) return;
      const limit = bestLen - 1 - seq.length;
      if (limit < 0) continue;
      if (h2 > limit) continue;
      const r = withCap(P2_TRY_CAP, () => phase2Search(c0, limit));
      if (r.ok && r.value) {
        const total = seq.concat(r.value);
        if (total.length < bestLen) { best = total; bestLen = total.length; }
      }
    }
  };

  // Secure a solution from one level's sequences (most promising first).
  const secureFrom = (sols) => {
    const scored = scoreSols(sols);
    const tries = Math.min(SECURE_TRIES, scored.length);
    for (let i = 0; i < tries && best === null; i++) {
      const r = withCap(P2_SECURE_CAP, () => phase2Search(scored[i].c0, 18));
      if (r.ok && r.value) { best = scored[i].seq.concat(r.value); bestLen = best.length; }
    }
  };

  // 2. Secure a solution at minimal depth, falling back to deeper levels
  // when no minimal-depth sequence completes within the cap (a hard H state).
  const triedLevels = [sols1];
  const triedDepths = new Set([d1]);
  secureFrom(sols1);
  for (let extra = 1; extra <= 2 && best === null; extra++) {
    const d = d1 + extra;
    if (d > 13) break;
    const r = withCap(P1_COLLECT_CAP, () => phase1Collect(tw0, fl0, sl0, d, K2, d));
    const sols = r.value || [];
    if (sols.length) {
      triedLevels.push(sols);
      triedDepths.add(d);
      secureFrom(sols);
    }
  }
  if (best === null) return []; // should not happen; stay answered

  // 3. Improve on all levels collected so far.
  for (const sols of triedLevels) improve(sols);

  // 4. More phase-1 diversity at deeper depths while budget remains.
  // Only exact-depth solutions are kept (shorter ones were already tried).
  for (let extra = 1; extra <= 2 && nodes < PER_CUBE_NODES; extra++) {
    if (extra === 2 && bestLen <= 19) break;
    const d = d1 + extra;
    if (d > 13 || triedDepths.has(d)) continue;
    const r = withCap(P1_COLLECT_CAP, () => phase1Collect(tw0, fl0, sl0, d, K2, d));
    const sols = r.value || [];
    if (sols.length) improve(sols);
  }

  const simp = simplify(best);
  // Verify the shortened form replays to solved; otherwise keep the raw form.
  const check = cloneState(start);
  applyMoves(check, simp);
  if (isSolved(check)) return simp;
  const check2 = cloneState(start);
  applyMoves(check2, best);
  if (isSolved(check2)) return best;
  return []; // unreachable in practice; stay answered
}

// ---------------------------------------------------------------------- main

const IN = process.env.MAKEFUN_INPUT_DIR ?? process.env.INPUT_DIR ?? '/input';
const OUT = process.env.MAKEFUN_OUTPUT_DIR ?? process.env.OUTPUT_DIR ?? '/output';

buildTables();

for (const id of readdirSync(IN).sort()) {
  let moves = [];
  try {
    const txt = readFileSync(join(IN, id, 'cube.txt'), 'utf8').trim();
    const start = fromFacelets(txt);
    if (start) moves = solveCube(start);
  } catch {
    moves = [];
  }
  const dir = join(OUT, id);
  mkdirSync(dir, { recursive: true });
  chmodSync(dir, 0o755);
  const path = join(dir, 'solution.txt');
  writeFileSync(path, moves.map(moveName).join(' ') + '\n');
  chmodSync(path, 0o644);
}
