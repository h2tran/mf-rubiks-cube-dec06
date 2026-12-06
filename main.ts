// Fresh Kociemba two-phase solver, written from scratch in this session.
// Cubie model: 8 corners (perm + orientation), 12 edges (perm + orientation).
// Phase 1 reaches the subgroup H (all oriented, E-slice edges in the slice)
// guided by joint pruning tables (twist+slice, flip+slice).
// Phase 2 solves inside H with U,D,R2,L2,F2,B2 guided by joint pruning
// tables (corner-perm+slice-perm, edge-perm+slice-perm).
// Deterministic: all search is cut off by node count, never by the clock.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------- moves ----------
// 18 moves: face order U,R,F,D,L,B; each face has quarter, half, prime.
const MOVE_NAMES = ['U', 'U2', "U'", 'R', 'R2', "R'", 'F', 'F2', "F'", 'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'"];
const MOVE_FACE = [0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 5];
// Phase-2 moves only: U,U2,U',D,D2,D',R2,L2,F2,B2 (indices into the 18).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Corner positions: 0 URF, 1 UFL, 2 ULB, 3 UBR, 4 DFR, 5 DLF, 6 DBL, 7 DRB.
// Edge positions: 0 UR, 1 UF, 2 UL, 3 UB, 4 DR, 5 DF, 6 DL, 7 DB,
//                 8 FR, 9 FL, 10 BL, 11 BR.
// A move cube M says: after the move, the cubie at position i came from
// position cpM[i] / epM[i], with orientation deltas coM[i] / eoM[i].
// (Standard Kociemba move cubes, clockwise quarter turns.)
const CP6 = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const CO6 = [
  [0, 0, 0, 0, 0, 0, 0, 0], // U
  [2, 0, 0, 1, 1, 0, 0, 2], // R
  [1, 2, 0, 0, 2, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 1, 2, 0, 0, 2, 1, 0], // L
  [0, 0, 1, 2, 0, 0, 2, 1], // B
];
const EP6 = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const EO6 = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // U
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // R
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // L
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1], // B
];

// Compose two cubie moves: apply A first, then B.
//   cpC[i] = cpA[cpB[i]]; coC[i] = (coA[cpB[i]] + coB[i]) % 3 (same for edges mod 2).
function composeMove(a, b) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = a.cp[b.cp[i]];
    co[i] = (a.co[b.cp[i]] + b.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = a.ep[b.ep[i]];
    eo[i] = a.eo[b.ep[i]] ^ b.eo[i];
  }
  return { cp, co, ep, eo };
}

// All 18 moves as cubie moves.
const MOVES = [];
for (let f = 0; f < 6; f++) {
  const base = { cp: CP6[f], co: CO6[f], ep: EP6[f], eo: EO6[f] };
  const dbl = composeMove(base, base);
  const prm = composeMove(dbl, base);
  MOVES.push(base, dbl, prm);
}

// ---------- facelet -> cubie ----------
// Facelet indices: U 0-8, R 9-17, F 18-26, D 27-35, L 36-44, B 45-53.
// Color values: U=0, R=1, F=2, D=3, L=4, B=5.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const CORNER_COLOR = [
  [0, 1, 2], [0, 2, 4], [0, 4, 5], [0, 5, 1],
  [3, 2, 1], [3, 4, 2], [3, 5, 4], [3, 1, 5],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const EDGE_COLOR = [
  [0, 1], [0, 2], [0, 4], [0, 5],
  [3, 1], [3, 2], [3, 4], [3, 5],
  [2, 1], [2, 4], [5, 4], [5, 1],
];
const CHAR_COLOR = { U: 0, R: 1, F: 2, D: 3, L: 4, B: 5 };

function faceletsToCubie(s) {
  const f = new Array(54);
  for (let i = 0; i < 54; i++) f[i] = CHAR_COLOR[s[i]];
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const [a, b, c] = CORNER_FACELET[i];
    const cols = [f[a], f[b], f[c]];
    for (let k = 0; k < 8; k++) {
      const cc = CORNER_COLOR[k];
      if ((cc[0] === cols[0] || cc[0] === cols[1] || cc[0] === cols[2]) &&
          (cc[1] === cols[0] || cc[1] === cols[1] || cc[1] === cols[2]) &&
          (cc[2] === cols[0] || cc[2] === cols[1] || cc[2] === cols[2])) {
        cp[i] = k;
        co[i] = cols.indexOf(cc[0]);
        break;
      }
    }
  }
  for (let i = 0; i < 12; i++) {
    const [a, b] = EDGE_FACELET[i];
    const cols = [f[a], f[b]];
    for (let k = 0; k < 12; k++) {
      const ec = EDGE_COLOR[k];
      if ((ec[0] === cols[0] || ec[0] === cols[1]) && (ec[1] === cols[0] || ec[1] === cols[1])) {
        ep[i] = k;
        eo[i] = cols[0] === ec[0] ? 0 : 1;
        break;
      }
    }
  }
  return { cp, co, ep, eo };
}

function applyMoveToCubie(c, m) {
  const mv = MOVES[m];
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = c.cp[mv.cp[i]];
    co[i] = (c.co[mv.cp[i]] + mv.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = c.ep[mv.ep[i]];
    eo[i] = c.eo[mv.ep[i]] ^ mv.eo[i];
  }
  return { cp, co, ep, eo };
}

function applyMovesToCubie(c, moves) {
  let s = c;
  for (const m of moves) s = applyMoveToCubie(s, m);
  return s;
}

// ---------- coordinates ----------
// twist: base-3 number from co[0..6]; flip: base-2 from eo[0..10].
// slice: 494 - colex rank of the positions of the 4 E-slice edges, so the
// solved state has slice = 0. Perms: Lehmer (factorial) codes, solved = 0.
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK[n] = [];
  for (let k = 0; k <= 12; k++) {
    if (k < 0 || k > n) CNK[n][k] = 0;
    else if (k === 0 || k === n) CNK[n][k] = 1;
    else CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
  }
}

function twistOf(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function twistToCo(t) {
  const co = new Array(8);
  let sum = 0;
  for (let i = 0; i < 7; i++) {
    co[i] = t % 3;
    t = (t / 3) | 0;
    sum += co[i];
  }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipOf(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function flipToEo(f) {
  const eo = new Array(12);
  let sum = 0;
  for (let i = 0; i < 11; i++) {
    eo[i] = f % 2;
    f = (f / 2) | 0;
    sum += eo[i];
  }
  eo[11] = sum % 2;
  return eo;
}
function sliceOf(ep) {
  // positions of the 4 slice edges (ep >= 8), sorted ascending
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  const rank = CNK[p[0]][1] + CNK[p[1]][2] + CNK[p[2]][3] + CNK[p[3]][4];
  return 494 - rank;
}
function sliceToPositions(s) {
  let rank = 494 - s;
  const p = new Array(4);
  for (let k = 3; k >= 0; k--) {
    let v = k; // p[k] >= k (positions are strictly increasing, 0-based)
    while (CNK[v + 1][k + 1] <= rank) v++;
    p[k] = v;
    rank -= CNK[v][k + 1];
  }
  return p;
}
function permCoord(p) {
  // Lehmer code of a permutation of 0..n-1 (n = p.length).
  const n = p.length;
  let c = 0;
  for (let i = 0; i < n - 1; i++) {
    let s = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) s++;
    c += s * FACT[n - 1 - i];
  }
  return c;
}
function permFromCoord(c, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const idx = (c / f) | 0;
    c -= idx * f;
    p[i] = avail.splice(idx, 1)[0];
  }
  return p;
}
function slicePermOf(ep) {
  // Lehmer code of the 4 slice edges' order at positions 8..11.
  const q = [ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8];
  return permCoord(q);
}
function edgePermOf(ep) {
  // Lehmer code of the 8 U/D edges at positions 0..7.
  return permCoord(ep.slice(0, 8));
}

// ---------- coordinate move tables ----------
// twistMove[t*18+m], flipMove[f*18+m], sliceMove[s*18+m]
const twistMove = new Int32Array(2187 * 18);
const flipMove = new Int32Array(2048 * 18);
const sliceMove = new Int32Array(495 * 18);
for (let t = 0; t < 2187; t++) {
  const co = twistToCo(t);
  for (let m = 0; m < 18; m++) {
    const mv = MOVES[m];
    const nco = new Array(8);
    for (let i = 0; i < 8; i++) nco[i] = (co[mv.cp[i]] + mv.co[i]) % 3;
    twistMove[t * 18 + m] = twistOf(nco);
  }
}
for (let f = 0; f < 2048; f++) {
  const eo = flipToEo(f);
  for (let m = 0; m < 18; m++) {
    const mv = MOVES[m];
    const neo = new Array(12);
    for (let i = 0; i < 12; i++) neo[i] = eo[mv.ep[i]] ^ mv.eo[i];
    flipMove[f * 18 + m] = flipOf(neo);
  }
}
for (let s = 0; s < 495; s++) {
  const pos = sliceToPositions(s);
  const inSlice = new Array(12).fill(false);
  for (const p of pos) inSlice[p] = true;
  for (let m = 0; m < 18; m++) {
    const mv = MOVES[m];
    // after the move, position i holds a slice edge iff epM[i] held one
    const np = [];
    for (let i = 0; i < 12; i++) if (inSlice[mv.ep[i]]) np.push(i);
    const rank = CNK[np[0]][1] + CNK[np[1]][2] + CNK[np[2]][3] + CNK[np[3]][4];
    sliceMove[s * 18 + m] = 494 - rank;
  }
}
// Phase-2 move tables: cornMove[cp*10+j], edgeMove[ep*10+j], slicePermMove[sp*10+j]
const cornMove = new Int32Array(40320 * 10);
const edgeMove = new Int32Array(40320 * 10);
const slicePermMove = new Int32Array(24 * 10);
for (let c = 0; c < 40320; c++) {
  const cp = permFromCoord(c, 8);
  for (let j = 0; j < 10; j++) {
    const mv = MOVES[P2_MOVES[j]];
    const ncp = new Array(8);
    for (let i = 0; i < 8; i++) ncp[i] = cp[mv.cp[i]];
    cornMove[c * 10 + j] = permCoord(ncp);
  }
}
for (let e = 0; e < 40320; e++) {
  const ep = permFromCoord(e, 8);
  for (let j = 0; j < 10; j++) {
    const mv = MOVES[P2_MOVES[j]];
    const nep = new Array(8);
    for (let i = 0; i < 8; i++) nep[i] = ep[mv.ep[i]];
    edgeMove[e * 10 + j] = permCoord(nep);
  }
}
for (let s = 0; s < 24; s++) {
  const q = permFromCoord(s, 4);
  for (let j = 0; j < 10; j++) {
    const mv = MOVES[P2_MOVES[j]];
    const nq = new Array(4);
    for (let i = 0; i < 4; i++) nq[i] = q[mv.ep[8 + i] - 8];
    slicePermMove[s * 10 + j] = permCoord(nq);
  }
}

// ---------- pruning tables (built at startup by BFS) ----------
// Joint tables: (twist, slice), (flip, slice) over all 18 moves;
// (corner-perm, slice-perm), (edge-perm, slice-perm) over phase-2 moves.
function buildJoint(nA, nB, moveA, moveB, nMoves) {
  const n = nA * nB;
  const dist = new Uint8Array(n).fill(255);
  const queue = new Int32Array(n);
  dist[0] = 0;
  queue[0] = 0;
  let head = 0, tail = 1;
  let maxD = 0;
  while (head < tail) {
    const s = queue[head++];
    const d = dist[s];
    if (d > maxD) maxD = d;
    const a = (s / nB) | 0;
    const b = s - a * nB;
    const baseA = a * nMoves;
    const baseB = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveA[baseA + m] * nB + moveB[baseB + m];
      if (dist[ns] === 255) {
        dist[ns] = d + 1;
        queue[tail++] = ns;
      }
    }
  }
  // Every joint state must be reachable; 255 left over means a bug.
  for (let i = 0; i < n; i++) if (dist[i] === 255) throw new Error('pruning table has unreachable state ' + i);
  if (process.env.MAKEFUN_DEBUG) console.error('prune table ' + nA + 'x' + nB + ' built, max depth ' + maxD + ', states ' + tail);
  return dist;
}

const pruneTS = buildJoint(2187, 495, twistMove, sliceMove, 18);
const pruneFS = buildJoint(2048, 495, flipMove, sliceMove, 18);
const pruneCP = buildJoint(40320, 24, cornMove, slicePermMove, 10);
const pruneEP = buildJoint(40320, 24, edgeMove, slicePermMove, 10);

// ---------- search ----------
const OPP_FACE = [3, 4, 5, 0, 1, 2];
let nodes = 0;
let nodeLimit = 150000000;

function h1(t, f, s) {
  const a = pruneTS[t * 495 + s];
  const b = pruneFS[f * 495 + s];
  return a > b ? a : b;
}
function h2(cp, ep, sp) {
  const a = pruneCP[cp * 24 + sp];
  const b = pruneEP[ep * 24 + sp];
  return a > b ? a : b;
}

// Deterministic PRNG (mulberry32) for shuffling move order: the shuffle makes
// the phase-1 solutions sampled by the DFS diverse instead of near-identical
// siblings, while staying fully deterministic (fixed seed per cube/depth).
function mulberry32(seed) {
  let a = seed >>> 0;
  return function () {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
function shuffledIndices(n, seed) {
  const arr = [];
  for (let i = 0; i < n; i++) arr.push(i);
  const rnd = mulberry32(seed);
  for (let i = n - 1; i > 0; i--) {
    const j = (rnd() * (i + 1)) | 0;
    const tmp = arr[i]; arr[i] = arr[j]; arr[j] = tmp;
  }
  return arr;
}
// Current phase-1 move order (module-level; dfs1 is not re-entrant).
let order1 = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];

// Phase-1 DFS: collect up to maxSols solutions at exactly `depth` moves.
// Returns true when the caller should stop (enough solutions, or budget out).
function dfs1(t, f, s, depth, prevFace, path, sols, maxSols) {
  if (nodes >= nodeLimit) return true;
  nodes++;
  if (h1(t, f, s) > depth) return false;
  if (depth === 0) {
    sols.push(path.slice());
    return sols.length >= maxSols;
  }
  for (let oi = 0; oi < 18; oi++) {
    const m = order1[oi];
    const face = MOVE_FACE[m];
    if (face === prevFace) continue;
    if (prevFace >= 0 && OPP_FACE[prevFace] === face && face < prevFace) continue;
    const nt = twistMove[t * 18 + m];
    const nf = flipMove[f * 18 + m];
    const ns = sliceMove[s * 18 + m];
    path.push(m);
    if (dfs1(nt, nf, ns, depth - 1, face, path, sols, maxSols)) return true;
    path.pop();
    if (nodes >= nodeLimit) return true;
  }
  return false;
}

// Phase-2 DFS: first solution at exactly `depth` moves, or false.
// `path` is filled with the move list on success.
function dfs2(cp, ep, sp, depth, prevFace, path) {
  if (nodes >= nodeLimit) return false;
  nodes++;
  if (h2(cp, ep, sp) > depth) return false;
  if (depth === 0) return true;
  for (let j = 0; j < 10; j++) {
    const m = P2_MOVES[j];
    const face = MOVE_FACE[m];
    if (face === prevFace) continue;
    if (prevFace >= 0 && OPP_FACE[prevFace] === face && face < prevFace) continue;
    const ncp = cornMove[cp * 10 + j];
    const nep = edgeMove[ep * 10 + j];
    const nsp = slicePermMove[sp * 10 + j];
    path.push(m);
    if (dfs2(ncp, nep, nsp, depth - 1, face, path)) return true;
    path.pop();
    if (nodes >= nodeLimit) return false;
  }
  return false;
}

function solveCube(facelets) {
  const cubie = faceletsToCubie(facelets);
  const t0 = twistOf(cubie.co);
  const f0 = flipOf(cubie.eo);
  const s0 = sliceOf(cubie.ep);
  let best = null;
  let bestTotal = Infinity;
  const d1min = h1(t0, f0, s0);
  if (process.env.MAKEFUN_DEBUG) console.error('  d1min=' + d1min + ' t0=' + t0 + ' f0=' + f0 + ' s0=' + s0);
  let firstSolvedDepth = -1;
  for (let d1 = d1min; d1 <= 12; d1++) {
    if (nodes >= nodeLimit) break;
    // A fresh deterministic move order per depth, so the sampled phase-1
    // solutions are diverse instead of near-identical DFS siblings.
    order1 = shuffledIndices(18, ((t0 * 1000003 + f0 * 9176 + s0 * 131 + d1 * 7919 + 12345) >>> 0));
    const sols = [];
    dfs1(t0, f0, s0, d1, -1, [], sols, 1500);
    if (process.env.MAKEFUN_DEBUG) console.error('  d1=' + d1 + ' sols=' + sols.length + ' nodes=' + nodes);
    for (const p1 of sols) {
      if (nodes >= nodeLimit) break;
      const st = applyMovesToCubie(cubie, p1);
      const cp2 = permCoord(st.cp);
      const ep2 = edgePermOf(st.ep);
      const sp2 = slicePermOf(st.ep);
      const d2min = h2(cp2, ep2, sp2);
      if (d1 + d2min >= bestTotal) continue;
      // Cap the phase-2 effort spent on any single phase-1 state so one
      // hard state cannot eat the whole budget.
      const savedLimit = nodeLimit;
      nodeLimit = Math.min(savedLimit, nodes + 5000000);
      for (let d2 = d2min; d2 < bestTotal - d1; d2++) {
        const p2 = [];
        if (dfs2(cp2, ep2, sp2, d2, -1, p2)) {
          bestTotal = d1 + d2;
          best = p1.concat(p2);
          if (process.env.MAKEFUN_DEBUG) console.error('    new best ' + bestTotal + ' (d1=' + d1 + ' d2=' + d2 + ') nodes=' + nodes);
          break;
        }
        if (nodes >= nodeLimit) break;
      }
      nodeLimit = savedLimit;
    }
    if (best !== null) {
      if (firstSolvedDepth < 0) firstSolvedDepth = d1;
      if (bestTotal <= 18) break;
      if (d1 >= firstSolvedDepth + 4) break;
    }
  }
  return best;
}

// ---------- main ----------
const IN_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

const ids = readdirSync(IN_DIR).sort();
for (const id of ids) {
  const facelets = readFileSync(join(IN_DIR, id, 'cube.txt'), 'utf8').trim();
  const sol = solveCube(facelets);
  const text = sol === null ? '\n' : sol.map((m) => MOVE_NAMES[m]).join(' ') + '\n';
  mkdirSync(join(OUT_DIR, id), { recursive: true });
  writeFileSync(join(OUT_DIR, id, 'solution.txt'), text);
  if (process.env.MAKEFUN_DEBUG) console.error(id + ': ' + (sol === null ? 'NO SOLUTION' : sol.length + ' moves') + ' (nodes ' + nodes + ')');
}
if (process.env.MAKEFUN_DEBUG) console.error('total nodes: ' + nodes);
