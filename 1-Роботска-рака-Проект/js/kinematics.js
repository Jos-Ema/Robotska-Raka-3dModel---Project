/**
 * kinematics.js — кинематика на 6-степена роботска рака (Denavit–Hartenberg, стандарден запис)
 *
 * Конвенција: T(i-1 -> i) = Rz(theta) · Tz(d) · Tx(a) · Rx(alpha)
 *   theta_i = theta_offset(i) + sign(i) * q_i      (q_i е аголот од лизгачот)
 * Светски координатен систем: Z нагоре, X напред (мерки во метри, агли во радијани освен ако не е кажано поинаку).
 */

const D2R = Math.PI / 180;
const R2D = 180 / Math.PI;

// помошни функции за 4x4 / вектори
const identity = () => [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];

function mul(A, B) {
  const C = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 4; j++)
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] + A[i][3] * B[3][j];
  return C;
}
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (v) => Math.hypot(...v);
const col = (T, c) => [T[0][c], T[1][c], T[2][c]];

// Решава A·x = b (Гаусова елиминација со парцијален пивот). A е n×n.
function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    const piv = M[c][c] || 1e-12;
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / piv;
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / (M[r][r] || 1e-12);
  }
  return x;
}

// Детерминанта преку LU
function det(A) {
  const n = A.length;
  const M = A.map((r) => r.slice());
  let d = 1;
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-14) return 0;
    if (p !== c) { [M[c], M[p]] = [M[p], M[c]]; d = -d; }
    d *= M[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k < n; k++) M[r][k] -= f * M[c][k];
    }
  }
  return d;
}

// Директна кинематика

// DH матрица. Аглите се претставени во радијани
export function dhMatrix(theta, d, a, alpha) {
  const ct = Math.cos(theta), st = Math.sin(theta), ca = Math.cos(alpha), sa = Math.sin(alpha);
  return [
    [ct, -st * ca,  st * sa, a * ct],
    [st,  ct * ca, -ct * sa, a * st],
    [0,   sa,       ca,      d],
    [0,   0,        0,       1]
  ];
}

// Вистинскиот DH агол theta за зглоб j при вредност q (rad) од лизгачот.
export function jointTheta(j, q) {
  return (j.theta || 0) * D2R + (j.fixed ? 0 : (j.sign ?? 1) * q); // фиксиран зглоб = само офсет
}

// Матрица на секоја рамка: frames[0] = база, frames[i] = рамка по зглоб i. 
export function allFrames(q, DH) {
  const F = [identity()];
  let T = identity();
  for (let i = 0; i < DH.length; i++) {
    const j = DH[i];
    T = mul(T, dhMatrix(jointTheta(j, q[i] || 0), j.d || 0, j.a || 0, (j.alpha || 0) * D2R));
    F.push(T);
  }
  return F;
}

export function forwardKinematics(q, DH) {
  const frames = allFrames(q, DH);
  return { T: frames[frames.length - 1], frames };
}

// Roll/Pitch/Yaw (степени), конвенција R = Rz(yaw)·Ry(pitch)·Rx(roll).
export function rpyFromMatrix(T) {
  const pitch = Math.asin(Math.max(-1, Math.min(1, -T[2][0])));
  let roll, yaw;
  if (Math.abs(T[2][0]) < 0.99999) {
    roll = Math.atan2(T[2][1], T[2][2]);
    yaw = Math.atan2(T[1][0], T[0][0]);
  } else { // gimbal lock
    roll = 0;
    yaw = Math.atan2(-T[0][1], T[1][1]);
  }
  return [roll * R2D, pitch * R2D, yaw * R2D];
}

// Ротациона матрица 3x3 од RPY (степени). 
export function matrixFromRpy(r, p, y) {
  const [cr, sr] = [Math.cos(r * D2R), Math.sin(r * D2R)];
  const [cp, sp] = [Math.cos(p * D2R), Math.sin(p * D2R)];
  const [cy, sy] = [Math.cos(y * D2R), Math.sin(y * D2R)];
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp,     cp * sr,                cp * cr]
  ];
}

//Јакобијан 

// Геометриски Јакобијан 6×n (редови 0-2 линеарна, 3-5 аголна брзина)
export function jacobian(q, DH) {
  const n = DH.length;
  const F = allFrames(q, DH);
  const pe = col(F[n], 3);
  const J = Array.from({ length: 6 }, () => new Array(n).fill(0));
  for (let i = 0; i < n; i++) {
    if (DH[i].fixed) continue; // фиксиран зглоб не придонесува во Јакобијанот
    const s = DH[i].sign ?? 1;
    const z = col(F[i], 2);
    const p = col(F[i], 3);
    const c = cross(z, [pe[0] - p[0], pe[1] - p[1], pe[2] - p[2]]);
    for (let k = 0; k < 3; k++) {
      J[k][i] = s * c[k];
      J[3 + k][i] = s * z[k];
    }
  }
  return J;
}

// Анализа на сингуларитети: мерка на манипулабилност + опис на типот. 
export function singularityInfo(q, DH, positionOnly = false) {
  const J = jacobian(q, DH);
  const cols = DH.map((_, i) => i).filter((i) => !DH[i].fixed); // активни зглобови
  let w;
  if (positionOnly) {
    const Jv = J.slice(0, 3).map((r) => cols.map((c) => r[c]));
    const A = Jv.map((r) => Jv.map((r2) => r.reduce((s, v, k) => s + v * r2[k], 0)));
    w = Math.sqrt(Math.max(0, det(A)));
  } else {
    const Jc = J.map((r) => cols.map((c) => r[c]));
    if (cols.length === 6) w = Math.abs(det(Jc));
    else { // помалку од 6 активни зглобови: w = sqrt(det(JᵀJ))
      const A = cols.map((_, a) => cols.map((_, b) => Jc.reduce((s, r) => s + r[a] * r[b], 0)));
      w = Math.sqrt(Math.max(0, det(A)));
    }
  }
  const F = allFrames(q, DH);
  const wc = col(F[4], 3); // центар на зглобот
  const types = [];
  if (Math.hypot(wc[0], wc[1]) < 0.02) types.push('рамо (центарот на зглобот е на оската на основата)');
  if (Math.abs(Math.sin(q[2] || 0)) < 0.03) types.push('лактот (рамо исправено/свиткано)');
  if (Math.abs(Math.sin(q[4] || 0)) < 0.03) types.push('зглоб (Зглоб 2 ≈ 0, оските на Зглоб 1 и 3 се порамнети)');
  // праг пропорционален на L^3 (L = достигнување), за да работи за секоја големина на рака
  const L3 = Math.pow(maxReach(DH), 3);
  const thr = (positionOnly ? 0.0098 : 0.0039) * L3;
  return { w, singular: w < thr || types.length > 0, types };
}

// Заштита од под

// Дали некој дел од раката (зглобови или средини на сегментите) е под подот? 
export function belowFloor(q, DH, margin = 0.02) {
  const F = allFrames(q, DH);
  for (let i = 2; i < F.length; i++) {
    const z = F[i][2][3];
    const zPrev = F[i - 1][2][3];
    if (z < margin || (zPrev + z) / 2 < margin) return true;
  }
  return false;
}

// Максимално достигнување од рамото (зголемена проценка = збир на a и d). 
export function maxReach(DH) {
  return DH.slice(1).reduce((s, j) => s + Math.abs(j.a || 0) + Math.abs(j.d || 0), 0);
}

// Инверзна кинематика (Damped Least Squares)

function clampToLimits(q, DH) {
  for (let i = 0; i < q.length; i++) {
    const lo = (DH[i].min ?? -180) * D2R, hi = (DH[i].max ?? 180) * D2R;
    q[i] = Math.min(hi, Math.max(lo, q[i]));
  }
}

/**
 * Еден обид за IK почнувајќи од q0.
 * target = { pos:[x,y,z], rpy:[roll,pitch,yaw] (степени) }
 * Враќа { q, converged, error, posError, oriError }.
 */
export function inverseKinematics(q0, target, DH, opts = {}) {
  const { positionOnly = false, maxIter = 300, tol = 1e-3, oriTol = 0.01, lambda = 0.05, maxStep = 0.5 } = opts;
  const n = DH.length;
  const q = q0.slice();
  clampToLimits(q, DH);
  const Rd = matrixFromRpy(...target.rpy);
  const pd = target.pos;
  let posError = Infinity, oriError = 0;

  for (let it = 0; it <= maxIter; it++) {
    const F = allFrames(q, DH);
    const T = F[n];
    const ep = [pd[0] - T[0][3], pd[1] - T[1][3], pd[2] - T[2][3]];
    let eo = [0, 0, 0];
    if (!positionOnly) {
      // ω = ½ (n×nd + s×sd + a×ad)
      for (let c = 0; c < 3; c++) {
        const cc = cross(col(T, c), [Rd[0][c], Rd[1][c], Rd[2][c]]);
        eo = eo.map((v, k) => v + 0.5 * cc[k]);
      }
    }
    posError = norm(ep);
    oriError = positionOnly ? 0 : norm(eo);
    if (posError < tol && oriError < oriTol) return { q, converged: true, error: posError + oriError, posError, oriError };
    if (it === maxIter) break;

    const Jfull = jacobian(q, DH);
    const J = positionOnly ? Jfull.slice(0, 3) : Jfull;
    const e = positionOnly ? ep : [...ep, ...eo];
    const m = J.length;
    const A = J.map((r) => J.map((r2) => r.reduce((s, v, k) => s + v * r2[k], 0)));
    for (let i = 0; i < m; i++) A[i][i] += lambda * lambda;
    const y = solveLinear(A, e);
    const dq = new Array(n).fill(0);
    for (let j = 0; j < n; j++) for (let i = 0; i < m; i++) dq[j] += J[i][j] * y[i];
    const mx = Math.max(...dq.map(Math.abs));
    const k = mx > maxStep ? maxStep / mx : 1;
    for (let j = 0; j < n; j++) q[j] += dq[j] * k;
    clampToLimits(q, DH);
  }
  return { q, converged: false, error: posError + oriError, posError, oriError };
}

const wrapDiff = (a, b) => { let d = a - b; while (d > Math.PI) d -= 2 * Math.PI; while (d < -Math.PI) d += 2 * Math.PI; return d; };

/**
 * Бара повеќе различни решенија (почнувајќи од тековната поза + случајни почетни точки).
 * Одфрла решенија каде раката оди под подот.
 * Враќа { solutions:[{q,error}] (подредени по блискост до q0), best, floorBlocked }.
 */
export function inverseKinematicsAll(q0, target, DH, opts = {}) {
  const { seeds = 40, maxSolutions = 8, floorMargin = 0.02 } = opts;
  const n = DH.length;
  const solutions = [];
  let best = null, floorBlocked = false;
  const starts = [q0.slice()];
  for (let s = 0; s < seeds; s++) {
    starts.push(DH.map((j) => ((j.min ?? -180) + Math.random() * ((j.max ?? 180) - (j.min ?? -180))) * D2R));
  }
  for (const st of starts) {
    const r = inverseKinematics(st, target, DH, opts);
    const bad = belowFloor(r.q, DH, floorMargin);
    if (!bad && (!best || r.error < best.error)) best = r;
    if (!r.converged) continue;
    if (bad) { floorBlocked = true; continue; }
    const dup = solutions.some((s) => s.q.every((v, i) => Math.abs(wrapDiff(v, r.q[i])) < 0.2));
    if (!dup) solutions.push(r);
    if (solutions.length >= maxSolutions * 2) break;
  }
  const dist = (q) => q.reduce((s, v, i) => s + Math.abs(wrapDiff(v, q0[i])), 0);
  solutions.sort((a, b) => dist(a.q) - dist(b.q));
  return { solutions: solutions.slice(0, maxSolutions), best, floorBlocked };
}