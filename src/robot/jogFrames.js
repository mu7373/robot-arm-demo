/**
 * jogFrames.js —— 四种坐标形式下的点动
 *
 * 任务 a 的第 ② 条要求：在 关节 / 基座 / 工具 / 用户 四种坐标形式间切换并点动，
 * 观察末端运动方向与所选坐标系是否一致。
 *
 * 四种模式的差别只在「按一下，末端该往哪儿走」这一步：
 *
 *   关节  直接给某个关节加减角度 —— 末端方向由构型决定，跟坐标轴无关
 *   基座  末端沿基坐标系的 X/Y/Z 走
 *   工具  末端沿工具坐标系（法兰朝向）的 X/Y/Z 走
 *   用户  末端沿用户坐标系（三点法标出来的）的 X/Y/Z 走
 *
 * 后三种都要把「往哪儿走一步」翻译成关节角，所以走一步 = 一次位置逆解。
 * 位置只有 3 个约束而关节有 6 个，多出来的零空间用「尽量别动」这个次级目标
 * 填掉 —— 表现上就是只平移、姿态基本不变，跟真实示教器的直角点动一致。
 *
 * 本文件是纯数学：不 import three、不碰 DOM，node 里可以直接跑。
 */

import { forwardKinematics, clampJoint } from '../analysis/fk.js';

export const COORD_MODES = ['joint', 'base', 'tool', 'user'];

export const MODE_LABELS = {
  joint: '关节坐标',
  base: '基座坐标',
  tool: '工具坐标',
  user: '用户坐标'
};

const AXIS_VECTORS = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1]
];

/* ───────────────── 向量 / 矩阵小工具（行主序 3×3） ───────────────── */

const matVec = (R, v) => [
  R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
  R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
  R[6] * v[0] + R[7] * v[1] + R[8] * v[2]
];

const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0]
];

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];

/** 3×3 逆（行主序）。奇异返回 null。 */
function invert3(m) {
  const a = m[0], b = m[1], c = m[2];
  const d = m[3], e = m[4], f = m[5];
  const g = m[6], h = m[7], i = m[8];
  const A = e * i - f * h;
  const B = f * g - d * i;
  const C = d * h - e * g;
  const det = a * A + b * B + c * C;
  if (Math.abs(det) < 1e-12) return null;
  const k = 1 / det;
  return [
    A * k, (c * h - b * i) * k, (b * f - c * e) * k,
    B * k, (a * i - c * g) * k, (c * d - a * f) * k,
    C * k, (b * g - a * h) * k, (a * e - b * d) * k
  ];
}

const mat4Pos = (m) => [m[3], m[7], m[11]];
const mat4Rot = (m) => [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]];

/* ───────────────── 位姿提取 ───────────────── */

function tipFromWorld(world, model, toolOffset) {
  const m = world.get(model.flangeNode || 'link_flange');
  if (!m) throw new Error('[jogFrames] 找不到法兰节点，检查 model.flangeNode');
  const p = mat4Pos(m);
  const d = matVec(mat4Rot(m), toolOffset);
  return [p[0] + d[0], p[1] + d[1], p[2] + d[2]];
}

/** 工具刀尖在基坐标下的位置 */
export function tipPoint(model, q, toolOffset = [0, 0, 0]) {
  return tipFromWorld(forwardKinematics(model, q).world, model, toolOffset);
}

/** 法兰位姿（基坐标）：{ p, R }，R 行主序 3×3 */
export function flangePose(model, q) {
  const m = forwardKinematics(model, q).world.get(model.flangeNode || 'link_flange');
  return { p: mat4Pos(m), R: mat4Rot(m) };
}

/**
 * 法兰位姿，但 R 是三层嵌套的 3×3 —— calibration.js 的四点法要这个形状。
 * 两个约定不一样（那边 [[r00,r01,r02],…]，这边 [r00,r01,r02,r10,…]），
 * 混用会算出 NaN，所以单独给一个函数，别在调用处手搓。
 */
export function flangePoseNested(model, q) {
  const { p, R } = flangePose(model, q);
  return { p, R: [[R[0], R[1], R[2]], [R[3], R[4], R[5]], [R[6], R[7], R[8]]] };
}

/** 工具坐标系三根轴在基坐标下的方向（工具系与法兰同向，只是原点在刀尖） */
export function toolAxes(model, q) {
  const { R } = flangePose(model, q);
  return {
    x: matVec(R, [1, 0, 0]),
    y: matVec(R, [0, 1, 0]),
    z: matVec(R, [0, 0, 1])
  };
}

/** 用户坐标系三根轴（frame 来自 calibration.js 的 makeUserFrame） */
export function userAxes(frame) {
  if (!frame) return null;
  return { x: frame.x, y: frame.y, z: frame.z };
}

/** calibration.js 的 {x,y,z} → 行主序 3×3（三列即三根轴） */
export function frameToMatrix(frame) {
  return [
    frame.x[0], frame.y[0], frame.z[0],
    frame.x[1], frame.y[1], frame.z[1],
    frame.x[2], frame.y[2], frame.z[2]
  ];
}

/* ───────────────── 位置逆解 ───────────────── */

/**
 * 把刀尖送到 target 的位置逆解（阻尼最小二乘 + 零空间次级目标）。
 *
 * @param {object}  opts
 * @param {object}  opts.model
 * @param {number[]} opts.q0           初值（一般给当前关节角）
 * @param {number[]} opts.target       目标点（基坐标）
 * @param {number[]} [opts.toolOffset] 刀尖在法兰系下的偏移
 * @param {number[]} [opts.preferQ]    零空间里"希望待着"的关节角，一般也是当前值
 * @returns {{ok:boolean, q:number[], error:number, iterations:number}}
 */
export function solveTipIK({
  model, q0, target, toolOffset = [0, 0, 0],
  maxIter = 120, tol = 1e-5, damping = 0.02, maxStep = 0.2,
  preferQ = null, zeroGain = 0.05
} = {}) {
  const n = model.joints.length;
  const q = Array.from({ length: n }, (_, i) => clampJoint(model, i, Number(q0?.[i]) || 0));
  const goal = [target[0], target[1], target[2]];
  let err = 0;
  let iter = 0;

  for (; iter < maxIter; iter++) {
    const { world } = forwardKinematics(model, q);
    const tip = tipFromWorld(world, model, toolOffset);
    const e = sub(goal, tip);
    err = norm(e);
    if (err <= tol) break;

    // 雅可比列：a_i × (tip − pivot_i)
    const cols = model.joints.map((joint) => {
      const m = world.get(joint.node);
      const axis = matVec(mat4Rot(m), joint.axis);
      return cross(axis, sub(tip, mat4Pos(m)));
    });

    // M = J Jᵀ + λ²I（3×3）
    let m00 = 0, m01 = 0, m02 = 0, m11 = 0, m12 = 0, m22 = 0;
    for (const c of cols) {
      m00 += c[0] * c[0]; m01 += c[0] * c[1]; m02 += c[0] * c[2];
      m11 += c[1] * c[1]; m12 += c[1] * c[2]; m22 += c[2] * c[2];
    }
    const lam = damping * damping;
    const inv = invert3([m00 + lam, m01, m02, m01, m11 + lam, m12, m02, m12, m22 + lam]);
    if (!inv) break;                       // 奇异位形，救不回来就停
    const y = matVec(inv, e);

    // 零空间项：(I − JᵀM⁻¹J)·g，g = preferQ − q
    let proj = null;
    if (preferQ) {
      const g = Array.from({ length: n }, (_, i) => (preferQ[i] ?? q[i]) - q[i]);
      const jg = [0, 0, 0];
      for (let i = 0; i < n; i++) {
        jg[0] += cols[i][0] * g[i];
        jg[1] += cols[i][1] * g[i];
        jg[2] += cols[i][2] * g[i];
      }
      const z = matVec(inv, jg);
      proj = cols.map((c) => dot(c, z));
    }

    for (let i = 0; i < n; i++) {
      let dq = dot(cols[i], y);
      if (proj) dq += zeroGain * (((preferQ[i] ?? q[i]) - q[i]) - proj[i]);
      if (dq > maxStep) dq = maxStep;
      if (dq < -maxStep) dq = -maxStep;
      q[i] = clampJoint(model, i, q[i] + dq);
    }
  }

  const tip = tipPoint(model, q, toolOffset);
  err = norm(sub(goal, tip));
  return { ok: err <= Math.max(tol, 1e-6), q, error: err, iterations: iter };
}

/* ───────────────── 点动 ───────────────── */

const MODE_TO_DIR = {
  base: (model, q, axis) => AXIS_VECTORS[Math.max(0, Math.min(2, axis | 0))],
  tool: (model, q, axis) => {
    const a = toolAxes(model, q);
    return [a.x, a.y, a.z][Math.max(0, Math.min(2, axis | 0))];
  },
  user: (model, q, axis, frame) => {
    const a = userAxes(frame);
    return [a.x, a.y, a.z][Math.max(0, Math.min(2, axis | 0))];
  }
};

/**
 * 按一下点动键。
 *
 * @param {object} opts
 * @param {object} opts.model
 * @param {number[]} opts.q            当前关节角（弧度）
 * @param {number[]} [opts.toolOffset] 刀尖在法兰系下的偏移
 * @param {string} [opts.mode]         joint | base | tool | user
 * @param {number} [opts.axis]         joint 模式是关节序号，其它是 0=X / 1=Y / 2=Z
 * @param {number} [opts.step]         关节模式是弧度；其它模式是模型单位（1u = 100 mm）
 * @param {object} [opts.userFrame]    user 模式必需
 * @returns {{ok, q, error, from, to, commanded, achieved, angleErrorDeg, note}}
 */
export function jogStep({
  model, q, toolOffset = [0, 0, 0], mode = 'joint',
  axis = 0, step = 0.01, userFrame = null
} = {}) {
  if (!COORD_MODES.includes(mode)) throw new Error(`[jogFrames] 未知坐标形式 ${mode}`);

  const n = model.joints.length;

  // —— 关节模式：直接动一个关节 ——
  if (mode === 'joint') {
    const i = Math.max(0, Math.min(n - 1, axis | 0));
    const qNew = q.slice();
    const want = (qNew[i] || 0) + step;
    qNew[i] = clampJoint(model, i, want);
    const from = tipPoint(model, q, toolOffset);
    const to = tipPoint(model, qNew, toolOffset);
    const clamped = Math.abs(qNew[i] - want) > 1e-12;
    return {
      ok: true, q: qNew, error: 0, from, to,
      commanded: null, achieved: sub(to, from), angleErrorDeg: null,
      note: clamped ? `J${i} 已到限位` : `J${i} ${(step * 180 / Math.PI).toFixed(2)}°`
    };
  }

  // —— 其余三种：先定方向，再逆解 ——
  if (mode === 'user' && !userFrame) {
    throw new Error('[jogFrames] 用户坐标模式需要先完成三点法校正');
  }

  const dir = MODE_TO_DIR[mode](model, q, axis, userFrame);
  const from = tipPoint(model, q, toolOffset);
  const commanded = [dir[0] * step, dir[1] * step, dir[2] * step];
  const target = [from[0] + commanded[0], from[1] + commanded[1], from[2] + commanded[2]];

  const sol = solveTipIK({ model, q0: q, target, toolOffset, preferQ: q });
  const to = tipPoint(model, sol.q, toolOffset);
  const achieved = sub(to, from);
  const aLen = norm(achieved);

  let angleErrorDeg = null;
  if (aLen > 1e-12) {
    const c = dot(achieved, commanded) / (aLen * Math.abs(step));
    angleErrorDeg = Math.acos(Math.max(-1, Math.min(1, c))) * 180 / Math.PI;
  }

  return {
    ok: sol.ok, q: sol.q, error: sol.error, from, to,
    commanded, achieved, angleErrorDeg,
    note: sol.ok ? '' : `逆解残差 ${(sol.error * 100).toFixed(2)} mm`
  };
}

export default { jogStep, solveTipIK, tipPoint, flangePose, toolAxes, COORD_MODES, MODE_LABELS };
