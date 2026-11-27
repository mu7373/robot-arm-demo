/**
 * exp2_taskA.mjs —— 任务 a 的离线验证：四点法 / 三点法 / 四种坐标点动
 *
 * 为什么要有这个脚本：页面上的按钮只能证明"点了有反应"，证明不了"算得对"。
 * 这里在没有浏览器的环境下把三件事都算一遍，结果写进 report/exp2_taskA.json，
 * 报告里的误差数据全部来自这个文件。
 *
 * 运行：node tools/exp2_taskA.mjs
 */

import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';

import { createModel, forwardKinematics } from '../src/analysis/fk.js';
import { solveTipIK, flangePose, flangePoseNested, tipPoint, jogStep, toolAxes } from '../src/robot/jogFrames.js';
import {
  solveToolFromPoses, makeUserFrame, verifyUserFrame, roundTripError, pointToUser
} from '../src/robot/calibration.js';

const ROOT = join(dirname(fileURLToPath(import.meta.url)), '..');
const D2R = Math.PI / 180;
const R2D = 180 / Math.PI;

const mj = JSON.parse(readFileSync(join(ROOT, 'assets', 'robot-model-tip.json'), 'utf8'));
const model = createModel(mj);
model.flangeNode = mj.flangeNode;
model.toolNode = mj.toolNode;
model.toolOffsetFlange = mj.toolOffsetFlange;

const TRUE_OFFSET = mj.toolOffsetFlange;          // 四点法要还原的"真值"
const TOOL_TIP = mj.toolTipLocal;

const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const fmt = (v, n = 4) => Number(v).toFixed(n);

/* ───────────── 姿态差（两个旋转矩阵之间的夹角，度） ───────────── */
// R 用三层嵌套：[[r00,r01,r02],[r10,r11,r12],[r20,r21,r22]]
function rotAngleDeg(R1, R2) {
  let tr = 0;                                   // tr(R1ᵀR2) = Σ_i Σ_k R1[k][i]·R2[k][i]
  for (let i = 0; i < 3; i++) {
    for (let k = 0; k < 3; k++) tr += R1[k][i] * R2[k][i];
  }
  const c = Math.max(-1, Math.min(1, (tr - 1) / 2));
  return Math.acos(c) * R2D;
}

/* ───────────── 1. 造 4 个"碰同一点、姿态不同"的示教点 ───────────── */

// 标定针尖的位置：取一个正常构型下的刀尖位置，保证可达
const seed0 = [0, -10 * D2R, 20 * D2R, 0, 20 * D2R, 0].map((v, i) =>
  Math.max(model.lower[i], Math.min(model.upper[i], v)));
const P_FIX = tipPoint(model, seed0, TRUE_OFFSET);

console.log('标定针尖（基坐标）=', P_FIX.map((v) => fmt(v, 4)).join(', '), 'u');

// 用不同的初值解同一个点：位置解唯一但姿态不唯一（6 关节 / 3 约束）
const seedPool = [
  [30, -40, 30, 20, 10, -30],
  [-30, 10, 50, -20, 30, 40],
  [10, 30, -10, 30, -20, 10],
  [-20, -30, 10, -10, 20, -20],
  [40, 0, 40, 10, 40, 20],
  [-40, -20, 20, 0, -30, 0],
  [0, 20, 10, -20, 10, 30],
  [20, -20, 40, 20, 0, -10]
];

const solved = [];
for (const s of seedPool) {
  const q0 = s.map((d) => d * D2R);
  const r = solveTipIK({ model, q0, target: P_FIX, toolOffset: TRUE_OFFSET, maxIter: 200 });
  if (r.ok) {
    const pose = flangePoseNested(model, r.q);   // 四点法要三层嵌套的 R
    solved.push({ q: r.q, p: pose.p, R: pose.R, err: r.error });
  }
}
console.log(`参与筛选的初值 ${seedPool.length} 个，收敛 ${solved.length} 个`);

// 挑姿态最分散的 4 个（贪心：先取第一个，再每次取与已选集合"最小姿态角"最大的）
function pickSpread(list, k) {
  const chosen = [list[0]];
  while (chosen.length < k && chosen.length < list.length) {
    let best = null, bestMin = -1;
    for (const cand of list) {
      if (chosen.includes(cand)) continue;
      const minAng = Math.min(...chosen.map((c) => rotAngleDeg(c.R, cand.R)));
      if (minAng > bestMin) { bestMin = minAng; best = cand; }
    }
    if (!best) break;
    chosen.push(best);
  }
  return chosen;
}

const poses4 = pickSpread(solved, 4);
console.log('\n选出的 4 个位姿（两两姿态夹角，度）：');
for (let i = 0; i < poses4.length; i++) {
  const row = poses4.map((c, j) => (i === j ? '   —' : fmt(rotAngleDeg(poses4[i].R, poses4[j].R), 2).padStart(6)));
  console.log(`  P${i + 1} ` + row.join(' '));
}

/* ───────────── 2. 跑四点法 ───────────── */

const tool = solveToolFromPoses(poses4.map((p) => ({ p: p.p, R: p.R })));

const offsetErr = norm(tool.offset.map((v, i) => v - TRUE_OFFSET[i]));
const tipPosErr = norm(tool.fixedPoint.map((v, i) => v - P_FIX[i]));

console.log('\n===== 工具坐标系（四点法）=====');
console.log('真值 offset   =', TRUE_OFFSET.map((v) => fmt(v, 6)).join(', '), ` |offset| = ${fmt(norm(TRUE_OFFSET))} u`);
console.log('解出 offset   =', tool.offset.map((v) => fmt(v, 6)).join(', '), ` |offset| = ${fmt(norm(tool.offset))} u`);
console.log(`offset 误差   = ${offsetErr.toExponential(3)} u = ${(offsetErr * 100).toExponential(3)} mm`);
console.log(`针尖 误差     = ${tipPosErr.toExponential(3)} u = ${(tipPosErr * 100).toExponential(3)} mm`);
console.log(`四点残差 RMS  = ${(tool.rms * 100).toExponential(3)} mm，最大 ${(tool.maxError * 100).toExponential(3)} mm`);
console.log('各点残差(u)   =', tool.residuals.map((v) => v.toExponential(2)).join(', '));

// 对照组：故意用"姿态几乎一样"的 4 个点 —— 这正是 PPT 第 24 页第 ⑤ 条
// "标定结果每次差异大：采样位形退化 / 4 点近共面"。
const nearDupes = [];
for (let k = 0; k < 4; k++) {
  const q0 = seed0.map((v, i) => v + (k - 1.5) * 0.5 * D2R * (i % 2 ? -1 : 1)); // 每个关节挪 ≤0.75°
  const r = solveTipIK({ model, q0, target: P_FIX, toolOffset: TRUE_OFFSET, maxIter: 200 });
  if (r.ok) nearDupes.push({ q: r.q, ...flangePoseNested(model, r.q) });
}

// 数据无噪声时四点法是精确的，退化与否都解得对 —— 所以要看它怕不怕噪声。
// 给每个示教点加 0.05 mm 的位置噪声（相当于人手示教的重复性），比 30 次。
function mulberry(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function noiseTest(poses, sigmaU, trials = 30) {
  const rnd = mulberry(20261127);
  const errs = [];
  for (let t = 0; t < trials; t++) {
    const noisy = poses.map((p) => ({
      p: p.p.map((v) => v + (rnd() - 0.5) * 2 * sigmaU),
      R: p.R
    }));
    try {
      const sol = solveToolFromPoses(noisy);
      errs.push(norm(sol.offset.map((v, i) => v - TRUE_OFFSET[i])) * 100);
    } catch {
      errs.push(NaN);
    }
  }
  const good = errs.filter((v) => Number.isFinite(v));
  return {
    trials,
    failed: errs.length - good.length,
    maxMM: Math.max(...good),
    meanMM: good.reduce((a, b) => a + b, 0) / good.length
  };
}

const SIGMA = 0.0005;   // 0.05 mm
const noiseSpread = noiseTest(poses4, SIGMA);
const noiseDegenerate = noiseTest(nearDupes, SIGMA);
const spreadMin = Math.min(...poses4.flatMap((a, i) =>
  poses4.slice(i + 1).map((b) => rotAngleDeg(a.R, b.R))));
const dupeMin = Math.min(...nearDupes.flatMap((a, i) =>
  nearDupes.slice(i + 1).map((b) => rotAngleDeg(a.R, b.R))));

const degenerateResult = {
  sigmaMM: SIGMA * 100,
  spread: { minAngleDeg: spreadMin, ...noiseSpread },
  degenerate: { minAngleDeg: dupeMin, ...noiseDegenerate }
};

console.log('\n===== 姿态分散度对标定误差的影响（每点加 0.05 mm 噪声，各 30 次）=====');
console.log(`姿态分散（最小夹角 ${fmt(spreadMin, 1)}°）：offset 误差 最大 ${fmt(noiseSpread.maxMM, 3)} mm，平均 ${fmt(noiseSpread.meanMM, 3)} mm`);
console.log(`姿态退化（最小夹角 ${fmt(dupeMin, 2)}°）：offset 误差 最大 ${fmt(noiseDegenerate.maxMM, 3)} mm，平均 ${fmt(noiseDegenerate.meanMM, 3)} mm`);
console.log(`→ 放大 ${fmt(noiseDegenerate.meanMM / Math.max(noiseSpread.meanMM, 1e-9), 1)} 倍`);

/* ───────────── 3. 用户坐标系（三点法） ───────────── */

// 造一块"斜着放在工作台上"的工件：
// 基座绕 Z 转 25°、再绕 X 倾 18°，用户系三轴就是这个朝向。
const TILT_DEG = 18;
const YAW_DEG = 25;

function rotZ(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, -s, 0], [s, c, 0], [0, 0, 1]];
}
function rotX(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[1, 0, 0], [0, c, -s], [0, s, c]];
}
const matMul3 = (A, B) => A.map((row) => [0, 1, 2].map((j) => row[0] * B[0][j] + row[1] * B[1][j] + row[2] * B[2][j]));

const R_wp = matMul3(rotZ(YAW_DEG * D2R), rotX(TILT_DEG * D2R));
const ux = [R_wp[0][0], R_wp[1][0], R_wp[2][0]];
const uy = [R_wp[0][1], R_wp[1][1], R_wp[2][1]];

const O_WP = [-1.0, 6.5, -8.0];
const addv = (a, b, k) => [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
const Q0 = O_WP;
const QX = addv(O_WP, ux, 2.0);        // X 轴正方向上一点
const QY = addv(O_WP, uy, 1.5);        // XY 平面内 Y 正侧一点

function gotoPoint(target, qGuess) {
  const r = solveTipIK({ model, q0: qGuess, target, toolOffset: TRUE_OFFSET, maxIter: 250 });
  return r;
}

const r0 = gotoPoint(Q0, seed0);
const r1 = gotoPoint(QX, r0.q);
const r2 = gotoPoint(QY, r0.q);

const taught = [Q0, QX, QY].map((t, i) => {
  const r = [r0, r1, r2][i];
  return tipPoint(model, r.q, TRUE_OFFSET);      // 实际到达的点（示教记录到的点）
});

const userFrame = makeUserFrame(taught[0], taught[1], taught[2]);
const uver = verifyUserFrame(userFrame, taught);
const uTrip = roundTripError(userFrame, taught);

console.log('\n===== 用户坐标系（三点法）=====');
console.log('原点 O      =', taught[0].map((v) => fmt(v, 4)).join(', '));
console.log('X 轴       =', userFrame.x.map((v) => fmt(v, 6)).join(', '));
console.log('Y 轴       =', userFrame.y.map((v) => fmt(v, 6)).join(', '));
console.log('Z 轴       =', userFrame.z.map((v) => fmt(v, 6)).join(', '));
console.log(`正交性 max  = ${uver.maxOrthogonality.toExponential(3)}（0 表示三轴严格正交）`);
console.log(`往返误差    = ${(uTrip * 100).toExponential(3)} mm`);
console.log('三点在用户系下的坐标：');
[0, 1, 2].forEach((i) => {
  const u = pointToUser(userFrame, taught[i]);
  console.log(`   P${i} = (${u.map((v) => fmt(v, 4)).join(', ')})`);
});

// 倾斜角：用户系 Z 轴与基座 Z 轴的夹角，说明"工件确实是斜着放的"
const tiltDeg = Math.acos(Math.abs(userFrame.z[2])) * R2D;
console.log(`用户系相对基座倾斜 ${fmt(tiltDeg, 2)}°`);

/* ───────────── 4. 四种坐标点动的方向一致性 ───────────── */

const JOG_STEP_U = 0.10;                 // 10 mm
const JOG_STEP_DEG = 1.0;

const startQ = r0.q;                     // 用三点法第一点的构型做起手
const jogRows = [];

for (const mode of ['joint', 'base', 'tool', 'user']) {
  const axes = mode === 'joint' ? model.joints.map((_, i) => i) : [0, 1, 2];
  for (const axis of axes) {
    const step = mode === 'joint' ? JOG_STEP_DEG * D2R : JOG_STEP_U;
    const r = jogStep({
      model, q: startQ, toolOffset: TRUE_OFFSET,
      mode, axis, step, userFrame
    });
    const cmd = r.commanded;
    const ach = r.achieved;
    jogRows.push({
      mode,
      axis: mode === 'joint' ? `J${axis}` : 'XYZ'[axis],
      step: mode === 'joint' ? `${JOG_STEP_DEG}°` : `${JOG_STEP_U * 100} mm`,
      ok: r.ok,
      movedMM: norm(ach) * 100,
      angleErrorDeg: r.angleErrorDeg,
      errorMM: r.error * 100,
      note: r.note || ''
    });
  }
}

console.log('\n===== 四种坐标点动（各轴按一下）=====');
console.log('模式      轴   步长     实际位移     方向偏差      逆解残差');
for (const r of jogRows) {
  const ang = r.angleErrorDeg === null ? '   —（关节模式）' : `${fmt(r.angleErrorDeg, 3)}°`.padStart(10);
  console.log(
    `${r.mode.padEnd(6)} ${r.axis.padEnd(3)} ${r.step.padStart(7)}  ` +
    `${fmt(r.movedMM, 3).padStart(8)} mm ${ang}  ${(r.errorMM).toExponential(2)} mm`
  );
}

const dirErr = jogRows.filter((r) => r.angleErrorDeg !== null).map((r) => r.angleErrorDeg);
console.log(`\n非关节模式的方向偏差：最大 ${fmt(Math.max(...dirErr), 4)}°，平均 ${fmt(dirErr.reduce((a, b) => a + b, 0) / dirErr.length, 4)}°`);

/* ───────────── 5. 写报告数据 ───────────── */

const out = {
  generatedAt: new Date().toISOString(),
  model: {
    source: mj.source,
    jointOrder: mj.jointOrder,
    limits: model.joints.map((j) => ({ name: j.name, deg: [j.lower * R2D, j.upper * R2D] })),
    zeroTcp: mj.zeroTcp,
    toolTipLocal: TOOL_TIP,
    toolOffsetFlange: TRUE_OFFSET,
    toolLengthMM: norm(TRUE_OFFSET) * 100
  },
  tool: {
    method: '四点法（最小二乘，12 方程 6 未知）',
    trueOffset: TRUE_OFFSET,
    solvedOffset: tool.offset,
    offsetErrorMM: offsetErr * 100,
    fixedPoint: tool.fixedPoint,
    fixedPointErrorMM: tipPosErr * 100,
    residualsMM: tool.residuals.map((v) => v * 100),
    rmsMM: tool.rms * 100,
    maxErrorMM: tool.maxError * 100,
    poses: poses4.map((p) => ({ p: p.p, R: p.R })),
    poseSpreadDeg: poses4.map((a, i) => poses4.map((b, j) => (i === j ? null : rotAngleDeg(a.R, b.R))))
  },
  degenerate: degenerateResult,
  user: {
    method: '三点法（原点 → X 方向 → XY 平面内 Y 侧）',
    taughtPoints: taught,
    origin: userFrame.origin,
    axes: { x: userFrame.x, y: userFrame.y, z: userFrame.z },
    maxOrthogonality: uver.maxOrthogonality,
    roundTripErrorMM: uTrip * 100,
    tiltDeg,
    userCoordsOfPoints: taught.map((p) => pointToUser(userFrame, p))
  },
  jog: {
    stepMM: JOG_STEP_U * 100,
    stepDeg: JOG_STEP_DEG,
    rows: jogRows,
    maxAngleErrorDeg: Math.max(...dirErr),
    meanAngleErrorDeg: dirErr.reduce((a, b) => a + b, 0) / dirErr.length
  }
};

mkdirSync(join(ROOT, 'report'), { recursive: true });
writeFileSync(join(ROOT, 'report', 'exp2_taskA.json'), JSON.stringify(out, null, 2), 'utf8');
console.log('\n已写 report/exp2_taskA.json');
