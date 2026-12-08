// ============================================================
// V3 Local V / 窗口扫描（12.txt §10）
// 窗口判内外：cube 用三方向扫描线投票（复用 scanInside，ray origin 全局 bbox 外）；
// sphere 用微网格逐点 6 方向射线投票（isInside，旋转天然不变）。
// V = 窗口内金属体积 = 内部点占比 × 窗口体积。
// 窗口扫描结果（inside + insidePts）同时供 Local A 复用（windowA.areaFromScan）——
// 每点只扫一次窗口，V/A 零重复射线。
// 不求 CAD 级精度（"足够准确 + 浏览器可运行"）。
// 纯引擎模块，Node 可测。
// ============================================================
import { scanInside } from '../distanceField.js';
import { isInside } from '../mesh3d.js';
import { V3_DEFAULTS } from './configV3.js';

/**
 * 窗口扫描：微网格判内外
 * @param {THREE.BufferGeometry} geometry
 * @param {number[]} p         窗口中心（ENGINE 坐标）
 * @param {number} R           窗口半径（cube 半边长 / sphere 半径）
 * @param {number[]} globalMin 全局模型 bbox min（射线起点外推基准）
 * @param {number} g           微网格（每轴点数）
 * @param {'cube'|'sphere'} [type]
 * @returns {{
 *   inside:Uint8Array, g, vs, bounds, n, type, R,
 *   insidePts:number[][]   // 内部点坐标（A 复用，避免二次扫描）
 * }}
 */
export function windowScan(geometry, p, R, globalMin, g = 7, type = 'cube') {
  const bounds = { min: [p[0] - R, p[1] - R, p[2] - R], max: [p[0] + R, p[1] + R, p[2] + R] };
  if (type === 'sphere') return windowScanSphere(geometry, p, R, g);
  const vs = (2 * R) / g;
  const inside = scanInside(geometry, bounds, g, vs, globalMin);
  const insidePts = [];
  for (let i = 0; i < g; i++) for (let j = 0; j < g; j++) for (let k = 0; k < g; k++) {
    const gi = (i * g + j) * g + k;
    if (!inside[gi]) continue;
    insidePts.push([bounds.min[0] + (i + 0.5) * vs, bounds.min[1] + (j + 0.5) * vs, bounds.min[2] + (k + 0.5) * vs]);
  }
  return { inside, g, vs, bounds, n: g * g * g, type, R, insidePts };
}

/** sphere 窗口：内缩均匀网格（避开球面边界判内外噪声）+ 逐点 6 方向射线投票 */
function windowScanSphere(geometry, p, R, g) {
  const vs = (2 * R) / (g - 1);
  const half = R * (1 - 1 / (g + 1));
  const r2 = R * R;
  const cand = [], candIdx = [];
  for (let i = 0; i < g; i++) for (let j = 0; j < g; j++) for (let k = 0; k < g; k++) {
    const q = [p[0] - half + i * vs, p[1] - half + j * vs, p[2] - half + k * vs];
    if ((q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2 + (q[2] - p[2]) ** 2 > r2) continue;
    cand.push(q);
    candIdx.push((i * g + j) * g + k);
  }
  const inside = new Uint8Array(g * g * g);
  const insidePts = [];
  for (let t = 0; t < cand.length; t++) {
    if (isInside(geometry, cand[t], 6)) {
      inside[candIdx[t]] = 1;
      insidePts.push(cand[t]);
    }
  }
  return { inside, g, vs, bounds: null, n: g * g * g, type: 'sphere', R, insidePts };
}

/** 体积（窗口内金属体积，内部点占比 × 窗口体积） */
export function volumeFromScan(win) {
  let n = 0;
  for (let i = 0; i < win.inside.length; i++) if (win.inside[i]) n++;
  const winV = win.type === 'cube' ? Math.pow(2 * win.R, 3) : (4 / 3) * Math.PI * win.R ** 3;
  return { v: winV * (n / win.n), ratio: n / win.n, winV, nInside: n, nTotal: win.n };
}

/** 统一入口：按 windowType 分发（buildModulusField 用） */
export function localVolume(geometry, p, R, globalMin, opts = {}) {
  const o = { ...V3_DEFAULTS, ...opts };
  return volumeFromScan(windowScan(geometry, p, R, globalMin, o.windowMicroGrid, o.windowType));
}
