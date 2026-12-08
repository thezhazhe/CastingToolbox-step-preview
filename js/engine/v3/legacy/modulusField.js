// ============================================================
// V3 Local Thermal Modulus Field：M(x,y,z) = V_local / A_local（12.txt §7/§12）
// 单尺度场（medium）+ 调用方降采样（stride）控制粗场成本；
// 多尺度只在峰点验证（peakRegion.js）。
// 窗口半径 R = k × char(p)（局部壁厚），char 由采样层（coarseSample/refineSample）给出。
// 尺度不变性：char 线性缩放 → R 线性 → M ~ R（M(10×) ≈ 10×M(1×)，12.txt §20）。
// 纯引擎模块，Node 可测。
// ============================================================
import { windowScan, volumeFromScan } from './windowV.js';
import { areaFromScan } from './windowA.js';
import { V3_DEFAULTS } from './configV3.js';

/**
 * 在采样点集上计算单尺度 M 场
 * @param {THREE.BufferGeometry} geometry
 * @param {{pts:number[][], char:(number|null)[], vs:number, globalMin:number[], bounds}} sample
 *   coarseSample / refineSample 的结果（已按 stride 降密度）
 * @param {object} [opts]
 * @param {number} [k]         窗口系数（默认 1.0 = medium）
 * @param {number[]} [idxOnly] 只算指定索引（多尺度峰验证用；null = 全部）
 * @returns {{
 *   M:Float64Array, V:Float64Array, A:Float64Array, R:Float64Array,
 *   idx:number[],           // 已算点的采样索引
 *   maxM:number, minM:number, meanM:number,
 *   ms:number, perMs:number
 * }}
 */
export function buildModulusField(geometry, sample, opts = {}, k = 1.0, idxOnly = null) {
  const o = { ...V3_DEFAULTS, ...opts };
  const t0 = Date.now();
  const { pts, char, globalMin, bounds } = sample;
  const n = pts.length;

  // 计算窗口半径上限：R ≤ capRatio × 模型主维（防均匀厚块 R=窗口=全模型 → O(N×M)）
  const mdim = Math.max(bounds.max[0] - bounds.min[0], bounds.max[1] - bounds.min[1], bounds.max[2] - bounds.min[2]);
  const capR = o.windowSizeCapRatio * mdim;

  const idx = idxOnly ? [...idxOnly] : [...Array(n).keys()];

  const M = new Float64Array(idx.length);
  const V = new Float64Array(idx.length);
  const A = new Float64Array(idx.length);
  const R = new Float64Array(idx.length);

  let perMs = 0;
  for (let t = 0; t < idx.length; t++) {
    const i = idx[t];
    const c = char[i];
    let r = (c !== null && c > 0) ? k * c : k * o.charFloor;
    r = Math.max(o.charFloor, Math.min(r, capR));
    // 窗口外扩（该点金属团块的散热面判定）：
    //   条件 1：A=0（窗口全在金属内部，无散热面）→ 团块应扩展到散热面
    //   条件 2：窗口内金属占比 > windowFillMax → 窗口未覆盖该点主要散热面
    //     （cube 过渡层 R=32.5 占比 0.8 只切到最近表面，M 虚高 52 →
    //       外扩到占比 0.45 覆盖全模型 → M=16.7 均匀场）
    //   步进 ×2（×1.5 会停在切表面中间态）；capR 上限（窗口不超模型尺度）
    let win = windowScan(geometry, pts[i], r, globalMin, o.windowMicroGrid, o.windowType);
    let tv = volumeFromScan(win);
    let ta = areaFromScan(geometry, win);
    let tries = 0;
    while ((ta.area <= 1e-9 || tv.ratio > o.windowFillMax) && r < capR && tries++ < 5) {
      r = Math.min(r * 2.0, capR);
      win = windowScan(geometry, pts[i], r, globalMin, o.windowMicroGrid, o.windowType);
      tv = volumeFromScan(win);
      ta = areaFromScan(geometry, win);
    }
    R[t] = r;
    perMs += ta.ms;
    V[t] = tv.v;
    A[t] = ta.area;
    // 全模型回退：窗口覆盖模型大部分时（V ≥ 70% 模型体积），微网格分辨率不足
    // （窗口远大于模型 → 模型在窗口网格上只有几格 → A 低估 → M 虚高）。
    // 此时该点团块 ≈ 全模型 → M = 模型 V/A（解析精确）。
    // 实测：cube 角部窗口 190³ → A 低估 45% → M 虚高 40；回退后 M=16.7 ✓。
    //   阈值 0.7：cube 表面附近点（窗口 V=0.81×模型）也回退 → 场均匀；
    //   boss 凸台窗口 V=0.58×模型 → 不回退 → 凸台峰保持 ✓
    let m = A[t] > 1e-9 ? V[t] / A[t] : 0;
    if (o.modelVolume > 0 && V[t] >= 0.7 * o.modelVolume) {
      m = o.modelVolume / Math.max(o.modelArea, 1e-9);
    }
    // 特征尺寸上界：M ≤ d（d = 到表面距离）。
    // 物理：切表面窗口（R 触及模型表面但未覆盖对侧散热面）A 低估 → M 虚高
    //   （cube 表面层 M=29 vs 中心 16.7 → 误报）。局部团块模数 ≤ 特征尺寸 d。
    // 实测校准：(2/3)d 会压低真实团块——boss 凸台窗口法 25 被夹到 14.9
    //   （与板区 12.3 接近 → 显著性消失 → 漏报）。d 上界：凸台 min(25, 22.4)=22.4 ✓
    //   cube 表面层 min(29, 5)=5 ✓（切表面虚高被夹）；cube 中心 16.7 < 50 ✓
    const d = sample.dists ? sample.dists[i] : null;
    if (d !== null && d > 0) m = Math.min(m, d);
    M[t] = m;
  }

  let maxM = 0, minM = Infinity, sum = 0;
  for (let t = 0; t < idx.length; t++) {
    if (M[t] > maxM) maxM = M[t];
    if (M[t] < minM) minM = M[t];
    sum += M[t];
  }
  return {
    M, V, A, R, idx,
    maxM, minM, meanM: idx.length ? sum / idx.length : 0,
    ms: Date.now() - t0, perMs,
  };
}
