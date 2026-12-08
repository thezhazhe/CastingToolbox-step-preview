// ============================================================
// V3 Peak / Region / Multi-scale / Representative / Confidence
// 检测规则只保留 5 条（12.txt §13）：
//   1. Local M peak（细化场上 6 邻域局部极大）
//   2. Minimum prominence（峰 vs 邻域谷）
//   3. Minimum spatial separation（NMS）
//   4. High-M connected region（BFS ≥ ratio×peak）
//   5. Multi-scale stability（0.5×/1.0×/2.0× 窗口，位置漂移 + M 变异系数）
// NO_HOTSPOT = 算法自然结果（无显著峰），无任何模型硬编码（12.txt §23）。
// 代表点：region centroid → isInside 校验（空腔/管内/外部 → fallback 最高 M 点，§14）。
// 纯引擎模块，Node 可测。
// ============================================================
import { buildModulusField } from './modulusField.js';
import { gridNeighbors6 } from './sampling.js';
import { isInside } from '../mesh3d.js';
import { V3_DEFAULTS } from './configV3.js';

/**
 * 峰检测：6 邻域局部极大 + 全局背景显著性（prominence）+ NMS
 * 局部极大对"锥形顶点"（cube 中心/plate 中心）仍然有效——顶点是局部极大；
 *   "平滑锥形无极大"是邻域 prominence 判据的误区（那是 V2.3 修过的方向）。
 * 显著性 vs 全局背景 p50（非邻域谷）：均匀件（cube 表面层/plate 表面层）
 *   M 低于背景 → prom 负/小 → 拒；真厚区（凸台/法兰）M 远高于背景 → 过。
 * @param {Float64Array} M        细化 M 场（对齐 sample.pts 顺序）
 * @param {{pts:number[][], gridToPt:Int32Array, gs:number, insideIdx:number[], stride:number}} sample
 * @param {{R:Float64Array}} field
 * @param {object} opts
 * @returns {Array<{pt:number, gi:number, M:number, prominence:number, R:number}>} 降序
 */
export function findPeaks(M, sample, field, opts = {}) {
  const o = { ...V3_DEFAULTS, ...opts };
  const backgroundM = o.backgroundM ?? 0;   // 全局背景（粗场 p50）
  const { gridToPt, gs, insideIdx } = sample;
  const stride = sample.stride ?? 1;
  const n = insideIdx.length;
  const peaks = [];

  for (let t = 0; t < n; t++) {
    const m = M[t];
    if (m <= 0) continue;
    const gi = insideIdx[t];
    const nbrs = gridNeighbors6(gridToPt, gs, gi, stride);
    // 无邻居（采样边界/孤点）→ 拒绝（边界点无法判定局部极大）
    if (!nbrs.length) continue;
    // 6 邻域局部极大（邻居严格更大才否定——等高高原的每个点都是极大，
    //   由 NMS 的"M 相近合并"统一为一个候选）
    let isMax = true;
    for (const nb of nbrs) {
      if (M[nb] > m) { isMax = false; break; }
    }
    if (!isMax) continue;
    // 显著性 vs 全局背景（粗场 p50）：均匀件表面层（M < 背景）→ prom ≤ 0 拒
    const prom = backgroundM > 0 ? (m - backgroundM) / m : 1;
    if (prom < o.peakProminenceMin) continue;
    peaks.push({ pt: t, gi, M: m, prominence: prom, R: field.R[t] });
  }

  peaks.sort((a, b) => b.M - a.M);

  // NMS：按 M 降序，间距 < ratio × R_medium(较大者) **且 M 差 < peakMergeRatio** → 合并
  //   （同高原合并为 1 个候选；台阶/过渡带——距离近但 M 差大——保留为独立候选，
  //   这是 uniform 判据区分"单结构均匀件"与"多结构"的关键）
  const kept = [];
  for (const p of peaks) {
    let tooClose = false;
    for (const q of kept) {
      const r = Math.max(p.R, q.R);
      const d = Math.hypot(
        sample.pts[p.pt][0] - sample.pts[q.pt][0],
        sample.pts[p.pt][1] - sample.pts[q.pt][1],
        sample.pts[p.pt][2] - sample.pts[q.pt][2],
      );
      if (d < o.peakSeparationRatio * r && Math.abs(p.M - q.M) / Math.max(p.M, q.M) < o.peakMergeRatio) {
        tooClose = true; break;
      }
    }
    if (!tooClose) kept.push(p);
  }
  return kept;
}

/**
 * 多尺度验证（12.txt §8）：峰点 0.5×/1.0×/2.0× 窗口算 M，
 * 邻域（±R_small 内细化场点）各尺度最高 M 点位置 → 漂移；3 尺度 M 变异系数。
 * @param {THREE.BufferGeometry} geometry
 * @param {object} sample
 * @param {number} ptIdx  峰点（细化场采样索引）
 * @param {object} opts
 * @returns {{
 *   Ms:[number,number,number], drifts:[number,number], cv:number,
 *   stable:boolean, stability:number,   // 0~1
 *   bestPt:number, bestM:number          // k=1.0 尺度邻域最高点（峰爬山用）
 * }}
 */
export function multiscaleVerify(geometry, sample, ptIdx, opts = {}) {
  const o = { ...V3_DEFAULTS, ...opts, windowMicroGrid: opts.windowMicroGrid ?? V3_DEFAULTS.windowMicroGridRefine };
  const p = sample.pts[ptIdx];
  const char = sample.char[ptIdx] !== null && sample.char[ptIdx] > 0 ? sample.char[ptIdx] : o.charFloor;

  const Ms = [];
  const drifts = [];
  const kArr = o.windowK; // [0.5, 1.0, 2.0]
  let climbPt = ptIdx, climbM = -1;   // k=1.0 尺度邻域最高点（峰爬山）

  // 邻域候选点：±R 内细化场点，步长控制最多 ~64 个（防大 char 邻域全算窗口）
  const candAll = [];
  for (let t = 0; t < sample.pts.length; t++) {
    if (t === ptIdx) continue;
    const q = sample.pts[t];
    const d = Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]);
    if (d <= kArr[2] * char) candAll.push(t);
  }
  const step = Math.max(1, Math.ceil(candAll.length / 64));

  for (const k of kArr) {
    const r = Math.max(o.charFloor, k * char);
    // 单点 3 尺度 M（直接用窗口计算，不做全场）
    const f = buildModulusField(geometry, sample, opts, k, [ptIdx]);
    Ms.push(f.M[0]);
    // 该尺度下邻域最高 M 点 → 位置漂移
    // 等高容差：邻域最高点 M 与峰 M 相差 <2% → 同一高原（数值噪声），drift=0。
    //   实测：boss 凸台 M 高原 ~14.9（三尺度同值），"最高点"随网格相位在
    //   高原上漂移 13-45mm（伪漂移）→ 真峰被拒。真伪峰（凸台边缘 M=7 vs 中心 14.9）
    //   差异 >2% → drift 保持 → 拒绝 ✓
    let bestPt = ptIdx, bestM = -1, bestDrift = Infinity;
    for (let c = 0; c < candAll.length; c += step) {
      const t = candAll[c];
      const q = sample.pts[t];
      const d = Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]);
      if (d > r) continue;
      const f2 = buildModulusField(geometry, sample, opts, k, [t]);
      if (f2.M[0] > bestM) { bestM = f2.M[0]; bestPt = t; }
    }
    if (bestPt !== ptIdx) {
      bestDrift = (bestM <= f.M[0] * 1.02)
        ? 0                                              // 等高高原 → 无物理漂移
        : Math.hypot(sample.pts[bestPt][0] - p[0], sample.pts[bestPt][1] - p[1], sample.pts[bestPt][2] - p[2]);
    } else {
      bestDrift = 0;
    }
    drifts.push(bestDrift);
    // 记录 k=1.0（主尺度）的邻域最高点——主流程峰爬山用：
    // 网格相位可能让采样点偏离真顶点（凸台中心），爬山收敛到邻域最高点
    if (k === kArr[1] && bestM > climbM) { climbM = bestM; climbPt = bestPt; }
  }

  // 3 尺度 M 变异系数（≤ multiscaleModulusSpread → 尺度稳健）
  const mean = Ms.reduce((a, b) => a + b, 0) / Ms.length;
  const std = mean > 0 ? Math.sqrt(Ms.reduce((a, b) => a + (b - mean) ** 2, 0) / Ms.length) / mean : 1;
  const cv = std;

  // 稳定判定：漂移 ≤ 0.5×R_medium，且至少 multiscaleMinScales 个尺度 M ≥ 0.6×maxM
  const rMed = Math.max(o.charFloor, 1.0 * char);
  const maxM = Math.max(...Ms);
  let scales = 0;
  for (const m of Ms) if (maxM > 0 && m >= 0.6 * maxM) scales++;
  const maxDrift = Math.max(...drifts);
  const stable = maxDrift <= o.multiscaleStableDrift * rMed && scales >= o.multiscaleMinScales && cv <= o.multiscaleModulusSpread;

  // stability 0~1：漂移项 + 尺度项 + CV 项
  const driftScore = Math.max(0, 1 - maxDrift / (o.multiscaleStableDrift * rMed));
  const scaleScore = scales / kArr.length;
  const cvScore = Math.max(0, 1 - cv / o.multiscaleModulusSpread);
  const stability = 0.4 * driftScore + 0.3 * scaleScore + 0.3 * cvScore;

  return { Ms, drifts, cv, stable, stability, rMed, bestPt: climbPt, bestM: climbM };
}

/**
 * Region 提取：峰出发 BFS（6 邻域，M ≥ regionGrowRatio × M_peak）
 * @param {Float64Array} M
 * @param {object} sample
 * @param {number} peakPt
 * @param {object} opts
 * @returns {{pts:number[], volume:mm³, centroid:[x,y,z], meanM:number, maxM:number, regionArea:mm²}}
 */
export function extractRegion(M, sample, peakPt, opts = {}) {
  const o = { ...V3_DEFAULTS, ...opts };
  const { gridToPt, gs, insideIdx, vs } = sample;
  const peakM = M[peakPt];
  const threshold = peakM * o.regionGrowRatio;
  const cellVol = vs ** 3;

  const visited = new Uint8Array(insideIdx.length);
  const pts = [];
  const queue = [peakPt];
  visited[peakPt] = 1;
  while (queue.length) {
    const t = queue.pop();
    pts.push(t);
    const gi = insideIdx[t];
    for (const nb of gridNeighbors6(gridToPt, gs, gi, sample.stride ?? 1)) {
      if (visited[nb]) continue;
      if (M[nb] < threshold) continue;
      visited[nb] = 1;
      queue.push(nb);
    }
  }

  const volume = pts.length * cellVol;
  let sumM = 0, maxM = 0;
  let cx = 0, cy = 0, cz = 0;
  for (const t of pts) {
    sumM += M[t];
    if (M[t] > maxM) maxM = M[t];
    cx += sample.pts[t][0]; cy += sample.pts[t][1]; cz += sample.pts[t][2];
  }
  const meanM = pts.length ? sumM / pts.length : peakM;
  return {
    pts,
    volume,
    centroid: pts.length ? [cx / pts.length, cy / pts.length, cz / pts.length] : sample.pts[peakPt],
    meanM, maxM,
    regionArea: meanM > 1e-9 ? volume / meanM : 0,   // regionVolume / meanM（物理一致性）
  };
}

/**
 * 代表点：region centroid → isInside 校验 → fallback 最高 M 点
 * @returns {[x,y,z]}
 */
export function representativePoint(geometry, sample, region) {
  const c = region.centroid;
  // centroid 必须位于真实金属区域（空腔/管内/外部/薄壁 → fallback，12.txt §14）
  if (isInside(geometry, c, 6)) return c;
  // fallback：region 内最高 M 点（峰点）
  return sample.pts[region.pts[0]];
}

/**
 * 置信度评分（12.txt §22）：normalizedM + prominence + volumeNorm + stability
 * @param {number} normalizedM  M/Mmax（全域，调用方算）
 * @returns {{confidence:number, scores:{modulus, prominence, volume, stability}}}
 */
export function computeConfidence(normalizedM, prominence, region, modelVolume, stability, opts = {}) {
  const o = { ...V3_DEFAULTS, ...opts };
  const { modulus: w1, prominence: w2, volume: w3, stability: w4 } = o.confWeights;
  const sMod = Math.max(0, Math.min(1, normalizedM));
  const sVol = modelVolume > 0 ? Math.min(1, region.volume / (modelVolume * 0.05)) : 0;  // region ≥5% 模型体积 → 满分
  const confidence = Math.max(0, Math.min(1, w1 * sMod + w2 * prominence + w3 * sVol + w4 * stability));
  return { confidence, scores: { modulus: sMod, prominence, volume: sVol, stability } };
}
