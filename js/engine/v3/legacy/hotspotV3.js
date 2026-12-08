// ============================================================
// HotSpot Engine V3 · Geometry-Based Local Thermal Modulus（docs/V3_ARCHITECTURE.md）
// 数据流：STL → Validation → Metrics → Adaptive Sampling → Local V/A
//        → Modulus Field → Multi-scale Peak → Region → Ranking → Rep Position → Confidence
// 核心物理：M = V/A（Chvorinov 几何近似，12.txt §2），相对 M 比绝对值重要（§21）。
// 状态/原因复用 V2 枚举（HS_STATUS/HS_REASON 语义），HotspotResult 契约见 §33——
// 后续冒口/冷铁/浇注/缩孔/出品率模块直接读 CastingProject.hotspots[]。
// 坐标：ENGINE（STL 原始坐标）。纯引擎模块，Node 可测。
// ============================================================
import { computeBounds, computeVolume, computeArea } from '../stl.js';
import { validateMesh } from '../meshValidation.js';
import { HS_STATUS, HS_REASON } from '../hotspot.js';
import { coarseSample, refineSample, refineRegion, gridNeighbors6 } from './sampling.js';
import { buildModulusField } from './modulusField.js';
import { findPeaks, multiscaleVerify, extractRegion, representativePoint, computeConfidence } from './peakRegion.js';
import { V3_DEFAULTS } from './configV3.js';

/**
 * V3 热结分析主入口（同步版，Node 测试用）
 * @param {{vertices:Float32Array, triCount:number}} mesh
 * @param {THREE.BufferGeometry} geometry  buildMesh 结果（含 BVH）
 * @param {object} [opts] 覆盖 V3_DEFAULTS
 * @returns {{
 *   status, reason,
 *   hotspots:[{hotspotId, position:[x,y,z], peakModulus, normalizedModulus,
 *              regionVolume, regionArea, confidence, scaleStability, geometrySource}],
 *   metrics:{volume, area, bounds, triCount, wallMain, wallAvg},
 *   audit:[], debug:{coarse, refine[], elapsedMs}
 * }}
 */
export function analyzeHotspotsV3(mesh, geometry, opts = {}) {
  const o = { ...V3_DEFAULTS, ...opts };
  const t0 = Date.now();

  // 0. Mesh Validation（复用 V2 基础设施）
  const mv = validateMesh(mesh);
  if (mv.issues.some(i => i.level === 'error')) {
    return { status: HS_STATUS.INSUFFICIENT_RESOLUTION, reason: HS_REASON.INVALID_MESH, hotspots: [], metrics: metricsOf(mesh), audit: [], debug: withElapsed({}, t0) };
  }

  // 1. Geometry Metrics（12.txt §4：STL 几何输入）
  const bounds = computeBounds(mesh.vertices, mesh.triCount);
  const modelVolume = computeVolume(mesh.vertices, mesh.triCount);
  const modelArea = computeArea(mesh.vertices, mesh.triCount);
  const metrics = {
    volume: modelVolume, area: modelArea, bounds, triCount: mesh.triCount,
    size: bounds.size, center: bounds.center,
    wallMain: null, wallAvg: null,   // PHASE 4 后由细化统计填充（UI 信息用，非核心判定）
  };

  // 2. Stage A：粗采样 + 粗 M 场（候选区发现，禁 bbox/48 唯一分辨率）
  //    粗场窗口 k=1.0 保留局部结构；均匀件由"全模型回退 + 低门槛候选 + 多尺度拒绝"
  //    自然得到 NO_HOTSPOT（12.txt §23）
  const coarse = coarseSample(mesh, geometry, o, o.coarseFieldStride);
  if (!coarse.insideIdx.length) {
    return { status: HS_STATUS.INSUFFICIENT_RESOLUTION, reason: HS_REASON.NO_INSIDE_POINTS, hotspots: [], metrics, audit: [], debug: withElapsed({ coarse: { gs: coarse.gs, vs: coarse.vs, scanMs: coarse.scanMs } }, t0) };
  }
  const coarseField = buildModulusField(geometry, coarse, { ...o, windowMicroGrid: o.windowMicroGridCoarse, modelVolume, modelArea }, o.coarseWindowK);
  // 全局背景 M = 模型 V/A（Chvorinov 全模型模数，解析值）——峰显著性判据。
  // 不用粗场 p50：薄结构（flange 盘 10mm / boss 板 8mm）在粗场 vs 下无采样点
  // → p50 被厚区点主导 → 错误。模型 V/A 是解析全局背景，不受采样完备性影响：
  //   boss 凸台 25.4 vs 模型 V/A 6.2 → prom 0.76 ✓；plate 中心 18.3 vs 15 → 0.18 ✗ 拒
  const bgM = modelArea > 0 ? modelVolume / modelArea : 0;

  // 均匀件判据（粗场快路径）：局部极大点的 top2/top1 M 比值 ≥ uniformTop2Ratio
  // → 全场只有一个显著结构（均匀件锥形/高原 + 数值噪声）→ NO_HOTSPOT。
  // 关键：用"局部极大"而非"值 top2"——boss 凸台高原的值 top2≈top1（0.99）会误判
  // 均匀；局部极大 top2 = 凸台/板过渡带次级极大（0.89）→ 非均匀 ✓。
  //   实测：cube/plate/cylinder/tube/hollowRing 局部极大 top2≈0.99+ → 均匀 ✓
  //   boss 0.89、flange（盘+环）、mild 0.75 → 非均匀 → 走细化。
  // 12.txt §23：NO_HOTSPOT 是算法自然结果；性能：均匀件秒级返回。
  const coarsePeaks = coarseCandidates(coarse, coarseField, o, bgM);
  // 均匀判据：无候选，或 top1 候选的显著性不足（prom < 阈值）→ NO_HOTSPOT 快路径。
  // 显著性 vs 模型 V/A（解析全局背景，不依赖采样完备性——薄板消失不影响判定）：
  //   cube 中心 16.7 vs 16.7 → prom 0 ✓；plate 中心 18.3 vs 15 → 0.18 ✗ 拒；
  //   boss 凸台 25.4 vs 6.2 → 0.76 ✓（即使 8mm 板无采样点）；flange hub 0.8 ✓
  const uniform = !coarsePeaks.length || coarsePeaks[0].prominence < o.peakProminenceMin;
  if (uniform) {
    return {
      status: HS_STATUS.NO_HOTSPOT, reason: HS_REASON.NO_CANDIDATE, hotspots: [], metrics, audit: [],
      debug: withElapsed({ coarse: { gs: coarse.gs, vs: coarse.vs, scanMs: coarse.scanMs, fieldMs: coarseField.ms, coarsePeaks: coarsePeaks.length, maxM: coarseField.maxM, meanM: coarseField.meanM, bgM, topProm: coarsePeaks.length ? coarsePeaks[0].prominence : 0, fieldPoints: coarseField.idx.length }, uniform: true }, t0),
    };
  }

  // 3. Stage B：候选区合并（重叠区域只细化一次）+ 局部细化 + 细化 M 场 + 严格峰检测
  const debug = { coarse: { gs: coarse.gs, vs: coarse.vs, scanMs: coarse.scanMs, fieldMs: coarseField.ms, coarsePeaks: coarsePeaks.length, maxM: coarseField.maxM, meanM: coarseField.meanM, fieldPoints: coarseField.idx.length }, refine: [] };
  const refinedPeaks = [];

  // 候选区合并：间距 < mergeRatio × max(R) → 合并（大厚区一圈表面候选 → 1 个区域）
  const mergedRegions = mergeRegions(coarsePeaks, o);
  for (const reg of mergedRegions) {
    let rMed = Math.max(o.charFloor, 1.0 * reg.r);
    // MC 网格表面伪尖峰（区域尺寸 < 3×粗场 vs）→ 跳过（非真实结构）
    if (2 * rMed < 3 * coarse.vs) {
      debug.refine.push({ region: reg.pt, skipped: 'mc_artifact', r: rMed });
      continue;
    }
    // 细化区域向模型内部扩展：偏置候选（表面层/边缘）的区域必须覆盖
    // 所在结构的完整截面（锥形顶点），否则区域内"最内点"成为伪峰
    // （plate 边缘候选区域只覆盖角部 → 误报实测）。半径 = max(R, 0.5×到模型中心距离)
    const toCenter = Math.hypot(reg.pt[0] - bounds.center[0], reg.pt[1] - bounds.center[1], reg.pt[2] - bounds.center[2]);
    rMed = Math.max(rMed, 0.5 * toCenter);
    const region = refineRegion(bounds, reg.pt, rMed, o.refineMargin);
    const ref = refineSample(geometry, region, coarse.globalMin, o, o.refineFieldStride, coarse.vs);
    if (!ref.insideIdx.length) continue;
    const refField = buildModulusField(geometry, ref, { ...o, windowMicroGrid: o.windowMicroGridRefine, modelVolume, modelArea }, 1.0);
    const peaks = findPeaks(refField.M, ref, refField, { ...o, backgroundM: bgM });
    debug.refine.push({
      region: [reg.pt[0], reg.pt[1], reg.pt[2]], merged: reg.members, gs: ref.gs, vs: ref.vs, scanMs: ref.scanMs,
      fieldMs: refField.ms, fieldPoints: refField.idx.length, maxM: refField.maxM, peaks: peaks.map(p => ({ M: p.M, pt: ref.pts[p.pt] })),
    });
    for (const p of peaks) {
      refinedPeaks.push({ ...p, ref, refField });
    }
  }

  // 4. 跨区域全局 NMS + 排序（合并重叠细化区域的结果）
  const merged = globalNMS(refinedPeaks, o);

  // 5. 多尺度验证 + 峰爬山 + Region + 代表点 + 置信度
  const hotspots = [];
  const audit = [];
  for (const p of merged) {
    // 峰爬山（≤3 次）：网格相位可能让采样点偏离真顶点（凸台中心），
    //   多尺度验证给出 k=1.0 邻域最高点 → 迭代收敛到真峰（实测 boss 凸台
    //   峰 24.5 → 爬山到 28.8@凸台中心 → 验证通过）
    let peakPt = p.pt;
    for (let climb = 0; climb < 3; climb++) {
      const ms = multiscaleVerify(geometry, p.ref, peakPt, o);
      if (ms.bestPt !== peakPt && ms.bestM > (p.refField.M[peakPt] ?? 0) * 1.02) {
        peakPt = ms.bestPt;
        continue;
      }
      break;
    }
    const ms = multiscaleVerify(geometry, p.ref, peakPt, o);
    if (!ms.stable) {
      audit.push({ hotspotId: audit.length + 1, reason: 'unstable_multiscale', M: p.refField.M[peakPt], cv: ms.cv, drifts: ms.drifts });
      continue;
    }
    const region = extractRegion(p.refField.M, p.ref, peakPt, o);
    const peakM = p.refField.M[peakPt] ?? p.M;
    if (region.volume < o.regionMinVolumeMm3) {
      audit.push({ hotspotId: audit.length + 1, reason: 'tiny_region', M: peakM, volume: region.volume });
      continue;
    }
    const rep = representativePoint(geometry, p.ref, region);
    const normM = p.refField.maxM > 0 ? peakM / p.refField.maxM : 0;
    const { confidence, scores } = computeConfidence(normM, p.prominence, region, modelVolume, ms.stability, o);
    if (confidence < o.CONFIDENCE_THRESHOLD) {
      // 弱峰（如均匀件表面层下界残留、噪声）→ 不进最终列表
      audit.push({ hotspotId: audit.length + 1, reason: 'low_confidence', M: peakM, confidence });
      continue;
    }
    hotspots.push({
      hotspotId: hotspots.length + 1,
      position: rep,
      peakModulus: peakM,
      normalizedModulus: normM,
      regionVolume: region.volume,
      regionArea: region.regionArea,
      confidence,
      scaleStability: ms.stability,
      geometrySource: `refined field peak k=1.0 @(${p.ref.pts[peakPt].map(v => v.toFixed(1)).join(',')})`,
      _internal: { scores, region, ms, peakM, prominence: p.prominence },
    });
  }

  // 排序 + 爬山后去重（多峰可能收敛到同一顶点——flange 实测 2 峰 → 同一位置重复热点）
  hotspots.sort((a, b) => b.peakModulus - a.peakModulus);
  const deduped = [];
  for (const h of hotspots) {
    let dup = false;
    for (const d of deduped) {
      const r = Math.max(h._internal.ms.rMed, d._internal.ms.rMed);
      const dist = Math.hypot(h.position[0] - d.position[0], h.position[1] - d.position[1], h.position[2] - d.position[2]);
      if (dist < o.peakSeparationRatio * r) { dup = true; break; }
    }
    if (!dup) deduped.push(h);
  }
  const out = deduped.slice(0, o.maxHotspots).map(({ _internal, ...h }, i) => ({ ...h, hotspotId: i + 1 }));

  let status, reason;
  if (out.length) {
    status = HS_STATUS.OK;
    reason = null;
  } else if (audit.some(a => a.reason === 'low_confidence')) {
    // 有"真结构"但置信度不足（评分低）→ LOW_CONFIDENCE
    status = HS_STATUS.LOW_CONFIDENCE;
    reason = HS_REASON.ALL_LOW_CONFIDENCE;
  } else {
    // 无候选 / 候选全部多尺度不稳定或 region 过小（单尺度峰 = mesh artifact、
    // 均匀件表面伪峰、MC 网格伪尖峰）→ NO_HOTSPOT（12.txt §8/§23：
    // 真热结必须跨尺度稳定 + region 有体积；均匀件无真热结）
    status = HS_STATUS.NO_HOTSPOT;
    reason = audit.length ? 'multiscale_rejected' : HS_REASON.NO_CANDIDATE;
  }

  return { status, reason, hotspots: out, metrics, audit, debug: withElapsed(debug, t0) };
}

/**
 * 候选区域合并：M 降序，间距 < mergeRatio × max(r) → 合并（保留高 M 者为中心）
 * 注意：coarseCandidates 的半径字段名是 r（勿用 R——NaN 会令合并条件永假）
 * @returns {Array<{pt:number[], char:number, r:number, members:number}>}
 */
function mergeRegions(coarsePeaks, o) {
  const sorted = [...coarsePeaks].sort((a, b) => b.M - a.M);
  const kept = [];
  for (const cp of sorted) {
    let merged = false;
    for (const k of kept) {
      const r = Math.max(k.r, cp.r);
      const d = Math.hypot(k.pt[0] - cp.pt[0], k.pt[1] - cp.pt[1], k.pt[2] - cp.pt[2]);
      if (d < o.refineRegionMergeRatio * r) {
        k.members++;
        merged = true;
        break;
      }
    }
    if (!merged) kept.push({ pt: cp.pt, char: cp.char, r: cp.r, members: 1 });
  }
  return kept;
}

/** 粗候选：粗场 6 邻域局部极大 + 全局背景显著性 + NMS（最多 maxHotspots×3 个）
 *  局部极大（非值 top-K）：均匀件（锥形/高原）只有 1 个真极大 + 数值噪声，
 *    top2/top1 ≈ 1.0 → uniform 判据（快路径 NO_HOTSPOT）；
 *   多结构（boss 凸台/板过渡带、flange 盘/环）→ 次级极大显著低于主峰 → 非均匀。
 *  显著性 vs 全局背景 p50：均匀件表面层（M < p50）→ prom ≤ 0 拒。 */
function coarseCandidates(sample, field, o, bgM) {
  const { gridToPt, gs, insideIdx, stride } = sample;
  const n = insideIdx.length;
  const peaks = [];
  for (let t = 0; t < n; t++) {
    const m = field.M[t];
    if (m <= 0) continue;
    const gi = insideIdx[t];
    const nbrs = gridNeighbors6(gridToPt, gs, gi, stride ?? 1);
    if (!nbrs.length) continue;
    let isMax = true;
    for (const nb of nbrs) {
      if (field.M[nb] > m) { isMax = false; break; }
    }
    if (!isMax) continue;
    const prom = bgM > 0 ? (m - bgM) / m : 1;
    if (prom < o.peakProminenceMin) continue;
    const char = sample.char[t] !== null ? sample.char[t] : o.charFloor;
    peaks.push({ pt: sample.pts[t], char, M: m, prominence: prom, r: Math.max(o.charFloor, 1.0 * char) });
  }
  peaks.sort((a, b) => b.M - a.M);

  const kept = [];
  for (const p of peaks) {
    let tooClose = false;
    for (const q of kept) {
      const r = Math.max(q.r, p.r);
      if (Math.hypot(q.pt[0] - p.pt[0], q.pt[1] - p.pt[1], q.pt[2] - p.pt[2]) < o.peakSeparationRatio * r
          && Math.abs(p.M - q.M) / Math.max(p.M, q.M) < o.peakMergeRatio) { tooClose = true; break; }
    }
    if (!tooClose) {
      kept.push(p);
      if (kept.length >= o.maxHotspots * 3) break;
    }
  }
  return kept;
}

/** 跨细化区域全局 NMS：M 降序，间距 < ratio×R_medium(较大) → 丢弃低者 */
function globalNMS(peaks, o) {
  const sorted = [...peaks].sort((a, b) => b.M - a.M);
  const kept = [];
  for (const p of sorted) {
    let tooClose = false;
    for (const q of kept) {
      const r = Math.max(p.refField.R[p.pt], q.refField.R[q.pt]);
      const d = Math.hypot(
        p.ref.pts[p.pt][0] - q.ref.pts[q.pt][0],
        p.ref.pts[p.pt][1] - q.ref.pts[q.pt][1],
        p.ref.pts[p.pt][2] - q.ref.pts[q.pt][2],
      );
      if (d < o.peakSeparationRatio * r) { tooClose = true; break; }
    }
    if (!tooClose) kept.push(p);
  }
  return kept;
}

function metricsOf(mesh) {
  const bounds = computeBounds(mesh.vertices, mesh.triCount);
  return { volume: computeVolume(mesh.vertices, mesh.triCount), area: computeArea(mesh.vertices, mesh.triCount), bounds, triCount: mesh.triCount, size: bounds.size, center: bounds.center };
}

/** 分位数（q∈[0,1]） */
function percentile(arr, q) {
  if (!arr.length) return 0;
  const s = [...arr].sort((a, b) => a - b);
  return s[Math.min(s.length - 1, Math.floor(s.length * q))];
}

function withElapsed(debug, t0) {
  return { ...debug, elapsedMs: Date.now() - t0 };
}
