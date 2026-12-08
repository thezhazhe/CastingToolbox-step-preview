// ============================================================
// V3 Adaptive Spatial Sampling
// 粗网格（候选区发现）+ 最小采样密度保护（薄壁大件）+ 局部细化（Stage B）
// 判内外复用 distanceField.scanInside（三方向扫描线投票，ray origin 已在
// 全局模型 bbox 外——V2.2 修复的历史 bug，V3 天然继承 + regression）。
// 禁用 bbox/48 作为唯一分辨率（命令 12.txt §5/§6）。
// 纯引擎模块，Node 可测。
// ============================================================
import { computeBounds } from '../stl.js';
import { scanInside } from '../distanceField.js';
import { distanceToSurface } from '../mesh3d.js';
import { V3_DEFAULTS } from './configV3.js';

/**
 * 粗网格采样：三方向扫描线判内外 + BVH 最近点距离（半壁厚语义 char = 2d）
 * 最小采样密度保护：内部点不足 → gs 翻倍重扫（最多到 coarseMaxRes）。
 * 目的：20mm 壁厚在 800mm 级模型上不"消失"（壁厚 1 voxel 时仍能采到中面层）。
 * 3D 降采样：stride 按网格坐标隔点（stride=2 → 每轴隔 2 → 点密度降 8 倍），
 *   在采样阶段完成——避免一维步长只降 2 倍的 O(N×M) 隐患。
 * @param {{vertices:Float32Array, triCount:number}} mesh
 * @param {THREE.BufferGeometry} geometry  buildMesh 结果（含 BVH）
 * @param {object} [opts]
 * @param {number} [stride]  采样步长（网格坐标，默认 1 = 全采样）
 * @returns {{
 *   gs, vs, bounds, globalMin,
 *   pts:number[][], insideIdx:number[], dists:(number|null)[],  // 对齐
 *   char:(number|null)[],  // 半壁厚×2 = 局部特征尺寸（采样点）
 *   scanMs:number
 * }}
 */
export function coarseSample(mesh, geometry, opts = {}, stride = 0) {
  const o = { ...V3_DEFAULTS, ...opts };
  const t0 = Date.now();
  const bounds = computeBounds(mesh.vertices, mesh.triCount);
  const mdim = Math.max(...bounds.size);
  const globalMin = bounds.min;

  let gs = clamp(Math.round(o.coarseResolution), o.coarseMinRes, o.coarseMaxRes);
  let vs = mdim / gs;

  // 最小采样密度保护：内部点不足 → 翻倍升分辨率（薄壁大箱体 20mm 壁在 vs=20 时无内部点）
  let inside = null, guard = 0;
  while (guard++ < 4) {
    inside = scanInside(geometry, bounds, gs, vs, globalMin);
    let n = 0;
    for (let i = 0; i < inside.length; i++) if (inside[i]) n++;
    if (n >= o.coarseMinInsidePoints || gs >= o.coarseMaxRes) break;
    gs = Math.min(gs * 2, o.coarseMaxRes);
    vs = mdim / gs;
  }

  // 自动采样步长：保证最小维 ≥ 2 层采样（薄板中心面不消失——12.txt §17）。
  //   plate 40mm 厚 + vs=7.5 → stride=floor(40/15)=2 → z 向 2.7 层 ✓
  //   cube 100³ + vs=2.5 → floor(100/5)=20 → clamp 3 ✓
  //   boss 板 8mm + vs=10 → floor(8/20)=0 → max(1)=1（板区全采样）✓
  if (!stride) {
    const minDim = Math.min(...bounds.size);
    stride = clamp(Math.floor(minDim / (2 * vs)), 1, o.coarseFieldStride);
  }

  // 采样点布置（仅内部点，按 3D stride 隔点降密度）
  const pts = [];
  const insideIdx = [];
  for (let i = 0; i < gs; i += stride) for (let j = 0; j < gs; j += stride) for (let k = 0; k < gs; k += stride) {
    const gi = i * gs * gs + j * gs + k;
    if (!inside[gi]) continue;
    pts.push([bounds.min[0] + (i + 0.5) * vs, bounds.min[1] + (j + 0.5) * vs, bounds.min[2] + (k + 0.5) * vs]);
    insideIdx.push(gi);
  }

  // BVH 最近点距离（半壁厚 → char = 2d）
  const dists = distanceToSurface(geometry, pts);
  const char = dists.map(d => (d !== null && d > 0.001 ? d * 2 : null));

  return { gs, vs, bounds, globalMin, pts, insideIdx, dists, char, gridToPt: buildGridToPt(gs, inside, insideIdx), stride, scanMs: Date.now() - t0 };
}

/** 采样点 → 网格索引映射（6 邻域连通/峰邻域搜索用）：gridIndex → pt 索引（-1 = 非内部点） */
export function buildGridToPt(gs, insideGrid, insideIdx) {
  const gridToPt = new Int32Array(gs * gs * gs).fill(-1);
  for (let t = 0; t < insideIdx.length; t++) gridToPt[insideIdx[t]] = t;
  return gridToPt;
}

/**
 * 网格 6 邻域索引（坐标在网格内且为内部点）
 * @param {Int32Array} gridToPt
 * @param {number} gs
 * @param {number} gi 网格索引
 * @param {number} [stride] 采样步长——采样点按 stride 隔点，邻居必须 ±stride
 *                          （±1 会找不到采样点 → 峰无邻居 → prominence=1 伪峰）
 * @returns {number[]} pt 索引列表
 */
export function gridNeighbors6(gridToPt, gs, gi, stride = 1) {
  const i = Math.floor(gi / (gs * gs)), rest = gi % (gs * gs);
  const j = Math.floor(rest / gs), k = rest % gs;
  const out = [];
  const tryAdd = (ii, jj, kk) => {
    if (ii < 0 || jj < 0 || kk < 0 || ii >= gs || jj >= gs || kk >= gs) return;
    const n = gridToPt[ii * gs * gs + jj * gs + kk];
    if (n >= 0) out.push(n);
  };
  tryAdd(i + stride, j, k); tryAdd(i - stride, j, k);
  tryAdd(i, j + stride, k); tryAdd(i, j - stride, k);
  tryAdd(i, j, k + stride); tryAdd(i, j, k - stride);
  return out;
}

/**
 * 局部细化采样：候选区域局部 bbox + 网格分辨率系数（区域 mdim / gs）
 * 复用 scanInside 的 boundsOverride 能力（V2 已验证：射线起点外推到全局 bbox 外）。
 * @param {THREE.BufferGeometry} geometry
 * @param {number[][]} region  [[minX,minY,minZ],[maxX,maxY,maxZ]]
 * @param {{min:number[]}} globalMin  全局模型 bbox min（射线起点外推基准）
 * @param {object} [opts]
 * @param {number} [stride]   采样步长（网格坐标，默认 1）
 * @param {number} [refVs]    粗场 vs——细化网格 vs 与粗场一致（空间分辨率守恒；
 *                            区域小时避免 40³ 细采导致的点数爆炸）
 * @returns {同 coarseSample，加 regionBounds}
 */
export function refineSample(geometry, region, globalMin, opts = {}, stride = 1, refVs = 0) {
  const o = { ...V3_DEFAULTS, ...opts };
  const t0 = Date.now();
  const min = region[0], max = region[1];
  const size = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
  const mdim = Math.max(...size);
  let gs = refVs > 0
    ? Math.max(Math.round(mdim / refVs), o.refineMinRes)
    : Math.max(Math.round(o.coarseResolution), o.refineMinRes);
  let vs = mdim / gs;

  // 同样保护：细化区域内部点不足 → 升分辨率
  let inside = null, guard = 0;
  while (guard++ < 4) {
    inside = scanInside(geometry, { min, max }, gs, vs, globalMin);
    let n = 0;
    for (let i = 0; i < inside.length; i++) if (inside[i]) n++;
    if (n >= o.coarseMinInsidePoints || gs >= o.coarseMaxRes * 2) break;
    gs = Math.min(gs * 2, o.coarseMaxRes * 2);
    vs = mdim / gs;
  }

  const pts = [];
  const insideIdx = [];
  for (let i = 0; i < gs; i += stride) for (let j = 0; j < gs; j += stride) for (let k = 0; k < gs; k += stride) {
    const gi = i * gs * gs + j * gs + k;
    if (!inside[gi]) continue;
    pts.push([min[0] + (i + 0.5) * vs, min[1] + (j + 0.5) * vs, min[2] + (k + 0.5) * vs]);
    insideIdx.push(gi);
  }

  const dists = distanceToSurface(geometry, pts);
  const char = dists.map(d => (d !== null && d > 0.001 ? d * 2 : null));

  return { gs, vs, bounds: { min, max }, globalMin, pts, insideIdx, dists, char, gridToPt: buildGridToPt(gs, inside, insideIdx), stride, scanMs: Date.now() - t0 };
}

/** 细化区域计算：候选峰 ± margin × R_medium（夹在全局 bbox 内） */
export function refineRegion(bounds, p, rMedium, margin) {
  const min = [0, 1, 2].map(a => Math.max(bounds.min[a], p[a] - margin * rMedium));
  const max = [0, 1, 2].map(a => Math.min(bounds.max[a], p[a] + margin * rMedium));
  return [min, max];
}

function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
