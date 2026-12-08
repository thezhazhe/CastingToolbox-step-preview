// ============================================================
// Hotspot Engine V3 参数配置（单文件集中）
// 所有阈值/工程参数只允许在这里修改——算法代码不写死任何数值。
// 依据：docs/V3_ARCHITECTURE.md + 命令 12.txt
// ============================================================

export const V3_DEFAULTS = {
  /* ---- ① 粗网格采样（Stage A，候选区发现） ---- */
  coarseResolution: 40,          // 粗网格目标分辨率（主维体素数，32~48 区间）
  coarseMinRes: 24,              // 下限
  coarseMaxRes: 96,              // 上限（最小采样密度保护升分辨率时用）
  coarseMinInsidePoints: 200,    // 粗网格内部点下限：低于此 → gs 翻倍重扫（薄壁大件保护，
                                 //   壁厚 1 voxel 时扫描线采不到内部点 → 壁厚"消失"）
  coarseFieldStride: 2,          // 粗 M 场采样步长上限（3D 网格坐标隔点，密度降 8 倍）。
                                 //   stride=3（采样间距 30mm）会让厚结构丢失：
                                 //   flange hub 40mm / rim 25mm 在 30mm 采样下无 inside 点
                                 //   （实测粗场仅 12 点 → bgM 错 → 误判 uniform）。stride=2
                                 //   → 采样 20mm → hub 2 层 ✓ rim 1.25 层 ✓

  /* ---- ② 窗口（Local V / Local A） ---- */
  windowType: 'cube',            // 'cube' | 'sphere'（PHASE 3 benchmark 决定，见 docs）
  windowK: [0.5, 1.0, 2.0],      // 多尺度窗口系数：R = k × char(p)（12.txt §8）
  windowMicroGridCoarse: 5,      // 粗 M 场窗口内微网格（每轴点数；5³=125 点/窗口，快）
  windowMicroGridRefine: 9,      // 细化 M 场窗口内微网格（9³=729 点/窗口，精）
  charFloor: 1.0,                // char(p) 下限（mm，防退化：网格化薄壳角部距离→0）
  windowFillMax: 0.5,            // 窗口外扩判据：窗口内金属占比 > 此值 → 窗口未覆盖该点
                                 //   主要散热面（模型外侧未包入）→ 继续外扩 ×2。
                                 //   cube 过渡层 R=32.5 占比 0.8（虚高 M=52）→ 外扩到 0.45
                                 //   → M=16.7 均匀场；凸台中心占比 0.8→0.41 → M≈19 峰保持。
                                 //   tube 壁 R=10 占比 0.5 → 停（无过冲）。
  windowSizeCapRatio: 1.0,       // 窗口上限：R ≤ capRatio × 模型主维 mdim
                                 //   物理约束：R=k×char 在均匀件上自然 = 全模型（M=全模型 V/A ✓）。
                                 //   距离场法 A 成本 O(窗口微网格点) 与模型规模无关，
                                 //   无 shapecast 的 O(N×M) 问题 → capR 只防窗口超模型。
                                 //   均匀件（cube）M 场 = 中心高原（V/A 全模型），表面层低
                                 //   → 无显著峰 → NO_HOTSPOT 自然成立（12.txt §23）

  /* ---- ③ 局部细化（Stage B） ---- */
  coarseWindowK: 1.0,            // 粗 M 场窗口系数：k=1.0 保留局部结构（boss 凸台 vs 板）
                                 //   均匀件表面层伪峰（窗口切表面 M 虚高）由
                                 //   "候选合并 + 细化 + 多尺度拒绝" 处理 → NO_HOTSPOT。
                                 //   实测 k=2.0 会把多结构也平均掉（漏检）→ 不可用。
  refineMargin: 1.0,             // 细化区域外扩系数：区域 = 候选峰 ± refineMargin × R_medium
  refineMinRes: 16,              // 细化网格分辨率下限（区域 mdim / gs 的 gs 下限）
  refineFieldStride: 2,          // 细化 M 场采样步长（3D 网格坐标隔点，密度降 8 倍）
  refineRegionMergeRatio: 2.0,   // 候选区域合并：间距 < 此值 × max(R_a, R_b) → 合并为一个细化区域

  /* ---- ④ 峰检测 / Region ---- */
  peakProminenceMin: 0.4,        // 最小相对显著性（vs 全局背景 = 模型 V/A）：(M_peak − bgM)/M_peak ≥ 此值
                                 //   实测校准（多轮）：均匀件表面层切表面虚高 ≈0.35（cube/cylinder）
                                 //   → 拒；真厚区：boss 凸台 0.76、flange hub 0.66、rim 0.45 → 报。
                                 //   0.4 卡在 0.35（伪）与 0.45（真）之间——余量小，已知待校准
  uniformTop2Ratio: 0.95,        // 均匀件判据（粗场快路径）：top2 M / top1 M ≥ 此值 → 全场同水平
                                 //   （均匀件对称点/高原）→ NO_HOTSPOT 直接返回。
                                 //   cube/plate/cylinder/tube/hollowRing top2≈1.0 ✓；
                                 //   boss 凸台 vs 板 0.25、flange 盘 vs 环 0.63、mild 0.75 → 非均匀
  peakSeparationRatio: 0.6,      // NMS 间距：两峰距离 < 此值 × R_medium(较大者) **且 M 差 <
                                 //   peakMergeRatio** 才合并（同高原合并、台阶保留）
                                 //   实测校准：凸台高原内部点（M 差 <1%）合并为 1 个候选；
                                 //   凸台/板过渡带（M 差 13%）不合并 → 候选 2 个 → 非均匀 ✓
  peakMergeRatio: 0.1,           // NMS 合并的 M 差阈值：|M_a−M_b|/max(M) < 此值 → 同高原合并
  regionGrowRatio: 0.8,          // Region BFS 生长阈值：≥ region 峰 M × 此值
  regionMinVolumeMm3: 500,       // region 最小体积（mm³），小于 → 视为网格噪声
  maxHotspots: 5,

  /* ---- ⑤ 多尺度验证（12.txt §8） ---- */
  multiscaleStableDrift: 0.5,    // 峰位置跨尺度漂移 ≤ 此值 × R_medium → 稳定（真热结）
  multiscaleMinScales: 2,        // 至少 N 个尺度出现峰（0.5×/1.0×/2.0×）
  multiscaleModulusSpread: 0.6,  // 三尺度 M 的变异系数（std/mean）上限——过大 → 尺度依赖强 → 弱信号

  /* ---- ⑥ 置信度 ---- */
  confWeights: { modulus: 0.4, prominence: 0.25, volume: 0.15, stability: 0.2 },
  CONFIDENCE_THRESHOLD: 0.5,
};
