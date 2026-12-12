# GPU 漂移修正实现

以下配置适用于 CUDA 工作区的定位和建图链路。

| 阶段 | 已落实的生产路径 |
|---|---|
| P0 | 固定版本 `nav2_map_server` 源码补丁进入 SLAM overlay，分别按 float32/double 保存数字精度；图像像素保持相同。 |
| P1 | 保留原始扫描戳、束索引及时间映射来源；运动更新、观测、位姿和 map→odom 使用同一物理参考时刻及 SE(2) 插值。缺失未来 TF 按序等待，超时、内部缺口和不合法输入明确拒绝。 |
| P2 | 建图和 AMCL 共用逐束几何；完整外参和杆臂仅应用一次。AMCL 使用任意 base 端点；Karto 保留逐束端点、移动射线原点、原始量程和时间，支持 dirty 更新、图保存与加载。 |
| P3 | Ceres loss scale 可配置并校验；记录真实接边来源、链成员、测量/协方差、白化残差、核影响及每次优化前后节点状态。默认核和接边门限保持原配置。 |
| P4 | 概率似然场加入 β 接口，默认 1；按源戳记录实际使用束、距离分位数、随机地板比例与 log 因子。未使用 GT 调参。 |
| P5 | log 先验与观测联合归一化、log recovery 平均、显式异常拒绝；ESS/KLD/谱系日志、可选 ESS 门控；主簇均值配同簇完整 3×3 协方差，非重采样帧也重建统计并发布。 |

生产启动仍默认 `scan_motion_compensation: false`、offset 0、首束参考、β 1、ESS 门控关闭，KLD 单 bin 上限、严格 `N > limit` 停止规则和 `pf_z` 的旧分位数数值语义保持。历史实验中的 −110 ms 偏移未经过硬件标定。

## 构建和使用

在已有 Humble/CUDA 依赖的环境中执行：

```bash
BUILD_JOBS=2 BUILD_WORKERS=1 ./scripts/build/build_slam_backend.sh
BUILD_JOBS=2 BUILD_WORKERS=1 CUDA_ARCHITECTURES=120 ./scripts/build/build_cuda_local.sh
source ./scripts/setup/source_cuda_local.sh
```

新建依赖镜像的 Dockerfile 同样构建带补丁的 SLAM 和 map server。
开发构建和运行优先加载本工作区的 `install/slam_backend`，GPU 安装仍为 `install/cuda-local-v3`。
源归档、顺序补丁和完整准备树均有哈希验证。测试文件及原始实验结果保留在各自证据目录。

开启补偿前，在建图和定位参数中设置完全一致的时间/几何合同，并从原始扫描重新建图。
新地图随 `<prefix>.scan_geometry.json` 保存合同，快照提交将其一并校验、哈希和发布；定位入口要求完整合同相同，不改写旧版元数据。无元数据的普通占用图只允许默认刚体几何。
非零 offset 必须同时提供独立命名的 `capture_time_mapping_id` 和非空 `capture_time_mapping_source`。
这些字段记录来源，不能自动认证真实硬件已完成校时。

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `scan_motion_compensation` | false | 两端一致开启逐束几何 |
| `capture_time_offset_sec` | 0 | 原始 header 到首束物理时刻的映射偏移 |
| `scan_reference_fraction` | 0 | 参考在首束到末束跨度中的位置，范围 [0,1] |
| `scan_max_tf_gap_sec` | 0.1 | 每条动态 TF 边允许的最大插值间隔；禁止外推 |
| `likelihood_temperature_beta` | 1 | 概率似然场 log 似然倍率，范围 (0,1] |
| `resample_ess_ratio` | 0 | 0 保留旧门控，非零时按观测后 ESS/N 决定是否重采样 |
| `kld_confidence_probability` | -1 | -1 保留旧合同；(0,1) 显式转正态分位数，与显式 `pf_z` 互斥 |
| `filter_diagnostics_log_every` | 0 | 源戳对应的 PF/观测摘要日志间隔，0 关闭 |
| `ceres_loss_scale` | 0.7 | 白化残差中的无量纲鲁棒核尺度，必须正且有限 |
| `ceres_diagnostics_path` | 空 | Ceres/接边事件 JSONL 路径，空关闭 |

## 验证入口与边界

- [AMCL 数值、CUDA 与观测接口](drift-remediation-amcl.md)
- [地图精度与图事件](drift-remediation-map-graph.md)
- [扫描时间、逐束几何与保存合同](drift-remediation-timing.md)
- `tests/integration/amcl_drift_remediation_probe.py`：实际 GPU AMCL，ESS、β/置信参数、延迟 TF 和参考位姿合同。
- `tests/integration/slam_deskew_probe.py`：实际 SLAM、逐束 TF 等待、物理戳及保存/加载。
- `tests/integration/map_graph/`：实际 native saver/loader、Ceres 与日志独立重算。
- `dj_scan_geometry` 的 CTest：解析 SE(2)、杆臂、原点、倒装、时间和 TF 边界性质。

这些改动落实了输入、坐标、持久化和数值合同。真实采集时间的独立标定、运动 α/观测噪声校准、束/地图相关概率模型，以及未参与选参序列上的新地图精度仍需相应数据实验。
图日志中的搜索边界/备用峰尚未仪表化，字段明确为空。平面几何不支持倾斜的激光平面，deskew 假设场景点静止。
验证补偿效果时应从原始扫描分别重建刚体地图和补偿地图，用匹配的几何配置在独立序列上查询。
历史 LILocBench 实验中，补偿在部分序列上反而增大了误差，不能据此默认开启。

地图匹配的测量身份、候选关联和数值拒绝处理见[测量与共享证据模型](measurement-evidence-model.md)。
图优化的提交条件、失败处理和恢复步骤见[图更新与快照](graph-update-contract.md)。
