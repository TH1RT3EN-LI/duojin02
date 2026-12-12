# 文档索引

先读 [当前运行路径、配置与验收边界](current-workspace-status.md)，再按任务查阅以下文档。
本机实验结果保存在 `output/`，Git 同步不会备份它们。

## 操作与维护

- [项目操作入口](../README.MD)：安装、构建、建图、定位、导航与遥控。
- [目录与 Git 协作](../CONTRIBUTING.md)：源码职责、产物边界和同步约定。
- [项目署名](../AUTHORS.md)：维护者身份、本地新增代码署名与上游来源。
- [测试说明](../tests/README.md)：常规检查、原生组件与实验探针。
- [底盘反馈与 IMU 发布加固](base-driver-hardening-20261108.md)：队列参数、诊断与串口回归。
- [人工粗略起点与自动定位修正](local-initialization.md)：固定地图初始化。
- [雷达水平角记录](lidar-yaw-calibration-20261107.md)：暂定标定值及适用范围。
- [Foxglove 配置](../src/duojin02_bringup/config/foxglove/README.md)：建图和导航布局。

## CUDA 实现与漂移修正

- [CUDA v3](cuda-local-v3.md)：MPPI / AMCL 后端、参数与历史验证。
- [漂移修正总览](drift-remediation-gpu.md)。
- [扫描时间与逐束几何](drift-remediation-timing.md)。
- [AMCL 实现合同](drift-remediation-amcl.md)。
- [地图导出与图诊断](drift-remediation-map-graph.md)。

## 建图与测量合同

- [测量与共享证据模型](measurement-evidence-model.md)。
- [图更新、联合提交与快照](graph-update-contract.md)。
- [SLAM 补丁清单](../patches/slam_toolbox/source.json)。
- [地图服务补丁清单](../patches/nav2_map_server/source.json)。

## 任意地图目标与实验路径

- [实施与运行合同](realtime-goal-implementation.md)。
- [AMCL 分阶段状态与证据](realtime-goal-amcl.md)。
- [建图实现范围](realtime-goal-mapping.md)。
- [目标、控制消费与任务评价](realtime-goal-navigation.md)。
- [共享误差与证据采集](realtime-goal-statistics.md)。

影子模型和实验获取路径的存在不代表已改善生产定位或完成厘米级到点验收。

## 证据与来源

- [CUDA v3 验证摘要](evidence/cuda-local-v3/summary.json)及[测试范围](cuda-local-v3.md)。历史导航试验包、CUDA v2 结果和旧维护记录可在 `git ls-tree -r --name-only 7ee907e3 docs/evidence/` 中查找。
- 底盘[测量数据](chassis/measurements.json)、[模型](chassis/model.png)和[投影](chassis/projection.png)。
- [AMCL 许可证](licenses/AMCL-LGPL-2.1.txt)。
