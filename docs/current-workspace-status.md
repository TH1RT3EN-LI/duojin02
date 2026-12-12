# CUDA v3：运行路径与验收边界

本文件描述当前源码的入口和默认配置。安装是否匹配源码由加载入口检查，不靠版本号判断。

## 运行入口

| 任务 | 入口 | 定位与控制 |
| --- | --- | --- |
| 固定地图导航 | `navigation.launch.py map:=地图.yaml` | map_server + AMCL，等待扫描、TF 和定位就绪，再启动导航 |
| 在线建图与导航 | `online_navigation.launch.py` | 补丁版 SLAM Toolbox 提供地图和 map→odom，不启动 AMCL |
| 只建图 | `mapping.launch.py` | 补丁版 SLAM Toolbox，不启动导航 |
| 录包回放 | `offline_mapping.launch.py` | 独立离线环境；不启动底盘和雷达节点 |

四个入口均在 `src/bringup/launch/`。固定图和在线导航共用 PreciseLattice、PreciseMPPI、速度平滑、速度保护和速度仲裁。操作步骤见 [项目 README](../README.MD)。

## 默认配置

- `nav2.yaml` 默认启用 GPU 选择，AMCL 和 MPPI 后端为 `auto`。`use_gpu:=false` 切到同分支 CPU 路径；开启并不保证每个批次都跑 GPU。[CUDA 实现与验证](cuda-local-v3.md)说明实际计算边界。
- 固定图导航默认对人工粗略起点做[局部初始化](local-initialization.md)。全图重定位和扫描运动补偿默认关闭。连续几何、子地图及共享证据模型是实验路径。
- 有扫描几何元数据的地图必须与当前完整合同一致；旧版本元数据不隐式迁移。普通 YAML/PGM 占用图在默认刚体几何下仍可用。

## 构建与核对

先准备匹配的补丁版 SLAM 后端，再执行 `scripts/build/build_cuda_local.sh`。本地 CUDA 包修改后必须重新构建覆盖层；如果 SLAM 后端的版本、补丁和扫描几何未变且来源校验仍通过，可以复用。`source scripts/setup/source_cuda_local.sh` 检查源码清单、架构与后端来源；常规 `source.sh` 不会选中 CUDA 覆盖层。

`tests/README.md` 列出当前验证入口。`docs/evidence/cuda-local-v3/` 保留 CUDA v3 的历史验证数据，`output/` 保留不进 Git 的本机实验产物。组件测试和合成回放只证明对应版本及输入范围，不能代替 Jetson 或实车闭环验收。

## 仍未验证的边界

- 几何的性能随场景和批量大小变化，历史组件对照存在回退。先按场景测量实际设备、同步和 CPU 复验，再调整调度；不要一律强制 CUDA。
- MPPI 单次命令的差异不能判断闭环优劣；全图重定位也未证明能在重复结构稳定工作。常规 PF 跟踪仍不能保证按扫描来源去重。
- 扫描首束时间是假设，不是已校准事实。尚缺当前版用真实雷达原始节奏录包或实车验证建图→定位→导航。厘米级到点目标需要独立真值，不能用估计位姿或控制器容差代替。
