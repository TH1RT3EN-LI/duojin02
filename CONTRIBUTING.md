# 目录与 Git 协作

日常构建、启动和硬件配置见 [项目 README](README.MD)，实现合同和实验边界见
[文档索引](docs/README.md)。默认开发分支是 `main`。

## 目录约定

| 目录 | 内容 | 版本管理 |
| --- | --- | --- |
| `src/` | 10 个 ROS 包的源码、配置、模型和包内测试 | 提交 |
| `patches/` | 固定版本的上游来源、校验值和有序补丁 | 提交 |
| `scripts/` | `setup/` 环境、`build/` 构建、`docker/` 容器、`tools/` 工具和统一测试入口 `test.sh` | 提交 |
| `tests/` | `unit/` 单元测试、`integration/` 集成探针和固定输入、`performance/` 性能测试 | 提交 |
| `docs/` | 当前操作说明、算法合同与选定证据 | 提交 |
| `docker/` | 容器入口与 CUDA 工具链声明 | 提交 |
| `build/`、`install/`、`log/`、`.cache/` | 可重新生成的构建、安装和缓存 | 忽略 |
| `output/` | 本机实验结果、日志、候选构建和大型证据 | 忽略 |
| `maps/`、`bags/`、`tmp/` | 本机地图、原始录包和临时文件 | 忽略；保留 `maps/.keep` |

`output/`、`bags/`、`tmp/` 同时排除于 Docker 构建上下文。忽略规则不会删除或备份这些文件；
需要复现实验时，另行保留数据、来源清单和校验值。新的小型回归输入放入
`tests/integration/fixtures/`，说明来源、用途和校验值。文档只收录可复核的关键结果。原始日志、构建包和试验压缩包放在 `output/`，需要长期保留的另行备份。

## 源码入口

源码目录按功能命名。ROS 包、Python 包和共享库加 `dj_` 前缀，避免与系统 Nav2 和上游驱动重名。
C++ 用 `dj::` 命名空间，头文件路径与模块对应，例如 `dj::mppi` 和 `dj/mppi/optimizer.hpp`。
AMCL 导出的 C 函数使用 `dj_` 前缀，例如 `dj_pf_alloc`。
使用 `colcon --base-paths` 时传源码目录，使用 `--packages-select`、`ros2 launch` 或 `ros2 run` 时传 ROS 包名。

| 源码目录 | ROS 包 | 职责 |
| --- | --- | --- |
| [amcl](src/amcl/) | `dj_amcl` | AMCL 定位、观测后端和初始化 |
| [base_driver](src/base_driver/) | `dj_base_driver` | 底盘串口通信和反馈 |
| [bringup](src/bringup/) | `dj_bringup` | 启动文件、配置、定位就绪和目标采集 |
| [description](src/description/) | `dj_description` | 底盘模型、尺寸和传感器安装变换 |
| [lidar_driver](src/lidar_driver/) | `dj_lidar_driver` | N10Plus 激光雷达驱动 |
| [mppi_controller](src/mppi_controller/) | `dj_mppi_controller` | MPPI 控制器及 CPU/CUDA 后端 |
| [navigation](src/navigation/) | `dj_navigation` | 导航插件、几何验证和速度保护 |
| [scan_geometry](src/scan_geometry/) | `dj_scan_geometry` | 扫描时间、逐束几何和共享接口 |
| [slam_tools](src/slam_tools/) | `dj_slam_tools` | 地图快照、离线回放和实验模型 |
| [teleop](src/teleop/) | `dj_teleop` | 键盘、手柄和人工接管 |

补丁应用顺序以各依赖的 `patches/*/source.json` 为准。修改构建输入后，先重建 SLAM 后端，
再重建 CUDA 组件；不要手工改写来源校验记录。具体命令见 README。

## 验证与提交

项目维护者及本地新增代码署名统一为 `litianshun <litianshun.cn@gmail.com>`；
使用该身份创建 Git 提交，保留上游原始版权与许可证。署名范围和历史别名见
[AUTHORS.md](AUTHORS.md)。新克隆可在仓库内执行：

```bash
git config --local user.name litianshun
git config --local user.email litianshun.cn@gmail.com
```

```bash
git status --short --branch
git diff --check
./scripts/test.sh quick
```

根据改动运行 `navigation`、`slam`、`lidar` 或全部测试；CUDA 算法验证入口和范围见
[测试说明](tests/README.md)。按功能提交源码、对应配置和测试，文档应说明默认行为、实验开关与
实际验证范围。格式遵循 `.editorconfig`、`.clang-format`、`.cmake-format.json` 和
`pyproject.toml`；避免把整库格式化混入功能提交。

## 本机 Git 同步

本机保留两个远端：`origin` 指向原本地仓库，`github` 指向
[TH1RT3EN-LI/duojin02](https://github.com/TH1RT3EN-LI/duojin02)。
在这个工作区，本地 `main` 跟踪 `github/main`。同步前请核对两个分支的提交差异。

```bash
git remote -v
git fetch github --prune
git status --short --branch
git log --oneline HEAD..github/main
git log --oneline github/main..HEAD
git push
```

在工作树干净且确认远端只有可快进更新后，可用 `git pull --ff-only` 更新当前分支。
若本地与远端都有新提交，先检查差异再处理分叉。硬件和完整闭环的验收结果以对应版本的验证记录为准。

从 GitHub 新克隆时，`origin` 会直接指向 GitHub；以 `git remote -v` 和当前分支的实际跟踪配置为准。
