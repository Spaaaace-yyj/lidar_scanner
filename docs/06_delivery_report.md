# 交付记录

## 长时间扫描预览延迟修复 · 2026-12-11

现场约7分钟大范围扫描后手机点云/路径滞后，但MCAP及Point-LIO结果正常。修复将预览计算移出ROS回调，使用连续点槽快照，并让USB和Android渲染只消费最新位姿/状态。归档仍接收完整数据。详细设计、微基准、回归和两端通过的CI记录见 [预览性能说明](08_preview_performance.md)。电脑与手机均须更新；小米14同路线长时间复测仍待现场执行。

## 手机依赖检查与 ROS 退出修复 · 2026-12-11

现场问题：当前终端的 plugdev 权限已经生效，但系统 Python 缺少 PyUSB，手机服务只显示通用 udev/数据线错误；Ctrl+C 时 ROS 观察线程抛出 ExternalShutdownException。

代码基线：[c084f25](https://github.com/Spaaaace-yyj/lidar_scanner/commit/c084f25d90397fb717cf2d9f2dfab475aa0e11c0)。
[完整 CI](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48733633104) 已通过：

- 54 项后端测试、7 项构建环境回归。
- Ubuntu 22.04 / Humble 全部 5 个包构建，原有 Qt/VTK 操作流程。
- 实际外部 ROS 上下文关闭，观察线程正常退出。
- 实际后台 SIGINT：关闭项目前 ROS 保持可用，最终退出码 0，无观察线程堆栈。
- 实际 Point-LIO 程序合成输入、官方消息接口、MCAP、完整点云和原生 PCD 保存流程。

手机模式会在创建项目管理器和 ROS 线程之前检查系统 Python 的 PyUSB / libusb，失败时退出并显示 apt 安装命令。应用统一处理 SIGINT/SIGTERM，保存项目后再关闭 ROS；观察线程处理正常关闭异常，其他异常继续报告。手机 App 和通信协议保持本次 v0.2 基线。

更新方法：

```bash
sudo apt update
sudo apt install -y python3-usb libusb-1.0-0
git pull
./build.sh
./scripts/start_mobile_service.sh
```

这些依赖安装到 Ubuntu 系统 Python。详细检查命令与故障分阶段说明见 [USB 手机部署](07_mobile_aoa.md#缺少-usb-依赖时)。本次提交最后补充验证记录，运行时代码与已验证的代码基线相同。

## v0.2 USB 手机扩展 · 2026-12-11

增加独立 USB AOA 手机模式和配套 Flutter 横屏终端，Qt 与手机两个实时入口互斥。手机拔线、锁屏或退出界面后后台继续扫描；重连恢复当前项目及地图。雷达断联仍按既有规则终结项目并保存已有数据。

代码基线：[188b5d2](https://github.com/Spaaaace-yyj/lidar_scanner/commit/188b5d20b10456a8995b1749bdc67225814b4b33)。
[完整 CI](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48721828822) 已通过：

| 验证 | 结果 |
|---|---|
| 后端自动测试 | 48 项通过，无跳过 |
| 构建环境回归 | 7 项通过 |
| Ubuntu 22.04 / Humble 工作空间 | 全部 5 个包构建成功 |
| Qt / VTK | 原有建图演示、保存、回放、时间定位、PCD 和退出流程通过 |
| Point-LIO / MCAP | 实际程序的合成原始输入、地图/分片/里程计保存与录包生命周期通过 |
| AOA 软件链路 | 协议、会话隔离/去重、最新预览队列、模拟 USB 读写、断线继续采集、重连和模式限制测试通过 |

[手机 CI](https://github.com/Spaaaace-yyj/lidar_scanner_mobile/actions/runs/48721544734) 的 7 项 Flutter 测试、5 项 Kotlin 测试、模拟器原生三维操作及 ARM64 APK 构建通过。
[手机完整交付记录](https://github.com/Spaaaace-yyj/lidar_scanner_mobile/blob/main/docs/DELIVERY.md)。

两个启动入口：
- Qt：`./scripts/start_scanner.sh`
- 手机：`./scripts/start_mobile_service.sh`

首次手机部署运行 `./scripts/install_aoa_rules.sh`，首次加入 plugdev 后注销重新登录再接线。权限及传输错误同时输出到手机模式服务终端，便于未连接时排查。部署、协议与增量验收见 [手机控制扩展](07_mobile_aoa.md)。

最后的交付提交仅补充文档；运行时代码与已通过的代码基线一致。小米 14 / HyperOS 3.0.307.0 的实际 AOA 枚举、线材/电源角色、30 分钟扫描、帧率及真实雷达质量按手机仓库 H01–H14 现场验收。


## v0.1 历史记录

日期：2026-12-10。交付对象：Ubuntu 22.04 / ROS 2 Humble 手持 MID360-Agras 扫描仪。首次基线来自仓库提交 `03cbf0e`，本期保留原有三个传感器 / 算法包并新增应用层。

### 交付内容

- 中文 C++ Qt Widgets / VTK 前端与本机后台；驱动控制、扫描状态、项目管理、实时点云、相机跟随与交互。
- 原始录包、完整输出归档、map.pcd、Point-LIO 原生 PCD、位姿、配置和日志；正常 / 故障保存与新项目恢复规则。
- 项目输出回放和 PCD 读取、明确标记的合成数据演示与自动验收入口。
- 需求、设计、使用、部署、测试验收文档和第三方来源声明；构建与桌面安装脚本。

### 验证记录

| 项目 | 最终结果 |
| --- | --- |
| 本地 Qt / VTK C++ 编译 | 通过：GCC 14、Qt 5.15、VTK 9.3，独立构建，用于额外编译检查 |
| 本地后台自动测试 | 30 项中 29 通过，1 项因本地执行环境禁止 Unix socket 跳过；对应通信测试在 Ubuntu CI 实际通过 |
| Ubuntu 22.04 / Humble 完整构建 | 5 个包全部通过，包含官方 Livox 接口、Agras 驱动、Point-LIO、后台与 Qt 前端 |
| Ubuntu 后台测试 | 30 项全部通过，无跳过 |
| Qt / VTK 界面流程 | 通过：实时合成预览、保存、播放 / 暂停、时间定位、PCD 加载和正常退出；Qt 5.15、VTK 9.1，Xvfb + 软件 OpenGL |
| 真实 Point-LIO / MCAP 合成输入链路 | 通过：官方 CustomMsg / IMU、实际算法初始化、15 帧输出云、16,860 点、15 条位姿、完整地图、原生分片和 MCAP 元数据；项目 completed，无保存错误 |
| 原生 PCD 阅读验证 | 实际算法的 5,620 点尾片与 11,240 点分片均可预览；已有 322,705 点上游样例亦可读取 |
| 脚本与文档 | Shell 语法、桌面入口生成、XML 与本地文档链接检查通过 |
| MID360-Agras 实机扫描、性能、精度 | 待现场执行 H-01–H-12，未把合成输入结果计作硬件测试 |

代码验证基线：[`c0008d6`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/c0008d60929e9c96996a9d52d94a52c8c12244f4)。

[完整通过的 Actions 记录](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48558982156) 包含构建、30 项测试、GUI 流程及真实 Point-LIO / MCAP 合成输入检查。[原始验证产物](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48558982156/artifacts/16413121361) 包含截图、构建日志、合成 ROS 工程。产物由 GitHub 按保留期托管，关键截图已随源码保存到 [docs/images/ui-demo.png](images/ui-demo.png)。

v0.1 首次交付的最后一笔提交仅补充本文、README 截图及来源说明，其运行时代码与上述已验证基线一致。合成测试用于确认软件链路，不用于宣称速度、精度或实际雷达兼容性。

### 已知边界

预览有点数上限，地图全部点和重复观测保存在磁盘；长项目时间定位需重建此前预览，可能耗时。压缩 PCD 超过解压预览上限时需转换为 binary。最终地图导出需额外磁盘空间，低空间阈值不能代替任务容量规划。断电最后未落盘缓存不保证恢复，bag 损坏要在副本上处理。

官方消息类型一致不代表 Agras 的时间、IMU 单位和外参已经标定。当前沿用原有 mid360 配置，必须结合实际设备校核。项目不含回环优化、彩色重建或测绘精度认证。

可在本版本基础上继续现场修正驱动 / 标定参数，再按需求基线讨论下一阶段的离线优化和相机扩展。

### 小米14未进入AOA模式修复 · 2026-12-11

现场USB输出为 `18d1:4e11`，而早期后台仅探测小米 `2717`，因此手机未收到配件切换请求。修复增加该精确设备ID及udev规则，并以PyUSB支持的内核驱动查询/分离/恢复API替换不存在的自动分离方法，仅接管接口0。增加设备列表、协议查询、切换、接口打开、握手和超时日志，重复等待信息不刷屏。

代码基线：[`30e092f`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/30e092f10c9c484e61a3ed5f275a51c9ad27897e)。[完整CI通过记录](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48768660696)：61项后台测试、7项构建环境测试、完整Humble工作空间构建、ROS关闭、Qt/VTK操作及真实Point-LIO/MCAP合成输入流程均通过。新增回归覆盖用户实机ID、其他Google设备不被探测、显式厂商覆盖、严格USB API、接管失败恢复和等待日志。

这是电脑端修复，手机APK及LSAO/1协议不变。两端协议和部署文档已同步；更新电脑后需重新运行规则安装脚本并拔插手机。尚需用户小米14确认AOA重枚举、授权、App握手和实际扫描性能，自动测试不代替真机验收。更新步骤见 [手机AOA排查](07_mobile_aoa.md#手机停留在连接你的扫描仪)。

### Python ABI 不匹配修复 · 2026-12-10

现场问题：在 vision（Python 3.8.20）中构建后，系统后台 Python 3.10.12 加载到了 install 内的 python3.8 消息目录，无法导入 livox_ros_driver2 的原生类型支持。原构建脚本只调整 PATH，未显式约束 CMake Python，未覆盖此环境差异。

修复基线：[`b1dbee7`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/b1dbee7540f075102cca8abf886ae8fb5ecce64f)。构建和启动统一系统 Python，隔离旧环境路径；旧产物备份迁移，构建完成后实际检查官方类型支持；后台保留完整异常链。

[完整 CI 通过记录](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48565657897)：在模拟激活 Conda、配置 PYTHONHOME / PYTHONPATH 且已有 Python 3.8 安装目录的条件下，自动备份后构建全部 5 个包；实际导入路径位于 python3.10，类型支持加载通过。30 项后台测试、7 项构建环境回归、Qt 流程与真实 Point-LIO / MCAP 合成输入链路均通过。此修复未改变建图算法或项目数据格式。

现场更新方法见 [部署文档](05_deployment.md)：关闭扫描仪，更新源码后执行 ./build.sh --fresh，再通过启动脚本打开。vision 环境可保持激活，其父终端设置不受脚本影响。

### 录包启动兼容与诊断修复 · 2026-12-10

修复基线：[`3721ffa`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/3721ffa7e5692e704ec866fefbc888486878d55e)。录包命令移除早期 Humble 不支持的可选 --node-name 参数。子进程日志记录实际命令；录包或 Point-LIO 退出时，界面显示原始标准错误、退出码及完整日志路径，减少只凭退出码推测原因的情况。

[完整 CI 通过记录](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48569897009)：31 项后台测试、7 项构建环境回归、完整工作空间构建、Qt 操作流程、真实 Point-LIO / MCAP 合成输入链路均通过。新增测试实际启动一个返回码 2 的录包替身，确认原始错误显示到项目清单、当前项目结束保存、算法进程未启动，以及录包命令不包含 --node-name。

截图中的退出码 2 本身不能证明 MCAP 插件缺失；应以 recorder.log 中的参数或插件错误为依据，按部署文档补齐依赖并新建项目重试。


### 机器人导航地图导出 · 2026-12-13（早期 main 适配，已被 dev_new_urdf 修正取代）

**本节为历史验证，不能用于当前 dev_new_urdf 分支。** main 的加载外参补偿与单次定位描述已被修正；旧包需重新导出，当前方法见[导航导出说明](10_navigation_export.md)。

历史运行时代码验证基线：[`8532201`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/85322012e409f5a8990a152ea45bf59c6a7720db)。[完整 CI 通过记录](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49080815299)，[验证产物](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49080815299/artifacts/16662097710)。

新增 Qt 导航地图导出、Ctrl＋左键三维地面拾取、地面/净空/地图旋转设置、PGM 预览；输出兼容当前 LCRM 的 scan.pcd、最终 map_frame.pcd、PGM/YAML、变换和机器人 TF 快照、启动脚本。采用导航实际 lc2025_sentry_robot 的关节链，兼容 GICP 加载时再次应用安装外参的行为。只修改扫描仪仓库，导航基线仍为 cb60df3，手机 APK 无需更新。

| 验证 | 结果 |
| --- | --- |
| Ubuntu 22.04 / Humble 完整构建 | 通过 |
| 后台自动测试 | 87 项全部通过，含 16 项导航导出回归 |
| 构建环境回归 | 7 项通过；Conda 隔离及旧 Python ABI 检查保留 |
| Qt / VTK 实际流程 | 扫描、保存、回放、定位、PCD 加载、Ctrl＋左键地面拾取、导出窗口和 PGM 预览均通过 |
| 实际 Point-LIO / MCAP 与 DUFOMap 既有链路 | 通过 |
| 实际机器人 TF | Humble robot_state_publisher 按倾斜安装 URDF 与零位关节生成 TF，与导出矩阵一致 |
| 实际 PCL 加载与外参补偿 | 3,200 个合成点完整加载，应用实际 TF 后与 map_frame.pcd 最大坐标差 3.57628e-7 m；这是数值一致性检查，不是测量精度 |
| 实际 Nav2 map_server | PGM/YAML 原点、轴向、分辨率和全部 free/occupied/unknown 格数均与导出一致 |
| MID360 实际地图与机器人导航 | 待使用用户地图现场验证地面基准、关节位置、三维/二维叠加、合理初值下的定位和可通行性 |

相较自动高度分布，新增近水平面/面积检查，避免大面积天花板压过小面积地面；无法确认低处地面时要求手动选择。PGM 未知值 205 配套 free_thresh=0.196，真实 map_server 已验证不会被误读为自由格。CLI 与 Qt 共用完整 PCD 分块读取核心，预览预算不影响三维导出点数，输入和已有结果目录不覆盖。

本次未增加回环、点云密度/表面优化或导航全局初始化。当前导航 GICP 为局部匹配并在首次收敛后停止；任意出生点无初值定位不在本次交付中。默认机器人外参按模型关节零位计算，实际 TF 不同必须重新导入实际 URDF/关节位置并导出。完整操作与坐标推导见 [导航导出说明](10_navigation_export.md)。

### dev_new_urdf 导航适配修正 · 2026-12-13

甲方指定参考分支为 dev_new_urdf，检查基线 [`83824fc`](https://github.com/LC-RoboMaster/LCRM_Navigation/tree/83824fccd82cd0318e0c1d0cd286a5fb1fa609d4)。本节取代上一节早期 main 适配。扫描仪运行时代码 [`ebf3af0`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/ebf3af027e4976946354b66eefb8df89551205b4)，[完整 CI 通过记录](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49083948215)，[验证产物](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49083948215/artifacts/16664005480)。导航仓库未修改。

修正依据：该分支的 small_gicp 原样加载 map 坐标 PCD，不再应用安装外参。scan.pcd、map_frame.pcd 和二维图现在直接同帧；两份 PCD 内容完全相同。机器人模型换为 lc_sentry2027，Point-LIO body 参考为 mid360_imu，原始雷达仍为 front_mid360；URDF/关节角仅用于机器人 TF 参考，不作用于整张世界地图。附带 TF 子集已与完整原始 URDF 在三个 yaw 角、三个相关坐标系下逐项比对一致。

| 验证 | 结果 |
| --- | --- |
| Ubuntu 22.04 / Humble 工作空间 | 5 个包全部构建通过 |
| 后台自动测试 | 89 项全部通过，无跳过；其中 18 项导航回归 |
| Conda / Python ABI 构建回归 | 7 项通过 |
| Qt / VTK 流程 | 原有扫描、保存、回放、时间定位、PCD 加载，以及地面拾取、导航导出、二维预览通过 |
| 实际 Point-LIO / MCAP、DUFOMap 既有链路 | 通过 |
| lc_sentry2027 TF | 实际 robot_state_publisher 按非零 yaw 产生 mid360_imu 参考 TF，与报告一致；该非平凡安装变换不用于地图 |
| PCL 的 map 点云直接加载 | 3,200 个点原样读取，与查看副本坐标差为 0；这是文件/坐标一致性检查，不是测量精度 |
| Nav2 map_server | 原点、轴向、全部 free / occupied / unknown 格数与二维导出一致 |
| 实际机器人定位 | 仍需用现场地图、正确 TF/关节反馈与合理初值验证 |

报告升级为 schema_version=2、lcrm-dev_new_urdf-map-v2。旧记录标为需要重新导出，误选旧 main 的 scan.pcd 作为输入时拒绝处理；可从原始 map.pcd、清理后的地图或旧包 map_frame.pcd 重新导出，不需要重新采集。启动脚本明确选择 lc_sentry2027，并检查当前导航环境存在该模型配置。

该分支默认每 0.5 s 持续局部 GICP，首次收敛后继续更新，也支持 initialpose 更新初值；不是无初值全局检索。所有操作、坐标关系和迁移步骤见[导航导出说明](10_navigation_export.md)。

### 连续坡道地面提取 · 2026-12-13

甲方确认最大坡度默认 30°。运行时代码 [`fc8abbf`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/fc8abbf7c0cfd602e49be72f722b5e3a8b516782) 将原全局 ±0.3 m 候选带替换为低层 XY 采样、局部分位数、PCA 法向与地面起点连通扩展；ground_band 改为起点高度搜索容差。连续坡道的累计高差不再受该参数限制，细栅格真实台阶检测避免把台阶平滑成假坡道。随后 [`f1d2ee8`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/f1d2ee8cacefef406e9c4722ac2f715f8d65dbee) 补充最高坡面净空校验：天花板上限不足时拒绝导出，避免误删坡顶低矮障碍。

Qt 新增坡度、分位数、地形尺寸、从已拾取点扩展和可选的天花板绝对 Z 上限。结果窗口显示地面高程范围与未连通地形数。所有二维筛选只影响 PGM/YAML；scan.pcd 与 map_frame.pcd 仍保持一致的完整三维结构与 map 坐标。导航仓库及手机 APK 未改，旧扫描项目可直接重新导出。

| 验证 | 结果 |
| --- | --- |
| 当前执行环境后台测试 | 101 项中 100 项通过，1 项因 Unix socket 权限跳过；其中导航导出 30 项通过 |
| 系统 Python 构建环境隔离 | 7 项通过 |
| Qt/VTK 本地编译 | 通过 |
| 合成大地图资源检查 | 200 万点、50×50 m、7.5 m 累计高差，约 4.25 s；测试进程峰值 RSS 212.9 MiB，含输入生成。非目标硬件性能承诺 |
| Ubuntu 22.04 / Humble 集成 | [最终 CI](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49111658811) 全部通过：5 包构建、101 后台测试无跳过、7 项构建环境隔离、Qt 扫描/保存/回放/导出/PGM 预览、Point-LIO/MCAP、Nav2/PCL/TF；[最终验证产物](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49111658811/artifacts/16675142556) |
| 实扫地图/实车 | 待甲方检查坡面、净空、低障碍与定位；30° 阈值不等同实车爬坡能力证明 |

合成回归覆盖长上坡/下坡、带噪对角近 30° 坡面、38° 坡面阈值切换、高坡面障碍、密集天花板、单元内部台阶、独立桌面、未知间隔、二维剔除但三维保留、过低上限净空校验、坐标变换、内存限制与处理中取消。Humble 集成脚本增加真实 Nav2 对 28° 长坡、高处障碍和头顶回波的检查，并继续验证机器人 TF 参考和 PCL 原样加载。第一轮实际 map_server 已接纳的地面高程为 0–3.19 m，统计 6359 自由格、41 障碍格、4400 未知格，与生成 PGM 一致；[完整验证产物](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49111076346/artifacts/16674438594) 已人工核对 Qt 截图和验收 JSON。

单层地图的语义边界、参数与使用方法见[导航导出说明](10_navigation_export.md)。PGM 只保存 XY 占据状态，不保存坡面高程/法向；真实三维坡面仍在 GICP PCD 中。

### 点云整理与地面校正 · 2026-12-13

甲方选择默认体素 2 cm。实现提交 [`05f1277`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/05f1277686e1f4a1fda7889851b3bde0b7983869)：新增完整 PCD 的加权体素平均、统计离群过滤、可选局部平面有界收薄、拾取地面 RANSAC/Tukey 拟合、整图一次刚体校平。结果另存为 processed.pcd，附地面片段、坐标矩阵与处理报告；原图、原录包与轨迹保持原坐标。处理结果可继续导出 dev_new_urdf 的同帧 GICP/二维地图。

Qt 支持输入选择、参数调整、进度、手动取消、自动加载结果、原图/结果/地面片段对照、项目列表再次打开。导航导出标签明确区分原图地面 Z 与归零后的天花板上限；当前已校平结果默认使用 Z=0。新增系统 SciPy 依赖，安装脚本、package.xml、CI 和独立 CLI 同步更新，导航仓库与手机 APK 未改。

| 验证 | 结果 |
| --- | --- |
| 当前执行环境后台测试 | 122 项中 121 项通过，1 项因 Unix socket 权限跳过；新增点云处理 21 项全部通过 |
| 系统 Python 构建环境隔离 | 7 项通过 |
| Qt/VTK 本地编译 | 通过 |
| 合成资源检查 | 578322 原始点，96387 体素，最终 94597 点；约 5.47 s，测试进程峰值 RSS 109.7 MiB（含输入生成）；非目标设备性能承诺 |
| 合成几何检查 | 约 8.26° 倾斜、负高度地面校平通过；有噪墙面收薄测试要求标准差至少减少 20%，单点位移不超过 2 cm；细杆不投影 |
| Ubuntu 22.04 / Humble | [完整 CI](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49119528048) 全部通过：5 包构建、122 后台测试无跳过、7 项构建环境隔离、Qt 扫描/保存/回放/处理/导航导出、真实 Point-LIO/MCAP、PCL/TF/Nav2；[验证产物](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49119528048/artifacts/16678144462) |
| 实扫数据 | 待甲方对照原图检查地面选择、结构保留、局部墙厚和导航叠加；随机去噪不等同 SLAM 重影修复 |

测试覆盖跨块加权均值、负坐标体素、超预览预算、离群噪声、位移上限、细杆、倾斜负地面、选定上层平面、天花板密度、墙面误选拒绝、PCD 三格式、取消/失败清理、资源与原图保护、CLI、异步索引和处理后导航导出。Qt 流程在原有扫描/保存/回放后实际拾取并处理，再从新图导出二维预览；ROS 验证先将约 7.45° 倾斜场景校平，再使用真实 PCL、TF 与 Nav2 检查长坡和障碍。

已核对 CI 的处理窗口、处理结果、处理后点云截图及验收 JSON。ROS 场景原始 8002 点，经重复体素平均为 7962 点，关闭离群/收薄以单独核对刚体校平；报告地面校正角 7.44845°、平面 d=1.249999995 m、近面回波 RMS 2.08 mm，后续导航保持全部 7962 点。Qt 演示则使用默认全部处理开关，78000 原始点平均为 11745 体素、删除 451 个离群点、保留 11294 点，成功打开结果并继续导出 PGM。合成数据证据不替代甲方实扫质量验收。

操作、参数及不可逆几何改动边界见[点云整理说明](11_cloud_processing.md)。
