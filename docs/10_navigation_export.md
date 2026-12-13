# 导出 LCRM 机器人导航地图

新增于 2026-12-13。目标导航仓库为 [LC-RoboMaster/LCRM_Navigation](https://github.com/LC-RoboMaster/LCRM_Navigation)，检查基线 [`cb60df3`](https://github.com/LC-RoboMaster/LCRM_Navigation/tree/cb60df3f905040ab4743570debcb2489389d4853)。本次只修改扫描仪电脑端；导航源码、驱动、Point-LIO 和手机 APK 均未修改。

输入可以是项目完整 `map.pcd`、DUFOMap 的 `static_map.pcd` 或其他保持米制坐标的完整 PCD。三维导出只做刚体坐标变换，不增加降采样、平滑或位姿优化；过滤无效数值，显式指定 XY 裁剪时同时裁剪三维和二维。界面 12 万点预览上限不影响导出。

## Qt 操作

1. 更新源码后运行 `./build.sh`，再通过 `./scripts/start_scanner.sh` 打开。原有扫描、项目管理、回放和手机服务用法不变。
2. 结束并保存扫描，打开完整项目地图；也可“打开外部 PCD”选择清理后的地图。
3. 推荐先在三维地图的地面上 **Ctrl＋左键** 拾取一点，界面显示其 XYZ。点击左侧 **导出导航地图…**，确认完整输入文件和新的导出目录；同一 PCD 的拾取高度会自动填入地面设置。
4. 在“地图与地面”设置分辨率、地面高度、障碍高度和净空。近水平单层场景可先自动估计地面；已知地面 Z 时关闭自动模式手动填写。这里的地面 Z 是应用地图旋转后、平移前的高度。
5. “坐标与机器人”页可设置地图 Roll / Pitch / Yaw 和 XY 偏移。通常先保留零值，沿用手持初始化的 XY 原点。已重力对齐的地图不要再套用机器人雷达安装倾角。修改旋转角后，再点“使用已拾取地面”，会按新旋转重新计算该点的地面 Z。
6. 默认 TF 快照已从导航实际模型提取。实际机器人安装或活动关节位置不同，导入实际展开的 URDF，并填写关节位置 JSON（角度为 rad）。原始 SDF/xmacro 先用导航已有工具展开成 URDF。
7. 点击“生成导航地图”。处理在后台线程执行，状态条显示进度。导出与采集互斥；关闭软件会请求取消导出，原始地图不变。
8. 结果窗口显示二维预览：黑色障碍、白色已观测地面、灰色未知。检查墙面、低障碍、台阶和空洞。成功的项目导出记录在项目清单，`map_frame.pcd` 可从项目 PCD 列表再次打开。

## 产物与部署

| 文件 | 用途 |
| --- | --- |
| `scan.pcd` | 兼容当前 LCRM GICP 加载外参的完整三维地图 |
| `map_frame.pcd` | 最终 map 坐标中的完整三维地图，用于叠加和坐标检查 |
| `map.pgm` / `map.yaml` | 配套 Nav2 栅格及分辨率、左下角原点、阈值 |
| `navigation_export.json` | 完成状态、输入、参数、变换矩阵、URDF 摘要、关节位置、统计 |
| `robot.urdf` | 本次实际使用的机器人 TF 快照 |
| `run_navigation.sh` | 向现有导航 launch 传入地图路径，不修改导航文件 |
| `README.md` / `LCRM_Navigation-LICENSE.txt` | 离线使用说明、来源与许可 |

输出目录必须尚不存在，拒绝覆盖。报告只有 `state=completed` 才表示整套产物可用；失败或取消记录 `failed` 并清理临时文件。将整个目录复制到机器人；YAML 图片路径与启动脚本使用相对路径。报告中的历史绝对路径用于追溯，复制后不自动改写。

机器人上使用：

```bash
source /opt/ros/humble/setup.bash
source /实际路径/LCRM_Navigation/install/setup.bash
bash /home/robot/maps/site-01/run_navigation.sh
```

等价启动命令：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=False \
  map:=/home/robot/maps/site-01/map.yaml \
  prior_pcd_file:=/home/robot/maps/site-01/scan.pcd
```

不需要把地图塞回导航源码后重新编译，也不需要执行旧 `cp_map_data.sh`。其他导航参数可追加到 `run_navigation.sh`。

## 为什么需要两份三维点云

手持地图世界坐标为 S，最终导航坐标为 M。设用户选择的地图变换为 B：

```text
p_map = B p_scan
      = Rz(yaw) Ry(pitch) Rx(roll) p_scan + [offset_x, offset_y, -ground_z]
```

界面/CLI 地图旋转角为度，URDF origin.rpy 和活动关节角为弧度。自动地面在旋转后估计，使选定地面移到 map.z=0。手持 XY 原点和地图朝向可以任意，机器人不必在同一位置开机。

当前导航的 `small_gicp_relocalization::loadGlobalMap` 读取 PCD 后，会查询 `base_frame <- lidar_frame` 的 TF，并对整张点云左乘该变换。记这个机器人外参为 A。本工具据此输出：

| 数据 | 坐标表达 |
| --- | --- |
| 二维地图、`map_frame.pcd` | `B p_scan` |
| `scan.pcd` 文件中的点 | `A^-1 B p_scan` |
| GICP 内部最终加载的点 | `A (A^-1 B p_scan) = B p_scan` |

这是兼容当前导航加载逻辑的补偿，不是把世界地图附着到运动中的雷达上。**不要把 map_frame.pcd 直接交给当前导航的 prior_pcd_file**，否则会重复应用安装外参；也不要单独旋转/移动 PGM。若将来导航改成直接读取 map 坐标点云，应改用 `map_frame.pcd` 并重新核对加载约定。

导航默认由 `robot_state_publisher_launch.py` 选择 `lc2025_sentry_robot.sdf.xmacro`，再转换成 URDF；不是 `lc_robot_description/urdf/robot_description.urdf` 那份所有安装位姿为零的示例。随扫描仪附带的是实际模型的 TF 关节链，不需要网格、惯量和碰撞模型。

默认零位 `base_footprint <- front_mid360` 为平移 `[-0.2, 0.1, 0.543] m`、单位旋转，高度来自 `0.077+0.026+0.44`。这是所检查模型的结果，不是所有 MID360 机器人的通用外参。两个 yaw 关节默认零位；报告列出隐式取零的关节。**GICP 启动时的实际 TF 必须与导出记录相同。**

URDF 只能描述机器人内部安装，不能推断手持高度、扫描员位置或建筑绝对坐标。手持地面基准由点云及用户设置决定。

## 二维地图算法与参数

导航现有建图流程是 `terrain_analysis -> pointcloud_to_laserscan -> slam_toolbox -> map_saver`，没有直接读取完整 PCD 的离线转换器。本工具实现独立离线地形栅格化，沿用邻域地面分位数与相对高度判障思路；不重算轨迹，也不宣称与 slam_toolbox 的射线占据概率完全一致。

1. 完整读取 PCD，统一地图坐标。自动模式结合 XY 覆盖、平面拟合和二维面积检查，选较低的近水平地面候选；高处大面积天花板不能仅凭点数占优成为地面。不足以确认低处平面时会要求拾取/手动设置，而不是将仅有的高处平面当成可通行地面。它仍不是语义地面识别，结果窗口明确显示采用的地面 Z 与来源。
2. 在基准地面 ±0.3 m 范围收集候选，默认地形单元约 0.2 m。每个单元合并 3×3 邻域，取 0.2 分位、至少 10 个候选点。用 2 cm 高度直方图近似分位，再取选中 bin 内真实高度均值。
3. 默认相对局部地面 0.1–0.5 m 的点为障碍；净空上界对应当前导航 `vehicle_height=0.5`。没有局部地面时仅以基准高度补充障碍证据，不因此判为可通行。
4. 实际地面观测提供自由格；相邻地形高度差超过默认 0.1 m 时保守阻断台阶边界。默认最多补 0.1 m 邻近地面小洞，扩展不穿过已检测障碍；设 0 关闭。补洞代表局部可通行推断。
5. 未观测地面保持未知，障碍优先，不把整个包围盒/凸包涂白。高处屋顶仍保留在三维图中，不全部压到二维图堵死道路。

坡道高度变化受 ground_band 限制，超范围要分区域或手动调整。负障碍、玻璃、积水和遮挡区域不能仅凭静态投影证明可通行。普通 Nav2 栅格只表示一个行走层，重叠多楼层需分别导出。隧道/变形通道要用导航现有编辑器按新地图重新标注，导出不自动识别通道。

## 二维与三维的坐标对应

`map_frame.pcd` 的 x/y 与 Nav2 目标点、最终 map 世界坐标直接对应。YAML `origin=[ox,oy,0]` 是图片左下角格子边界在 map 中的位置，不是机器人出生点，也不强制把世界坐标移到图像左下角。

```text
格子中心 x = ox + (col + 0.5) * resolution
格子中心 y = oy + (row_from_bottom + 0.5) * resolution
PGM行号 = image_height - 1 - row_from_bottom
```

例如墙在 map 中的 `(3,2)`，三维地图与机器人定位仍用 `(3,2)`；图像像素由 origin 和 resolution 换算，不需另套 URDF。既有导航目标、禁行区、通道 JSON 应按新地图重标。

PGM 的障碍/自由/未知值为 0/254/205。YAML 使用 `free_thresh=0.196`、`occupied_thresh=0.65`；灰度 205 的占据概率约 0.196078，必须落在两个阈值之间。若改成 free_thresh=0.25，它会被 Humble map_server 读成自由格。

## CLI 与资源边界

只需系统 Python、NumPy、PyYAML，不需要 source ROS 或进入 DUFOMap 环境。脚本隔离 Conda Python 路径。

```bash
cd ~/Code/HBUT2025_rm_vision/lidar_scanner
./scripts/export_navigation.sh \
  --pcd "$HOME/LidarScannerAnalysis/dufomap-test-01/result/static_map.pcd" \
  --output "$HOME/LidarScannerNavigationExports/site-01"
```

已知旋转后的地面为 Z=-1.35 m，并希望地图朝向旋转 90°：

```bash
./scripts/export_navigation.sh \
  --pcd "/实际项目目录/map.pcd" \
  --output "$HOME/LidarScannerNavigationExports/site-02" \
  --ground-z -1.35 --yaw-deg 90 --resolution 0.05 \
  --min-obstacle-height 0.1 --max-obstacle-height 0.5
```

高级参数：`--roll-deg`、`--pitch-deg`、`--offset-x`、`--offset-y`、`--ground-band`、`--ground-tolerance`、`--ground-quantile`、`--terrain-cell`、`--minimum-ground-points`、`--minimum-obstacle-points`、`--max-step-height`、`--ground-fill-radius`、`--padding`。`--bounds XMIN YMIN XMAX YMAX` 在最终 map 坐标裁剪 XY，同时影响三维和二维。角度先旋转，再平移。

自定义机器人可传 `--robot-urdf /实际机器人.urdf --base-frame base_footprint --lidar-frame front_mid360`，非零关节传 `--joint gimbal_yaw_joint=0.2`，可重复，角度为 rad。支持普通 fixed/revolute/continuous/prismatic 关节链；mimic、floating 或未展开 xacro 需先转成实际静态 URDF。

栅格最多 1200 万格、地面统计最多 3200 万 bin 单元；超出会报错，需裁剪、增大栅格/地形单元或减小地面范围。binary PCD 分块读取，三维点数不受预览预算影响；压缩 PCD 展开长度限 512 MiB，超过时先转换为 binary PCD。不要用抽稀预览替代全量输入。

## 当前 GICP 的初始化边界

当前代码从单位阵附近开始局部匹配，首次收敛后更新 map->odom 并停止注册定时器；没有任意出生点全局搜索，也没有对“收敛但错误”的结果做完整检查。虽然订阅 initialpose，但首次收敛后点击初始位置不会重新执行那次 GICP。第一次应在已知初值附近验证，错误锁定需重启定位。任意位置启动需要导航端另加全局初始化或重定位触发机制，本次按要求不改导航。

先在 RViz 叠加静态二维图、实时云和机器人 TF，确认墙面、地面高度和目标点对应，再进行导航。合成验证不能替代实际重定位成功率、地图精度或可通行性实测。

## 验证

- `test_navigation_export.py`：16 项，覆盖完整点数与强度、旋转安装外参、地图变换、真实模型链与关节、地面估计、小面积地面与大天花板、缺少地面的拒绝行为、原点与上下翻转、未知阈值、障碍阻止补洞、裁剪、损坏文件、取消、拒绝覆盖和后台异步索引。
- Qt smoke：实际 Ctrl＋左键拾取三维地面、打开导出对话框、生成导航包并读取 PGM 预览，同时保留扫描、保存、回放、定位和 PCD 查看检查。
- `scripts/test_navigation_ros.py`：真实 Humble robot_state_publisher 产生倾斜安装 TF，真实 PCL 加载并变换点云，真实 Nav2 map_server 加载 PGM/YAML；核对全部 free/occupied/unknown 格数、原点与目标坐标。

```bash
./scripts/test_backend.sh
source install/setup.bash
ROS_DOMAIN_ID=80 /usr/bin/python3 scripts/test_navigation_ros.py
```


最终运行时代码基线为 [`8532201`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/85322012e409f5a8990a152ea45bf59c6a7720db)。[完整 CI 已通过](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49080815299)：87 项后台测试、Qt 地面拾取/导出/预览、既有 Point-LIO/MCAP 流程及真实机器人 TF、PCL、Nav2 map_server 检查。[验证产物](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49080815299/artifacts/16662097710)含界面截图、导航地图和验收报告。详见[交付记录](06_delivery_report.md)。
