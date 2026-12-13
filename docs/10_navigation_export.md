# 导出 LCRM 机器人导航地图

新增于 2026-12-13。目标导航仓库为 [LC-RoboMaster/LCRM_Navigation](https://github.com/LC-RoboMaster/LCRM_Navigation)，按甲方指定的 **dev_new_urdf** 分支检查，基线 [`83824fc`](https://github.com/LC-RoboMaster/LCRM_Navigation/tree/83824fccd82cd0318e0c1d0cd286a5fb1fa609d4)。本次只修改扫描仪电脑端；导航源码、驱动、Point-LIO 和手机 APK 均未修改。

输入可以是项目完整 `map.pcd`、DUFOMap 的 `static_map.pcd` 或其他保持米制坐标的完整 PCD。三维导出只做刚体坐标变换，不增加降采样、平滑或位姿优化；过滤无效数值，显式指定 XY 裁剪时同时裁剪三维和二维。界面 12 万点预览上限不影响导出。

若需要先体素去噪、减小随机表面厚度或校正整图地面倾斜，可先使用[点云整理与地面校正](11_cloud_processing.md)，再以其完整 `processed.pcd` 为导航导出输入。校平后地面约为 Z=0，不重复使用原图的负地面高度；导航三维输出保留处理结果的全部有效点。

## Qt 操作

1. 更新源码后运行 `./build.sh`，再通过 `./scripts/start_scanner.sh` 打开。原有扫描、项目管理、回放和手机服务用法不变。
2. 结束并保存扫描，打开完整项目地图；也可“打开外部 PCD”选择清理后的地图。
3. 推荐先在三维地图的地面上 **Ctrl＋左键** 拾取一点，界面显示其 XYZ。点击左侧 **导出导航地图…**，确认完整输入文件和新的导出目录；同一 PCD 的拾取高度会自动填入，默认同时使用该点确定地面连通区域。坡道上也可拾取。
4. 在“地图与地面”设置分辨率、起点地面高度、最大可通行坡度（默认 **30°**）、障碍高度和净空。自动估计仅用于寻找近水平起步地面的高度基准；纯斜坡地图请拾取或手动填写。地面 Z 是应用地图旋转后、平移前的高度；只将起点归零，坡道仍保留实际高差。
5. “坐标与机器人”页可设置地图 Roll / Pitch / Yaw 和 XY 偏移。通常先保留零值，沿用手持初始化的 XY 原点。已重力对齐的地图不要再套用机器人雷达安装倾角。修改旋转角后，再点“使用已拾取地面”，会按新旋转重新计算该点的地面 Z。
6. 机器人参考模型已换成该分支的 lc_sentry2027。URDF 和关节位置只用于核对机器人 TF，不参与整张地图的坐标变换；通常直接保留附带参考即可。原始 LiDAR 使用 front_mid360，Point-LIO 的 body 使用 mid360_imu。
7. 点击“生成导航地图”。处理在后台线程执行，状态条显示进度。导出与采集互斥；关闭软件会请求取消导出，原始地图不变。
8. 结果窗口显示二维预览、局部地面高程范围、坡度限制和未连通地形单元数：黑色障碍、白色已观测地面、灰色未知。检查墙面、低障碍、台阶和空洞。成功的项目导出记录在项目清单，`map_frame.pcd` 可从项目 PCD 列表再次打开。

“天花板绝对 Z 上限”默认关闭；启用后，仅在二维处理中删除最终 map.z 大于该值的点，GICP 点云仍保留。这个上限不是离地高度，必须高于最高坡面加机器人净空；程序会检查已接纳坡面的净空上界（含地形单元角落），不足时拒绝导出并提示提高上限或关闭过滤，避免裁掉坡顶低矮障碍。坡道很长或天花板高度变化较大时可保持关闭，由局部地面与连通性约束区分地面。原“地面高度允许变化”改为“起点高度搜索容差”，不再限制坡道累计高差。

## 产物与部署

| 文件 | 用途 |
| --- | --- |
| `scan.pcd` | 直接给 dev_new_urdf GICP 加载的 map 坐标完整三维地图 |
| `map_frame.pcd` | 与 scan.pcd 内容完全相同的三维查看副本，可与二维图直接叠加 |
| `map.pgm` / `map.yaml` | 配套 Nav2 栅格及分辨率、左下角原点、阈值 |
| `navigation_export.json` | 完成状态、输入、参数、变换矩阵、URDF 摘要、关节位置、统计 |
| `robot.urdf` | lc_sentry2027 的机器人 TF 参考快照，不变换世界地图 |
| `run_navigation.sh` | 向现有导航 launch 传入地图路径，不修改导航文件 |
| `README.md` / `LCRM_Navigation-LICENSE.txt` | 离线使用说明、来源与许可 |

**旧版 schema_version=1 导出针对 main 分支，不能直接给 dev_new_urdf 使用。** 请从原始项目 map.pcd、清理后的地图或旧包的 map_frame.pcd 重新导出；不要把旧 scan.pcd 当成原始地图输入。新报告为 schema_version=2，兼容标识为 lcrm-dev_new_urdf-map-v2。

输出目录必须尚不存在，拒绝覆盖。报告只有 `state=completed` 才表示整套产物可用；失败或取消记录 `failed` 并清理临时文件。将整个目录复制到机器人；YAML 图片路径与启动脚本使用相对路径。报告中的历史绝对路径用于追溯，复制后不自动改写。

机器人端应先切到并构建 `LCRM_Navigation` 的 **dev_new_urdf** 分支，再 source 该工作空间。使用：

```bash
source /opt/ros/humble/setup.bash
source /实际路径/LCRM_Navigation/install/setup.bash
bash /home/robot/maps/site-01/run_navigation.sh
```

等价启动命令：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  robot_name:=lc_sentry2027 slam:=False \
  map:=/home/robot/maps/site-01/map.yaml \
  prior_pcd_file:=/home/robot/maps/site-01/scan.pcd
```

不需要把地图塞回导航源码后重新编译，也不需要执行旧 `cp_map_data.sh`。其他导航参数可追加到 `run_navigation.sh`。

## 坐标处理：整张地图与机器人安装关系分开

手持地图的世界坐标为 S，最终导航地图为 M。用户只对地图选择一次刚体变换 B：

```text
p_map = B p_scan
      = Rz(yaw) Ry(pitch) Rx(roll) p_scan + [offset_x, offset_y, -ground_z]
p_scan_pcd = p_map
```

地图旋转角在界面/CLI 中为度，URDF origin.rpy 与关节角为 rad。选定地面平移到 map.z=0；手持初始化的 XY 原点和朝向可以保留。机器人不必在手持初始化位置开机，GICP 计算 map→odom 对应关系。

**dev_new_urdf 的 loadGlobalMap 原样加载 PCD，不预乘机器人安装外参。** 导航本身通过 pcd_map_saver 累积已在 odom 中的 registered_scan，与二维图同帧；扫描仪导出也遵守同一个约定：scan.pcd、map_frame.pcd 和二维图直接共用 map 坐标。三维文件保留两个名称便于既有工作流使用，内容完全一致，可以任选其一检查三维/二维叠加。

| 报告字段 | 含义 |
| --- | --- |
| T_map_input / T_pcd_input | 同一个地图变换 B |
| T_map_pcd_runtime | 单位阵：导航直接加载地图，不预变换 |
| T_robot_base_body | 参考 URDF 中 base_footprint→mid360_imu 的变换，不参与世界地图转换 |
| navigation_branch / navigation_commit | dev_new_urdf / 83824fccd82cd0318e0c1d0cd286a5fb1fa609d4 |
| robot.source | 模型来源路径、分支、提交与原始 blob |

之前针对 main 的实现采用 A^-1 B 预补偿，不适用于本分支。不能只改旧包清单中的分支名称，必须重新导出。原始 PCD 始终未被修改。

## 机器人模型与 TF

随软件附带 `src/lc_robot_description/urdf/lc_sentry2027.urdf` 的 TF 子集，原始关节 origin/axis 不变，仅省略网格和惯量。相关链为：

- base_footprint → base_link → yaw_link → lidar_fixed_link → mid360_link → mid360_imu。
- front_mid360 与 mid360_link 重合，供原始 LiDAR 使用；gimbal_yaw 与 yaw_link 重合。
- Point-LIO 的 body 是 mid360_imu。新模型覆盖文件把 loam_interface、sensor_scan_generation 和 GICP 的 lidar_frame 参数统一为 mid360_imu。
- 活动关节名为 yaw_joint；默认参考零位，实际导航由 serial/gimbal_joint_state 提供反馈。

模型包含约 22° 安装倾斜、180° 雷达方向和 LiDAR/IMU 小偏移；不会再使用旧模型的 [-0.2,0.1,0.543] m 外参。报告中的零位变换只是机器人参考，扫描时的手持高度与建筑世界原点仍由地图地面和用户设置决定。改变参考关节角不得让整张世界地图旋转。

导航中的 loam_interface 用首帧姿态计算 odom 与 LIO 世界系的重定基，pcd_map_saver 保存该 odom 下的点云。它处理的是机器人在线 TF；不能把这个机器人启动变换直接套到手持地图上。世界地图和机器人之间的剩余刚体关系由 GICP 的 map→odom 估计。

## 二维地图算法与参数

导航现有建图流程是 `terrain_analysis -> pointcloud_to_laserscan -> slam_toolbox -> map_saver`，没有直接读取完整 PCD 的离线转换器。本工具实现独立离线地形栅格化，沿用邻域地面分位数与相对高度判障思路；不重算轨迹，也不宣称与 slam_toolbox 的射线占据概率完全一致。

1. 完整读取 PCD，统一地图坐标。自动基准模式结合 XY 覆盖、近水平平面拟合和面积检查寻找较低地面，不按点数最多的高度直接选天花板。无法确认时要求拾取/手动设置。它仅确定高度原点，并不把所有地面压平。
2. 可选地按最终 map Z 删除上限之外的二维候选。每个精细 XY 栅格保留最低真实回波作为地形采样，均衡重复扫描密度；每个约 0.2 m 地形单元再选 0.2 低分位对应的真实 XYZ。没有以全局 Z=0 为中心的高度带限制。三维文件和最终障碍统计仍使用完整有效输入。
3. 使用 3×3 地形单元中的候选拟合 PCA 法向，检查二维支撑面积、平面残差与至少 10 个独立 XY 采样。法向取向上，坡度为 `acos(n_z)`，超过默认 30° 的地形不判可通行。按实际 XY 位置求局部平面高度，避免用一个单元的常数高度误判坡道上沿。
4. 从拾取点所在的支持地面开始区域扩展；仅指定地面 Z 时，在 ±ground_band 内选择最接近基准、支撑充分的起点。相邻坡面必须在共同边界连续。天花板、桌面即使法向竖直，也不会仅凭法向被接纳为地面。实际相邻低层回波还会在扣除坡面正常升高后检查台阶；超过默认 0.1 m 时阻断。单元内部的台阶也会阻断，避免平面拟合把它平滑成假坡道。
5. 完整点云相对于局部平面 **竖直高度** 0.1–0.5 m 的点记为障碍，对应导航的净空范围。邻接地面平面可供边界障碍计算高度，但不能生成自由格。仅与起点连通、满足容差的真实地面观测提供自由格；无法建模的区域保留未知，不以全局 Z 补成自由地面。
6. 默认最多补 0.1 m 邻近地面小洞，不穿过检测到的障碍；设 0 关闭。补洞代表局部可通行推断，不把包围盒/凸包涂白。GICP 的 scan.pcd 与 map_frame.pcd 保留真实坡道、墙、天花板和强度，不受分位数、法向或二维天花板剔除影响。

导航的 terrain_analysis 先按点相对当前机器人高度的 min_rel_z/max_rel_z 取候选，再用邻域分位数估地面；高度窗口会随机器人移动。离线地图没有这个移动窗口，因此这里采用局部法向和从地面起点扩展的约束，不能对整图重复套一个固定 Z 带。当前算法是有观测支持的单层几何估计，不是语义分割；与地面没有连续观测连接的区域会保留未知，必要时重新选择起点、提高地形单元尺寸或分别导出区域。

负障碍、玻璃、积水和遮挡区域不能仅凭静态投影证明可通行。普通 Nav2 栅格只表示一个行走层，重叠多楼层需分别导出；同一 XY 的桥面和桥下无法在一张二维图中同时表达。台阶、坡度与净空参数需按实车能力设置；30° 是本次选定的默认阈值，不代表机器人已经验证能通过。隧道/变形通道仍由导航现有编辑器标注。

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
  --min-obstacle-height 0.1 --max-obstacle-height 0.5 \
  --max-slope-deg 30
```

| 参数 | 默认值与含义 |
| --- | --- |
| `--max-slope-deg` | 30，可通行地形最大坡度，支持 0–60° 内的正数 |
| `--ground-z` | 自动；旋转后、平移前的起点地面 Z，最终只将该基准归零 |
| `--ground-seed-x` / `--ground-seed-y` | 可选，必须成对；使用旋转和平移后的最终 map XY，确定地面连通区域 |
| `--ground-band` | 0.3 m，起点基准高度搜索容差，**不限制坡道总高差** |
| `--ceiling-z` | 关闭；最终 map 中的绝对 Z 上限，**仅二维**，如 `--ceiling-z 3.0`；须高于最高坡面加净空 |
| `--ground-quantile` | 0.2，独立 XY 低层采样的局部分位数，范围 0–0.5 |
| `--terrain-cell` | 0.2 m，法向拟合的地形单元尺寸；稀疏地图可适当增大 |
| `--ground-tolerance` | 0.06 m，局部平面拟合及地面测量容差 |
| `--minimum-ground-points` | 10，邻域最少独立 XY 采样；重复点不提高覆盖支撑 |
| `--max-step-height` | 0.1 m，扣除连续坡面升高后的最大突变 |
| `--ground-fill-radius` | 0.1 m，自由地面的邻近补洞距离；0 关闭 |

高级坐标/障碍参数仍包括 `--roll-deg`、`--pitch-deg`、`--offset-x`、`--offset-y`、`--minimum-obstacle-points`、`--padding`。`--bounds XMIN YMIN XMAX YMAX` 在最终 map 坐标裁剪 XY，同时影响三维和二维。角度先旋转，再平移。单一绝对 Z 上限不能替代随地面变化的净空检测；坡道不适合统一上限时保持关闭。

自定义机器人 TF 参考可传 `--robot-urdf /实际机器人.urdf --base-frame base_footprint --lidar-frame mid360_imu`，非零关节传 `--joint yaw_joint=0.2`，可重复，角度为 rad。这些选项只更改参考信息，不改变导出点云或二维图。支持普通 fixed/revolute/continuous/prismatic 关节链；mimic、floating 或未展开 xacro 需先转成实际静态 URDF。

栅格最多 1200 万格、地形单元最多 100 万个；超出会报错，需裁剪或增大分辨率/地形单元。低层代表点的 Z/XY 偏移使用三张 float32 图，在最大精细栅格下占 144 MB；邻域拟合分批执行，内存还包括法向、占据图和读写缓冲。无需安装 SciPy/PCL 即可离线转换。binary PCD 分块读取，三维点数不受预览预算影响；压缩 PCD 展开长度限 512 MiB，超过时先转换为 binary PCD。

## 当前 GICP 的运行方式与初始化

该分支默认 continuous_relocalization=true，以 0.5 s 间隔持续匹配、最多 10 次迭代，并以上次结果作为下一次初值。也可以在导航启动参数中设置 continuous_relocalization:=False 切为单次模式。默认持续模式下不会在首次收敛后停止，initialpose 可以更新初始位姿后继续匹配。

持续匹配仍是局部 GICP，不是任意出生点全局检索。首次定位应提供合理初值，可在 RViz 设置位置和朝向；随后检查实际点云/静态地图重合情况。不要把“持续定位”理解为必然能从任意错误初值找回地图。

先在 RViz 叠加二维地图、实时点云和机器人 TF，检查墙面、地面高度和目标点对应后再导航。合成验证不替代实际定位成功率、地图精度与可通行性验收。

## 验证

- `test_navigation_export.py`：30 项。新增超过 2 m 高差的上下坡、带噪声的对角近 30° 坡面、38° 坡面在 30°/40° 阈值下的不同结果、高坡面障碍、桌面/单元内部台阶、密集天花板、无观测连接、二维天花板剔除仍保留完整三维点、过低天花板上限的净空校验、变换后的起点、内存边界和地面拟合中取消；保留原有坐标、URDF、PCD、PGM、异步索引等回归。
- Qt smoke：实际 Ctrl＋左键拾取三维地面、检查 30°/起点/天花板控件、确认参数传入后台、生成导航包并读取 PGM 预览，同时保留扫描、保存、回放、定位和 PCD 查看检查。
- `scripts/test_navigation_ros.py`：真实 Humble robot_state_publisher 产生 lc_sentry2027 的非零 yaw 参考 TF，真实 PCL 原样加载含 28° 长坡与高处点的完整地图，真实 Nav2 map_server 核对原点、unknown/free/occupied 格数、高处坡面自由格、其上障碍与头顶回波，确保安装倾角不被重复应用。

```bash
./scripts/test_backend.sh
source install/setup.bash
ROS_DOMAIN_ID=80 /usr/bin/python3 scripts/test_navigation_ros.py
```

当前运行时代码基线：[`ebf3af0`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/ebf3af027e4976946354b66eefb8df89551205b4)。[dev_new_urdf 适配完整 CI 已通过](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49083948215)：5 个包构建、89 项后台测试、7 项构建环境回归、Qt 操作、实际 PCL 原样加载 map 点云、lc_sentry2027 参考 TF 和 Nav2 map_server 检查。[验证产物](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/49083948215/artifacts/16664005480)，详见[交付记录](06_delivery_report.md)。
