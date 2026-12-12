# 使用扫描仪录包离线测试DUFOMap

本工具针对本仓库Point-LIO和扫描仪项目格式。直接读取已经结束保存的项目，导出DUFOMap所需的逐帧点云及雷达位姿，再用上游算法离线生成静态地图。现有Qt/手机采集入口和原始数据不受影响；本次没有新增UI按钮。

算法来源：[DUFOMap论文](https://arxiv.org/abs/2403.01449)、[官方实现](https://github.com/KTH-RPL/dufomap)、[统一数据格式](https://kth-rpl.github.io/DynamicMap_Benchmark/data/)。工具通过独立安装的 `dufomap==1.1.1` Python API调用官方算法，未自行实现一个近似清理器；依赖许可以对应上游项目/发行包为准。

## 1. 检查项目

先结束并保存项目，完整项目中应保留：

- `raw/metadata.yaml` 与原始MCAP或DB3文件。
- `config/scanner.json`、`config/pointlio.yaml`，以及存在时的 `config/pointlio.override.yaml`。
- 录包内的 `/cloud_registered`（PointCloud2）和 `/aft_mapped_to_init`（Odometry）；自定义话题名从项目快照读取。

在Ubuntu22.04电脑的扫描仪仓库执行。`vision`是Python3.8，因此导出阶段明确使用系统Python3.10；DUFOMap放在单独虚拟环境中。

```bash
cd ~/Code/HBUT2025_rm_vision/lidar_scanner
git pull --ff-only
sudo apt install -y python3-venv python3-yaml
source /opt/ros/humble/setup.bash
source install/setup.bash

# 替换成已保存项目的真实目录。不要指向raw子目录。
SCAN_PROJECT="$HOME/LidarScannerProjects/替换为你的项目目录"
ros2 bag info "$SCAN_PROJECT/raw"
```

本版本脚本直接从仓库源码运行，新增离线脚本无需为了测试重新编译Qt或Point-LIO。两个shell入口会在子进程中隔离Conda环境，父终端可以继续保持vision激活。导出使用标准PointCloud2和Odometry，不依赖反序列化原始CustomMsg。

## 2. 先导出60秒片段

```bash
DUFO_TEST="$HOME/LidarScannerAnalysis/dufomap-test-01"
./scripts/export_dufomap.sh \
  --project "$SCAN_PROJECT" \
  --output "$DUFO_TEST/input" \
  --start 0 --duration 60
```

`--start`相对第一帧建图点云的header时间，0不是录包最早原始雷达消息的时刻。可以换成 `--start 120 --duration 60` 测试人影比较明显的片段。首次用 `--stride 1`（默认）保留片段内全部建图帧；抽帧会减少自由空间证据。

成功后 `input/pcd/000000.pcd` 等文件保存世界坐标XYZI；`VIEWPOINT`保存对应雷达在世界中的位置与四元数。`input/export.json`记录参数、帧数、点数、精确/插值匹配数量和无位姿跳过的帧数；`frames.csv`保留原始header纳秒时间戳。

导出和结果目录都拒绝覆盖已有文件夹。重测时改成 `dufomap-test-02` 等新目录。转换失败的目录保留失败报告供排查，原始项目保持不变。

## 3. 安装独立算法环境

```bash
/usr/bin/python3 -m venv "$HOME/.venvs/lidar-dufomap"
DUFO_PY="$HOME/.venvs/lidar-dufomap/bin/python"
"$DUFO_PY" -m pip install --upgrade pip
"$DUFO_PY" -m pip install -r requirements-dufomap.txt
```

无需激活这个环境，也不要用sudo pip修改ROS系统Python。先在当前Ubuntu22.04 x86_64电脑验证；A7Z的ARM64二进制轮子/源码编译和速度需要另外验证。

## 4. 运行官方算法

```bash
./scripts/run_dufomap.sh \
  --data "$DUFO_TEST/input" \
  --output "$DUFO_TEST/result" \
  --resolution 0.1 --d-s 0.2 --d-p 1 --threads 4
```

使用两遍处理：第一遍将全部选定帧积分为自由空间证据，第二遍使用完整证据逐帧分类。Python每次只加载一帧，不反复拼接整个项目点云；算法体素地图本身的内存仍随场景增长。

默认只处理距每帧雷达原点0.2–50米内的点，可通过 `--min-range` / `--max-range` 改变。积分和分类使用相同距离范围，输出三份PCD：

| 文件 | 用途 |
|---|---|
| `raw_map.pcd` | 本片段、相同距离筛选后的原始对照地图 |
| `static_map.pcd` | 算法保留的静态地图 |
| `dynamic_points.pcd` | 本次被算法删除的点，方便检查误删 |
| `result.json` | 输入/静态/动态点数、删除比例、参数与耗时 |

输出保留世界坐标和原intensity。它们是最终合并地图，VIEWPOINT为单位位姿，可以在现有Qt“打开PCD”或手机电脑PCD查看功能中打开。不要把导入点数不同直接解释为算法准确率：距离筛选、时间片段及Point-LIO自身下采样均会影响点数；删除比例也不是准确率。

## 5. 怎么判断效果

在相同坐标下对照 `raw_map.pcd`、`static_map.pcd`、`dynamic_points.pcd`：检查人员拖影是否减少，同时检查地面、墙角、细柱、门框等静态结构是否被误删。先确认位姿和地图没有明显错位，再比较参数。

手持者始终伴随雷达移动的情况可能缺少局部自由空间观测，DUFOMap不保证彻底删除所有操作者点。它也不能恢复从未被雷达看到的遮挡背景。操作者前置几何遮罩与离线动态清理可以作为两个独立阶段，先用本工具看实际残留。

60秒片段满意后，使用新的输出目录并省略 `--duration` 测试整包。数据没有人工动态/静态标签，因此这里能做定性对照和数据一致性验证，不能给出真实去人准确率。

## 坐标和时间约定

- `/cloud_registered`已经是世界坐标，导出和DUFOMap调用都不再乘一次里程计变换；调用使用 `cloud_transform=False`。
- 本仓库 `/aft_mapped_to_init` 是 `T_world_IMU`，child为 `body`。雷达原点和姿态按 `T_world_LiDAR = T_world_IMU × T_IMU_LiDAR` 计算；外参读取采集时项目快照。
- PCD VIEWPOINT顺序是 `tx ty tz qw qx qy qz`，不是ROS消息中的xyzw顺序。
- 按消息header纳秒时间配对，不用录包接收时间。优先精确匹配；缺少精确位姿时只在前后有效位姿之间插值，位置线性插值、姿态SLERP。不向轨迹外推，默认前后位姿总间隔不超过0.15秒；跳过数量写入报告。
- 启用了在线外参估计的录包不能仅用静态配置恢复真实逐帧雷达位姿，工具会拒绝并提示需要额外适配。
- 原生 `pointlio/*.pcd` 是多帧合并分片；项目 `map.pcd` 是全局合并图，不能直接替代有采集视点的逐帧输入。

## 只有独立raw目录或缺少建图输出

有世界点云和里程计、但项目配置不在一起时，可以指定实际采集参数：

```bash
./scripts/export_dufomap.sh \
  --bag /实际录包目录 \
  --pointlio-config /采集时的pointlio.yaml \
  --pointlio-config /采集时的pointlio.override.yaml \
  --output "$HOME/LidarScannerAnalysis/standalone/input" --duration 60
```

如果只有 `/livox/lidar` 和 `/livox/imu`，需要先离线运行Point-LIO获得世界点云和位姿。停止现场扫描服务，在已source工作空间的三个终端依次运行（路径需替换，雷达/IMU话题按原包实际名称）：

```bash
# 终端1：使用该包实际采集参数，只运行建图，不启动实体雷达驱动。
ros2 run point_lio pointlio_mapping --ros-args \
  --params-file /实际采集参数/pointlio.yaml \
  -p use_sim_time:=true -p publish/scan_publish_en:=true \
  -p pcd_save/pcd_save_en:=false \
  -r /cloud_registered:=/dufomap/cloud_registered \
  -r /aft_mapped_to_init:=/dufomap/odometry

# 终端2：新建派生录包，等待录包就绪后再播放。
ros2 bag record -s mcap -o /新的派生录包目录 \
  /dufomap/cloud_registered /dufomap/odometry

# 终端3：仅播放原始输入，避免旧建图输出与新输出混合。
ros2 bag play /原始录包目录 --clock --topics /livox/lidar /livox/imu
```

播放结束后先给Point-LIO留出处理时间，再Ctrl+C停止派生录包和建图。然后用 `--bag` 配合 `--cloud-topic /dufomap/cloud_registered --odom-topic /dufomap/odometry` 导出。此补充流程需要原始时间戳、IMU和实际参数正确；它不是对旧合并PCD直接补造位姿。

## 交付验证 · 2026-12-12

代码基线：[`1478953`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/1478953a36c34677b8344e4ba6a888a240ae8eb7)。[完整CI](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48962287944)通过71项后台测试、7项构建环境测试、官方DUFOMap1.1.1原生算法测试、完整Humble工作空间构建、ROS关闭、Qt/VTK操作，以及合成原始输入经过真实Point-LIO/MCAP后再导出的流程。

新增回归覆盖世界点云不二次变换、IMU到LiDAR外参组合、wxyz顺序、纳秒精度匹配/SLERP与禁止外推、采集配置快照、文件保护、PCD完整性。算法测试使用世界原点之外的静态墙面和短时移动面片，验证保留静态墙、删除部分动态面片、XYZI及坐标不变和点数守恒。该合成测试不代表实际去人准确率；尚未接收用户这次实录文件，实际效果由上述60秒片段对照验证。

本节后的文档提交仅补充验证记录，运行时代码与上述基线一致。
