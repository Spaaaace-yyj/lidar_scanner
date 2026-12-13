# 第三方来源与许可说明

本仓库是扫描仪应用与既有 ROS 2 组件的组合工作空间。下列来源、作者标识、许可证和源文件声明应随再分发保留；根目录新应用代码许可不覆盖第三方目录。

| 路径 / 组件 | 来源 | 随仓库许可依据 |
| --- | --- | --- |
| `src/mid360_agras_driver` | [xiaobai0818/mid360-agras-ros](https://gitee.com/xiaobai0818/mid360-agras-ros)；[Spaaaace-yyj ROS 2 适配](https://github.com/Spaaaace-yyj/Mid360-Agras-ros2-driver) | 当前 package.xml 声明 MIT；维护者 xiaobai，邮箱 3164168130@qq.com；副本未附独立 LICENSE 原文，保留声明与出处，不补造原作者许可 |
| `src/Point-LIO` | [hku-mars/Point-LIO](https://github.com/hku-mars/Point-LIO)，本仓库已有 ROS 2 移植 | [现有 LICENSE](src/Point-LIO/LICENSE)，含 Ji Zhang / SWRI 等原始版权与三条款条件；具体文件声明仍适用 |
| `src/Point-LIO/include/IKFoM` | 随 Point-LIO 附带 IKFoM | [独立 LICENSE](src/Point-LIO/include/IKFoM/LICENSE)，随附文本为 GNU GPL v2；部分源文件另有作者与许可声明，不能用外层 BSD 覆盖 |
| `src/livox_ros_driver2` | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) | [LICENSE.txt](src/livox_ros_driver2/LICENSE.txt)，含 Livox、RapidJSON、ROS 组件声明 |
| `src/livox_ros_driver2/Livox-SDK2` | [Livox-SDK/Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) 随已有包提供的头文件及 amd64 / arm64 库 | 保留随 Livox 驱动的协议、头文件声明及 SDK 使用条款 |
| Qt / VTK / ROS 2 / NumPy / PCL / Eigen / glog | 系统依赖，各官方项目 | 各自协议，分发二进制时一并满足其要求 |
| `src/scanner_backend/config/lcrm_navigation.urdf` | [LC-RoboMaster/LCRM_Navigation](https://github.com/LC-RoboMaster/LCRM_Navigation/tree/cb60df3f905040ab4743570debcb2489389d4853) 的 `lc2025_sentry_robot.sdf.xmacro`、`rm25_example_robot.def.xmacro`、`mid360/model.sdf.xmacro`；模型上游为 [SMBU-PolarBear-Robotics-Team/pb2025_robot_description](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_robot_description) | Apache-2.0；只提取 TF 关节链，保留[许可证副本](src/scanner_backend/config/LCRM_Navigation-LICENSE.txt)，生成的导航包也附带该许可 |

离线导航栅格化参考同一导航基线 `terrain_analysis`（源文件声明 Copyright 2025 Lihan Chen，Apache-2.0）的邻域地面分位数与相对高度判障思路，由扫描仪实现独立离线版本，没有复制或运行原 ROS 节点，也未修改导航仓库。坐标兼容依据其 `small_gicp_relocalization::loadGlobalMap` 的实际加载外参逻辑，详见[导航导出说明](docs/10_navigation_export.md)。

v0.1 新增 `scanner_backend`、`scanner_ui`、scripts、文档与测试。Point-LIO 仅增加可配置保存 / 日志目录、保存服务、原子 PCD 与退出集成。Agras 的原协议解析沿用既有版本，消息类型保持为官方 livox_ros_driver2。再分发时保留随包组件的原始许可文本。
