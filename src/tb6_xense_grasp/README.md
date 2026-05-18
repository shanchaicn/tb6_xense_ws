# tb6_xense_grasp

将 GraspNet 抓取 API 与 TB6 机械臂 ROS2 工作空间结合：订阅 RealSense 图像，推理抓取位姿并发布到 `base_link`（或相机系），供 MoveIt/机械臂使用。

## 依赖

- **graspnetAPI**：`~/tc6_xense/lib/graspnetAPI`（或通过 `GRASPNET_API` 指定）
- **graspnet-baseline**：`~/tc6_xense/lib/graspnet-baseline`（或通过 `GRASPNET_BASELINE` 指定）
- 已安装：PyTorch、Open3D、numpy、scipy、cv_bridge；graspnetAPI 的 Python 依赖（如 `pip install -e ~/tc6_xense/lib/graspnetAPI`）
- 模型权重：`graspnet-baseline/logs/log_rs/checkpoint.tar`（或 launch/参数里设置 `checkpoint_path`）

## 与现有 ws 的结合方式

1. **编译**
   ```bash
   cd ~/study/tb6_xense_ws
   colcon build --packages-select tb6_xense_grasp
   source install/setup.bash
   ```

2. **启动 RealSense + 手眼 TF（相机在机械臂上）**
   ```bash
   # 终端 1：RealSense（需 align_depth 与 pointcloud 以便自动加载点云）
   ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true pointcloud.enable:=true
   # 若遇 conda/libstdc++ 问题可先 conda deactivate 或用 LD_LIBRARY_PATH

   # 终端 2：手眼标定静态 TF：gripper_tcp_link -> camera_color_frame
   ros2 launch tb6_xense_description cam_robot_pose.launch.py
   ```

3. **启动 MoveIt（可选，若要执行轨迹）**
   ```bash
   ros2 launch tb6_xense_moveit_config moveit.launch.py
   ```

4. **启动 GraspNet 桥接节点**
   ```bash
   ros2 launch tb6_xense_grasp grasp_bridge.launch.py
   # 若 graspnet 不在默认路径：
   # ros2 launch tb6_xense_grasp grasp_bridge.launch.py graspnet_baseline:=/path/to/graspnet-baseline graspnet_api:=/path/to/graspnetAPI
   ```

5. **触发一次抓取推理并发布位姿**
   ```bash
   ros2 service call /run_grasp std_srvs/srv/Trigger {}
   ```
   最佳抓取会发布到 `/grasp_pose`（`geometry_msgs/PoseStamped`，默认在 `base_link`）。

6. **用 MoveIt 执行（需自行写小脚本或节点）**
   - 订阅 `/grasp_pose`，得到目标位姿后调用 MoveIt 的 `move_group` 或 `MoveGroupInterface` 规划并执行到该位姿（或先发到轨迹 bridge 的 action）。

## 话题与服务

| 名称 | 类型 | 说明 |
|------|------|------|
| `/camera/...`（可配置） | Image, CameraInfo | 由 RealSense 发布，本节点订阅 |
| `grasp/point_cloud`（可配置） | sensor_msgs/PointCloud2 | RealSense 彩色点云，坐标系为 xacro 中的 `d435i_camera_color_optical_frame`，供 RViz 显示 |
| `/grasp_pose` | geometry_msgs/PoseStamped | 推理得到的最佳抓取位姿（默认 base_link） |
| `/run_grasp` | std_srvs/srv/Trigger | 调用一次即做一次推理并发布 `/grasp_pose` |

## 坐标系与 TF

- **GraspNet 深度相机系**：推理输出的抓取在深度图对应的光学系下。使用 `aligned_depth_to_color` 时，该系与 ROS 的 **`camera_color_optical_frame`** 一致（Z 前、Y 下、X 右）。
- **world 系**：由 **base_link 绕 Z 轴顺时针旋转 90°** 得到（右手系下即 Rz(-π/2)）。launch 会发布静态 TF `base_link` → `world`。
- **target_frame**：可选 `base_link` 或 `world`。为 `world` 时，节点先把抓取变换到 base_link，再按上述旋转发布到 world。

## RViz 中点云显示

节点默认**自动转发** RealSense 驱动发布的点云（需启动相机时加 `pointcloud.enable:=true align_depth.enable:=true`），转发表为 `grasp/point_cloud`，**frame_id 改为 xacro 中的 `d435i_camera_color_optical_frame`**，便于在 RViz 中与机器人模型对齐。若未订阅到 RealSense 点云，可设 `use_realsense_point_cloud: false`，节点会自行从 depth+color 生成点云。在 RViz 中：

1. 添加 **PointCloud2** 显示；
2. **Topic** 选 `grasp/point_cloud`；
3. **Fixed Frame** 选 `base_link`（或任意包含该 link 的 frame）；
4. 点云会与机械臂、相机 link 对齐显示。  
可通过参数 `enable_point_cloud`、`point_cloud_frame`、`point_cloud_topic`、`point_cloud_hz` 关闭或调整。

## 参数

见 `config/grasp_bridge.yaml`：相机话题、`camera_frame`/`target_frame`、点云相关、`checkpoint_path`、`num_point`/`num_view`、碰撞检测与深度范围等。

## 与 demo_realsense 的关系

- `demo_realsense.py` 直接用 pyrealsense2 读相机，并在脚本内用 `--cam_pos`/`--cam_euler_zyx` 转世界系。
- 本节点改为订阅 ROS2 的 Image/CameraInfo，并用 **TF** 查询 `camera_color_optical_frame` → `base_link`，将抓取位姿变换到机械臂基座标系，便于和 MoveIt 一致。
