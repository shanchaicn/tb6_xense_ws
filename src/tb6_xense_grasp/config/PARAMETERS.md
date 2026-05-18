# grasp_bridge 可用参数

## 一、Launch 启动参数（ros2 launch ... 时用）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `fake` | true | true：启动 joint_state_publisher_gui 用滑块驱动关节 |
| `ee_id` | gripper | 末端执行器：gripper / xense_gripper / none |
| `model` | (tb6_xense_description 内 tb6.urdf.xacro) | 机器人 URDF/xacro 路径 |
| `graspnet_baseline` | ~/tc6_xense/lib/graspnet-baseline | graspnet-baseline 根目录 |
| `graspnet_api` | ~/tc6_xense/lib/graspnetAPI | graspnetAPI 根目录 |
| `launch_description` | true | 是否启动 robot_state_publisher |
| `launch_realsense` | true | 是否启动 RealSense |
| `launch_handeye_tf` | true | 是否发布手眼静态 TF（link6→camera_color_frame） |
| `launch_rviz` | true | 是否启动 RViz |
| `rviz_config` | (包内 grasp_bridge.rviz) | RViz 配置文件路径 |
| `launch_robot_state_broadcaster` | false | 是否启动 tb6_xense_robot_state_broadcaster（真机 /joint_states） |
| `launch_trajectory_bridge` | false | 是否启动 tb6_xense_move trajectory_bridge（真机 RPC 运动 / record-restore） |
| `launch_moveit` | false | 是否启动 MoveIt（move_group + MoveIt RViz）；为 true 时由 MoveIt 提供 description/broadcaster/trajectory_bridge 或 fake |

**示例：**
```bash
ros2 launch tb6_xense_grasp grasp_bridge.launch.py fake:=false launch_rviz:=false
ros2 launch tb6_xense_grasp grasp_bridge.launch.py ee_id:=xense_gripper rviz_config:=/path/to/my.rviz
ros2 launch tb6_xense_grasp grasp_bridge.launch.py launch_robot_state_broadcaster:=true fake:=false
ros2 launch tb6_xense_grasp grasp_bridge.launch.py launch_robot_state_broadcaster:=true launch_trajectory_bridge:=true fake:=false
# 启动 MoveIt + MoveIt RViz（规划界面）；会再开一个 RViz 窗口
ros2 launch tb6_xense_grasp grasp_bridge.launch.py launch_moveit:=true fake:=true
ros2 launch tb6_xense_grasp grasp_bridge.launch.py launch_moveit:=true fake:=false
```

---

## 二、grasp_bridge_node 节点参数（在 config/grasp_bridge.yaml 或 --ros-args -p 覆盖）

### 相机话题
| 参数 | 默认值 | 说明 |
|------|--------|------|
| `color_topic` | /camera/d435i_camera/color/image_raw | 彩色图话题 |
| `depth_topic` | /camera/d435i_camera/aligned_depth_to_color/image_raw | 对齐深度图话题 |
| `camera_info_topic` | /camera/d435i_camera/color/camera_info | 相机信息话题 |
| `camera_frame` | camera_color_optical_frame | GraspNet 深度图对应 ROS 坐标系 |
| `target_frame` | world | 抓取位姿发布坐标系：base_link 或 world |

### GraspNet
| 参数 | 默认值 | 说明 |
|------|--------|------|
| `enable_graspnet` | false | 是否启用 GraspNet（false 时仅点云/图像转发） |
| `checkpoint_path` | "" | 模型路径，空则用默认 logs/log_rs/checkpoint.tar |
| `num_point` | 20000 | 点云采样点数 |
| `num_view` | 300 | 视角数 |
| `collision_thresh` | 0.01 | 碰撞阈值 |
| `voxel_size` | 0.01 | 体素大小 |
| `depth_min` | 0.3 | 深度范围下限 (m) |
| `depth_max` | 1.2 | 深度范围上限 (m) |
| `top_k` | 10 | `/run_grasp` 一次推理发布的抓取个数（1–50）；位姿发到 `/grasp_pose`、`/grasp_poses`，同序同 stamp 的 (score,width,depth) 发到 `/grasp_extras`（单话题，避免多话题时序错位） |

### 点云
| 参数 | 默认值 | 说明 |
|------|--------|------|
| `enable_point_cloud` | true | 是否发布点云到 grasp/point_cloud |
| `use_realsense_point_cloud` | false | true：转发驱动点云；false：本节点从 depth+color 自建 |
| `realsense_point_cloud_topic` | /camera/d435i_camera/depth/color/points | 驱动点云话题（use_realsense_point_cloud 时） |
| `point_cloud_frame` | d435i_camera_color_optical_frame | 点云 header.frame_id |
| `point_cloud_in_base_link` | false | true 时将点云变换到 base_link 再发布（需 TF 连通） |
| `point_cloud_topic` | grasp/point_cloud | 发布点云的话题名 |
| `point_cloud_hz` | 2.0 | 点云发布频率（自建或转发节流） |

**覆盖示例：**
```bash
ros2 launch tb6_xense_grasp grasp_bridge.launch.py --ros-args -p enable_graspnet:=true -p point_cloud_hz:=5.0
```

---

## 三、所有频率参数一览

| 包/节点 | 参数 | 默认值 | 配置文件 | 说明 |
|---------|------|--------|----------|------|
| **tb6_xense_grasp** | `point_cloud_hz` | 2.0 | grasp_bridge.yaml | 点云发布频率 (Hz)，自建或转发节流 |
| **tb6_xense_robot_state_broadcaster** | `publish_hz` | 0.0 | robot_state_broadcaster.yaml | /joint_states 发布节流；0=不节流 |
| **tb6_xense_robot_state_broadcaster** | `gripper_poll_hz` | 2.0 | robot_state_broadcaster.yaml | 夹爪状态轮询频率 (Hz) |
| **xense_gripper** | `state_publish_rate` | 30 | xense_gripper_node.yaml | 夹爪状态发布频率 (Hz) |
| **xense_gripper** | `feedback_publish_rate` | 10 | xense_gripper_node.yaml | 夹爪反馈发布频率 (Hz) |
| **realsense2_camera** | `tf_publish_rate` | 0.0 | rs_launch 参数 | 动态 TF 发布频率；0=每帧发布 |

---

## 四、如何查看频率

### 1. 看当前节点参数（配置值）

```bash
# 列出某节点全部参数
ros2 param list /grasp_bridge_node
ros2 param list /tb6_robot_state_broadcaster_node

# 查看具体频率参数
ros2 param get /grasp_bridge_node point_cloud_hz
ros2 param get /tb6_robot_state_broadcaster_node publish_hz
ros2 param get /tb6_robot_state_broadcaster_node gripper_poll_hz
ros2 param get /xense_gripper_node state_publish_rate
```

### 2. 看话题实际发布频率（运行时 Hz）

```bash
# 点云
ros2 topic hz /grasp/point_cloud

# 关节状态（真机用 broadcaster 时）
ros2 topic hz /joint_states

# 相机图像（由 RealSense 驱动决定）
ros2 topic hz /camera/d435i_camera/color/image_raw
ros2 topic hz /camera/d435i_camera/aligned_depth_to_color/image_raw
```

### 3. 配置文件位置（改默认频率）

| 频率参数 | 配置文件路径 |
|----------|--------------|
| point_cloud_hz | `tb6_xense_grasp/config/grasp_bridge.yaml` |
| publish_hz, gripper_poll_hz | `tb6_xense_robot_state_broadcaster/config/robot_state_broadcaster.yaml` |
| state_publish_rate, feedback_publish_rate | `xense_gripper/config/xense_gripper_node.yaml` |
