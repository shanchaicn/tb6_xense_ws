# grasp 包怎么用

## 〇、GraspNet 依赖（启用推理时必装）

在**运行 grasp_bridge 的 Python 环境**（如 conda xenseenv）中安装：

```bash
pip install open3d
# 若用 GraspNet，还需：PyTorch、numpy、scipy，以及 graspnetAPI（pip install -e ~/tc6_xense/lib/graspnetAPI）
```

若出现 `No module named 'open3d'` 或 “GraspNet 加载失败”，即当前环境缺上述依赖；装好后**重启 grasp_bridge** 再调用 `/run_grasp`。

---

## 一、编译

```bash
cd ~/study/tb6_xense_ws
colcon build --packages-select tb6_xense_grasp
source install/setup.bash
```

（仅用标准 ROS 类型，不依赖 tb6_xense_grasp_interfaces。）

---

## 二、一键启动（推荐）

一条命令启动：机器人模型、RealSense、点云、RViz、grasp 桥接节点（可选真机 broadcaster/trajectory_bridge/MoveIt）。

```bash
source install/setup.bash
ros2 launch tb6_xense_grasp grasp_bridge.launch.py
```

- 默认会起：**description**、**RealSense**、**RViz**、**grasp_bridge_node**；**不**起手眼 TF，相机用 URDF 默认的 `d435i_camera_color_optical_frame`。
- 点云在 RViz 里看 **PointCloud2**，Topic 选 **`/grasp/point_cloud`**，Fixed Frame 为 **`base_link`**。

---

## 三、常用场景

### 1. 只要点云，不跑 GraspNet

默认配置里 `enable_graspnet` 可能为 true；若只想看点云，可在 yaml 里改为 `enable_graspnet: false`，或启动时覆盖：

```bash
ros2 launch tb6_xense_grasp grasp_bridge.launch.py --ros-args -p enable_graspnet:=false
```

### 2. 用服务触发一次抓取推理（发布最佳位姿）

先保证已启动 grasp_bridge（且 `enable_graspnet:=true`），再：

```bash
ros2 service call /run_grasp std_srvs/srv/Trigger {}
```

结果会发布到 **`/grasp_pose`**（`geometry_msgs/PoseStamped`）。

### 3. 取「得分最高的 N 个」抓取（用参数 top_k，默认 10）

调用一次 `/run_grasp` 会按参数 **`top_k`** 发布多个位姿：

- **`/grasp_pose`**：最佳一个（PoseStamped）
- **`/grasp_poses`**：得分最高的 top_k 个（PoseArray，RViz 添加 PoseArray 显示该话题）

修改个数：在 `config/grasp_bridge.yaml` 里改 `top_k: 5`，或启动时 `--ros-args -p top_k:=5`。**无需自定义 Action 接口**，仅用标准话题与服务。

### 4. 真机：关节状态 + 运动控制

```bash
ros2 launch tb6_xense_grasp grasp_bridge.launch.py \
  launch_robot_state_broadcaster:=true \
  launch_trajectory_bridge:=true \
  fake:=false
```

### 5. 仿真 + MoveIt 规划

```bash
ros2 launch tb6_xense_grasp grasp_bridge.launch.py launch_moveit:=true fake:=true
```

### 6. GraspNet 路径不在默认位置

```bash
ros2 launch tb6_xense_grasp grasp_bridge.launch.py \
  graspnet_baseline:=/你的路径/graspnet-baseline \
  graspnet_api:=/你的路径/graspnetAPI
```

---

## 四、主要话题 / 服务

| 名称 | 类型 | 说明 |
|------|------|------|
| **`/grasp/point_cloud`** | PointCloud2 | 点云（自建或转发），frame 默认 `d435i_camera_color_optical_frame` |
| **`/grasp_pose`** | PoseStamped | 推理得到的**最佳**抓取位姿（与 pose_array 同 stamp） |
| **`/grasp_poses`** | PoseArray | **top_k** 个抓取位姿（RViz PoseArray 显示） |
| **`/grasp_extras`** | Float32MultiArray | 与 `/grasp_poses` **同序、同 stamp**：`data[i*3:(i+1)*3]` = (score, width, depth)，单位 m |
| **`/run_grasp`** | std_srvs/Trigger | 服务：触发一次推理，上述话题同一 stamp 同时发布，避免错位 |

---

## 五、常用 Launch 参数速查

| 参数 | 默认 | 说明 |
|------|------|------|
| `fake` | false | true：用关节滑块；false：真机需配合 broadcaster + trajectory_bridge |
| `launch_realsense` | true | 是否启动 RealSense |
| `launch_handeye_tf` | false | 是否发布手眼静态 TF（false 时用 URDF 默认相机系） |
| `launch_rviz` | true | 是否启动 RViz |
| `launch_robot_state_broadcaster` | true | 是否启动真机 /joint_states |
| `launch_trajectory_bridge` | true | 是否启动真机 RPC 运动 / record-restore |
| `launch_moveit` | false | 是否启动 MoveIt + MoveIt RViz |

节点参数（相机、GraspNet、点云等）见 **`config/grasp_bridge.yaml`** 和 **`config/PARAMETERS.md`**。
