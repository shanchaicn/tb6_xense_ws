"""
GraspNet 与 ROS2 桥接节点：订阅 RealSense 图像，推理抓取位姿并发布到 base_link 或 world。

坐标系约定：
- GraspNet 输出的抓取位姿在深度相机光学系下。使用 aligned_depth_to_color 时，该系对应 ROS 的
  camera_color_optical_frame（Z 前、Y 下、X 右）。
- target_frame 可选 base_link 或 world。world 由 base_link 绕 Z 轴顺时针旋转 90° 得到
  （右手系下为 Rz(-pi/2)，即 X_base -> -Y_world, Y_base -> X_world, Z 不变）。
"""

import os
import sys
import time
import numpy as np
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from geometry_msgs.msg import PoseStamped, PoseArray
from std_srvs.srv import Trigger
from std_msgs.msg import Header, Float32, Float32MultiArray, MultiArrayLayout, MultiArrayDimension
import rclpy
import struct

# 延迟添加 graspnet 路径，避免未安装时 colcon build 报错
def _ensure_graspnet_path():
    baseline = os.environ.get('GRASPNET_BASELINE') or os.path.join(
        os.path.expanduser('~'), 'tc6_xense', 'lib', 'graspnet-baseline'
    )
    api = os.environ.get('GRASPNET_API') or os.path.join(
        os.path.expanduser('~'), 'tc6_xense', 'lib', 'graspnetAPI'
    )
    for p in [api, baseline]:
        if p not in sys.path and os.path.isdir(p):
            sys.path.insert(0, p)
    # graspnet 内部从 models, dataset, utils 导入
    for sub in ['models', 'dataset', 'utils']:
        d = os.path.join(baseline, sub)
        if d not in sys.path and os.path.isdir(d):
            sys.path.insert(0, d)


class GraspBridgeNode(Node):
    def __init__(self):
        super().__init__('grasp_bridge_node')
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        # 与 GraspNet 深度图对应的 ROS 坐标系，须与 URDF 中相机 optical_frame 一致（如 d435i_camera_color_optical_frame）
        self.declare_parameter('camera_frame', 'camera_color_optical_frame')
        # base_link 或 world（world = base_link 绕 Z 顺时针 90°）
        self.declare_parameter('target_frame', 'world')
        self.declare_parameter('enable_graspnet', False)
        self.declare_parameter('checkpoint_path', '')
        self.declare_parameter('num_point', 20000)
        self.declare_parameter('num_view', 300)
        self.declare_parameter('collision_thresh', 0.01)
        self.declare_parameter('voxel_size', 0.01)
        self.declare_parameter('depth_scale', 0.5)
        self.declare_parameter('depth_min', 0.3)
        self.declare_parameter('depth_max', 1.2)
        # 点云：优先自动转发 RealSense 驱动的点云（需 launch 时 pointcloud.enable:=true），否则自建
        self.declare_parameter('enable_point_cloud', True)
        self.declare_parameter('use_realsense_point_cloud', True)
        self.declare_parameter('realsense_point_cloud_topic', '/camera/camera/depth/color/points')
        self.declare_parameter('point_cloud_frame', 'camera_color_optical_frame')
        self.declare_parameter('point_cloud_in_base_link', False)
        self.declare_parameter('point_cloud_topic', 'grasp/point_cloud')
        self.declare_parameter('point_cloud_hz', 10.0)
        self.declare_parameter('top_k', 10)
        # 夹爪柔性抓取
        self.declare_parameter('enable_soft_grasp', False)
        self.declare_parameter('gripper_mac', 'b6cb8bcf418c')
        self.declare_parameter('sensor_a_serial', 'OG000709')
        self.declare_parameter('sensor_b_serial', 'OG000716')
        self.declare_parameter('sensor_a_ip', '192.168.66.2')
        self.declare_parameter('sensor_b_ip', '192.168.66.2')
        self.declare_parameter('grip_force_limit', 35.0)
        self.declare_parameter('gripper_fmax', 15.0)
        self.declare_parameter('f_contact', 0.1)
        self.declare_parameter('f_soft_max', 1.0)
        self.declare_parameter('f_hard_max', 5.0)

        self._color = None
        self._depth = None
        self._camera_info = None
        self._net = None
        self._graspnet_ready = False
        self._last_pc_forward_time = 0.0

        qos_sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=2)
        # RealSense 点云默认用 DEFAULT（RELIABLE），需一致才能收到
        qos_pointcloud = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self._sub_color = self.create_subscription(
            Image, self.get_parameter('color_topic').value, self._cb_color, qos_sensor
        )
        self._sub_depth = self.create_subscription(
            Image, self.get_parameter('depth_topic').value, self._cb_depth, qos_sensor
        )
        self._sub_info = self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value, self._cb_camera_info, 2
        )
        self._pub_pose = self.create_publisher(PoseStamped, 'grasp_pose', 2)
        self._pub_poses = self.create_publisher(PoseArray, 'grasp_poses', 2)
        self._pub_extras = self.create_publisher(Float32MultiArray, 'grasp_extras', 2)
        self._pub_goal_poses = self.create_publisher(PoseArray, 'goal_poses', 2)
        self._pub_goal = self.create_publisher(PoseStamped, 'goal_pose', 2)
        self._pub_approach_depth = self.create_publisher(Float32, 'grasp_approach_depth', 2)
        self._srv_trigger = self.create_service(Trigger, 'run_grasp', self._cb_run_grasp)
        self._reentrant_cb_group = ReentrantCallbackGroup()
        self._srv_confirm = self.create_service(
            Trigger, 'confirm_grasp', self._cb_confirm_grasp,
            callback_group=self._reentrant_cb_group)
        self._movel_client = self.create_client(
            Trigger, 'execute_movel',
            callback_group=self._reentrant_cb_group)
        self._pending_goal = None
        self._pending_depth = 0.0

        # 柔性抓取控制器（延迟到 /soft_grasp 调用时才连接传感器和夹爪）
        self._soft_grasp_ctrl = None
        self._soft_grasp_enabled = self.get_parameter('enable_soft_grasp').value
        if self._soft_grasp_enabled:
            self.get_logger().info('[soft_grasp] 已启用，传感器将在首次调用 /soft_grasp 时初始化')

        self._srv_soft_grasp = self.create_service(
            Trigger, 'soft_grasp', self._cb_soft_grasp,
            callback_group=self._reentrant_cb_group)
        self._srv_release = self.create_service(
            Trigger, 'release_grasp', self._cb_release_grasp,
            callback_group=self._reentrant_cb_group)

        if self.get_parameter('enable_point_cloud').value:
            self._pub_cloud = self.create_publisher(
                PointCloud2, self.get_parameter('point_cloud_topic').value,
                QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=2),
            )
            if self.get_parameter('use_realsense_point_cloud').value:
                self._sub_realsense_cloud = self.create_subscription(
                    PointCloud2,
                    self.get_parameter('realsense_point_cloud_topic').value,
                    self._cb_realsense_point_cloud,
                    qos_pointcloud,
                )
                self._point_cloud_timer = None
            else:
                self._sub_realsense_cloud = None
                hz = self.get_parameter('point_cloud_hz').value
                self._point_cloud_timer = self.create_timer(1.0 / hz if hz > 0 else 0.1, self._cb_publish_point_cloud)
        else:
            self._pub_cloud = None
            self._sub_realsense_cloud = None
            self._point_cloud_timer = None

        self._tf_buffer = None
        self._tf_listener = None
        try:
            from tf2_ros import Buffer, TransformListener
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
        except Exception as e:
            self.get_logger().warn('TF2 未可用，抓取将发布在相机坐标系: %s' % e)

        self.get_logger().info(
            'grasp_bridge_node 已启动。订阅 %s / %s / %s；%s'
            % (self.get_parameter('color_topic').value,
               self.get_parameter('depth_topic').value,
               self.get_parameter('camera_info_topic').value,
               '服务 /run_grasp 触发推理，结果发布到 /grasp_pose' if self.get_parameter('enable_graspnet').value else 'GraspNet 未启用，仅点云/图像转发')
        )
        if self._pub_cloud is not None:
            if self._sub_realsense_cloud is not None:
                self.get_logger().info(
                    '点云：自动转发 RealSense 话题 %s -> %s，坐标系 %s（xacro），RViz 添加 PointCloud2 显示'
                    % (self.get_parameter('realsense_point_cloud_topic').value,
                       self.get_parameter('point_cloud_topic').value,
                       self.get_parameter('point_cloud_frame').value)
                )
            else:
                self.get_logger().info(
                    '点云发布到 %s，坐标系 %s（xacro 中 D435i 光学系），可在 RViz 添加 PointCloud2 显示'
                    % (self.get_parameter('point_cloud_topic').value, self.get_parameter('point_cloud_frame').value)
                )

    def _cb_color(self, msg):
        self._color = msg

    def _cb_depth(self, msg):
        self._depth = msg

    def _cb_camera_info(self, msg):
        self._camera_info = msg

    def _cb_realsense_point_cloud(self, msg):
        """转发 RealSense 驱动的点云，按 point_cloud_hz 节流，避免 RViz Message Filter 队列满。"""
        if self._pub_cloud is None:
            return
        hz = self.get_parameter('point_cloud_hz').value
        if hz > 0:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self._last_pc_forward_time < (1.0 / hz):
                return
            self._last_pc_forward_time = now
        out = PointCloud2()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.get_parameter('point_cloud_frame').value
        out.height = msg.height
        out.width = msg.width
        out.is_dense = msg.is_dense
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = msg.row_step
        out.fields = msg.fields
        out.data = msg.data
        self._pub_cloud.publish(out)

    def _cb_publish_point_cloud(self):
        """用当前 depth/color/camera_info 生成点云并发布，frame_id 为 xacro 中的相机光学系。"""
        if self._pub_cloud is None or self._depth is None or self._color is None or self._camera_info is None:
            return
        try:
            from cv_bridge import CvBridge
            from sensor_msgs_py import point_cloud2 as pc2
        except ImportError:
            return
        bridge = CvBridge()
        w = self._camera_info.width
        h = self._camera_info.height
        fx = float(self._camera_info.k[0])
        fy = float(self._camera_info.k[4])
        cx = float(self._camera_info.k[2])
        cy = float(self._camera_info.k[5])
        scale = 1000.0  # RealSense 深度 mm -> m
        depth_min = self.get_parameter('depth_min').value
        depth_max = self.get_parameter('depth_max').value

        try:
            depth_np = bridge.imgmsg_to_cv2(self._depth, desired_encoding='passthrough')
            color_np = bridge.imgmsg_to_cv2(self._color, desired_encoding='passthrough')
        except Exception:
            return
        if depth_np.ndim != 2:
            return
        depth_f = depth_np.astype(np.float32)
        valid = (depth_f > depth_min * scale) & (depth_f < depth_max * scale) & (depth_f > 1e-3)
        u = np.arange(w)
        v = np.arange(h)
        uu, vv = np.meshgrid(u, v)
        z = np.where(valid, depth_f / scale, np.nan)
        x = np.where(valid, (uu - cx) * z / fx, np.nan)
        y = np.where(valid, (vv - cy) * z / fy, np.nan)
        mask = valid.flatten()
        x_flat = x.flatten()
        y_flat = y.flatten()
        z_flat = z.flatten()
        if color_np.ndim == 3 and color_np.shape[2] >= 3:
            if color_np.dtype == np.uint8:
                r = color_np[:, :, 0].flatten()
                g = color_np[:, :, 1].flatten()
                b = color_np[:, :, 2].flatten()
            else:
                r = (np.clip(color_np[:, :, 0], 0, 1) * 255).astype(np.uint8).flatten()
                g = (np.clip(color_np[:, :, 1], 0, 1) * 255).astype(np.uint8).flatten()
                b = (np.clip(color_np[:, :, 2], 0, 1) * 255).astype(np.uint8).flatten()
        else:
            r = np.zeros_like(x_flat, dtype=np.uint8)
            g = r.copy()
            b = r.copy()
        x_flat = x_flat[mask]
        y_flat = y_flat[mask]
        z_flat = z_flat[mask]
        r = r[mask]
        g = g[mask]
        b = b[mask]
        # 无有效点则不发布，避免 nan 与 RViz 队列满
        if len(x_flat) == 0:
            return
        # 去掉可能的 nan/inf，避免 numpy 警告和显示异常
        valid_pt = np.isfinite(x_flat) & np.isfinite(y_flat) & np.isfinite(z_flat)
        if not np.any(valid_pt):
            return
        x_flat = x_flat[valid_pt].astype(np.float32)
        y_flat = y_flat[valid_pt].astype(np.float32)
        z_flat = z_flat[valid_pt].astype(np.float32)
        r = r[valid_pt]
        g = g[valid_pt]
        b = b[valid_pt]
        # 可做步长降采样以减轻 RViz 负担
        step = max(1, int(np.sqrt(len(x_flat) / 100000)))
        if step > 1:
            x_flat = x_flat[::step]
            y_flat = y_flat[::step]
            z_flat = z_flat[::step]
            r = r[::step]
            g = g[::step]
            b = b[::step]
        # RViz 中 rgb 常按 rgba 打包： (a<<24)|(r<<16)|(g<<8)|b，再按 float32 解释
        rgb_packed = (np.uint32(255) << 24) | (np.array(r, dtype=np.uint32) << 16) | (np.array(g, dtype=np.uint32) << 8) | np.array(b, dtype=np.uint32)
        rgb_float = rgb_packed.view(np.float32)
        x_out, y_out, z_out = x_flat, y_flat, z_flat
        header = Header()
        header.stamp = self._depth.header.stamp
        frame_id = self.get_parameter('point_cloud_frame').value
        if self.get_parameter('point_cloud_in_base_link').value and self._tf_buffer is not None:
            try:
                t = self._tf_buffer.lookup_transform(
                    'base_link', frame_id,
                    rclpy.time.Time(),
                    rclpy.duration.Duration(seconds=0.2),
                )
                qx, qy, qz, qw = t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w
                tx, ty, tz = t.transform.translation.x, t.transform.translation.y, t.transform.translation.z
                # 四元数转旋转矩阵
                R = np.array([
                    [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
                    [2*(qx*qy + qz*qw), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qx*qw)],
                    [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx**2 + qy**2)],
                ], dtype=np.float32)
                p_cam = np.column_stack([x_flat, y_flat, z_flat])
                p_base = (R @ p_cam.T).T + np.array([tx, ty, tz], dtype=np.float32)
                x_out, y_out, z_out = p_base[:, 0], p_base[:, 1], p_base[:, 2]
                frame_id = 'base_link'
            except Exception as e:
                self.get_logger().warn('点云变换到 base_link 失败，使用原坐标系: %s' % e)
        points = np.column_stack([x_out, y_out, z_out, rgb_float]).astype(np.float32)
        header.frame_id = frame_id
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg = pc2.create_cloud(header, fields, points)
        self._pub_cloud.publish(msg)

    def _load_net(self):
        if not self.get_parameter('enable_graspnet').value:
            return False
        if self._graspnet_ready:
            return self._net is not None
        _ensure_graspnet_path()
        try:
            if not hasattr(np, 'float'):
                np.float = np.float64
            from graspnetAPI import GraspGroup
            import torch
            from graspnet import GraspNet, pred_decode
            from utils.data_utils import CameraInfo as GNCameraInfo, create_point_cloud_from_depth_image
            from utils.collision_detector import ModelFreeCollisionDetector
        except ImportError as e:
            self.get_logger().error('无法导入 GraspNet 依赖，请设置 GRASPNET_BASELINE/GRASPNET_API 或 launch 中的路径: %s' % e)
            return False

        ckpt = self.get_parameter('checkpoint_path').value
        if not ckpt or not os.path.isfile(ckpt):
            default = os.path.join(
                os.path.expanduser('~'), 'tc6_xense', 'lib', 'graspnet-baseline',
                'logs', 'log_rs', 'checkpoint.tar'
            )
            if os.path.isfile(default):
                ckpt = default
            else:
                self.get_logger().error('未找到 checkpoint，请设置 checkpoint_path 或放置 logs/log_rs/checkpoint.tar')
                return False

        try:
            net = GraspNet(
                input_feature_dim=0, num_view=self.get_parameter('num_view').value,
                num_angle=12, num_depth=4, cylinder_radius=0.05, hmin=-0.02,
                hmax_list=[0.01, 0.02, 0.03, 0.04], is_training=False
            )
            device = torch.device('cuda:0' if torch.cuda.is_available() else 'cpu')
            net.to(device)
            state = torch.load(ckpt, map_location=device)
            net.load_state_dict(state['model_state_dict'])
            net.eval()
        except Exception as e:
            self.get_logger().error('加载模型失败: %s' % e)
            return False

        self._GraspGroup = GraspGroup
        self._GNCameraInfo = GNCameraInfo
        self._create_point_cloud_from_depth_image = create_point_cloud_from_depth_image
        self._ModelFreeCollisionDetector = ModelFreeCollisionDetector
        self._pred_decode = pred_decode
        self._net = net
        self._device = device
        self._graspnet_ready = True
        self.get_logger().info('GraspNet 模型已加载: %s' % ckpt)
        return True

    def _cb_run_grasp(self, request, response):
        if not self.get_parameter('enable_graspnet').value:
            response.success = False
            response.message = 'GraspNet 未启用（enable_graspnet:=true 后生效）'
            return response
        if self._color is None or self._depth is None or self._camera_info is None:
            response.success = False
            response.message = '尚未收到相机数据'
            return response
        if not self._load_net():
            response.success = False
            response.message = 'GraspNet 加载失败'
            return response

        try:
            top_k = max(1, min(50, int(self.get_parameter('top_k').value)))
            result = self._run_inference_top_k(top_k)
            if result is None:
                response.success = False
                response.message = '未检测到有效抓取'
                return response
            best_pose, pose_array, scores, widths, depths = result
            stamp = pose_array.header.stamp
            frame_id = pose_array.header.frame_id
            n = len(scores)

            # ① 发布原始 top_k 个 grasp_poses + extras
            best_pose.header.stamp = stamp
            self._pub_pose.publish(best_pose)
            self._pub_poses.publish(pose_array)
            extras = Float32MultiArray()
            extras.layout = MultiArrayLayout(
                dim=[
                    MultiArrayDimension(label='grasp', size=n, stride=3),
                    MultiArrayDimension(label='field', size=3, stride=1),
                ],
                data_offset=0,
            )
            extras.data = []
            for i in range(n):
                extras.data.extend([float(scores[i]), float(widths[i]), float(depths[i])])
            self._pub_extras.publish(extras)

            GREEN = '\033[32m'
            YELLOW = '\033[33m'
            RED = '\033[31m'
            RESET = '\033[0m'

            lines = [f'{GREEN}[grasp_bridge] top_k={n} grasps (frame={frame_id}):{RESET}']
            for i in range(n):
                p = pose_array.poses[i].position
                q = pose_array.poses[i].orientation
                lines.append(
                    f'{GREEN}  #{i}: '
                    f'score={scores[i]:.4f}, width={widths[i]:.4f}, depth={depths[i]:.4f} | '
                    f'pos=({p.x:.4f}, {p.y:.4f}, {p.z:.4f}) | '
                    f'quat=({q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f}){RESET}'
                )
            self.get_logger().info('\n'.join(lines))

            # ② 过滤：只保留 z > 0.6m 的 poses → 发布到 /goal_poses
            MIN_Z = 0.5
            valid_idx = [i for i in range(n) if pose_array.poses[i].position.z > MIN_Z]
            if not valid_idx:
                self.get_logger().warn(f'{RED}所有 {n} 个抓取的 z 均 <= {MIN_Z}m，无法生成 goal_pose{RESET}')
                response.success = False
                response.message = '所有 %d 个抓取 z <= %.2fm，无有效 goal' % (n, MIN_Z)
                return response

            goal_poses = PoseArray()
            goal_poses.header.stamp = self.get_clock().now().to_msg()
            goal_poses.header.frame_id = frame_id
            goal_poses.poses = [pose_array.poses[i] for i in valid_idx]
            valid_scores = [scores[i] for i in valid_idx]
            valid_depths = [depths[i] for i in valid_idx]
            self._pub_goal_poses.publish(goal_poses)

            m = len(valid_idx)
            lines2 = [f'{YELLOW}[goal_poses] 过滤后 z>{MIN_Z}m 的有效抓取 {m}/{n} 个:{RESET}']
            for j, i in enumerate(valid_idx):
                p = pose_array.poses[i].position
                lines2.append(
                    f'{YELLOW}  #{j}(原#{i}): score={scores[i]:.4f} | '
                    f'pos=({p.x:.4f}, {p.y:.4f}, {p.z:.4f}){RESET}'
                )
            self.get_logger().info('\n'.join(lines2))

            # ③ 融合成一个 goal_pose：score 加权平均位置 + 固定四元数
            goal, avg_depth = self._synthesize_goal(goal_poses, valid_scores, valid_depths)
            depth_scale = self.get_parameter('depth_scale').value
            avg_depth = avg_depth * depth_scale
            self._pending_goal = goal
            self._pending_depth = avg_depth
            self._pub_goal.publish(goal)
            depth_msg = Float32()
            depth_msg.data = float(avg_depth)
            self._pub_approach_depth.publish(depth_msg)
            gp = goal.pose.position
            gq = goal.pose.orientation
            self.get_logger().info(
                f'{YELLOW}[goal_pose] 融合 {m} 个有效抓取 → goal_pose (frame={frame_id}):\n'
                f'  pos=({gp.x:.4f}, {gp.y:.4f}, {gp.z:.4f}) | '
                f'quat=({gq.x:.4f}, {gq.y:.4f}, {gq.z:.4f}, {gq.w:.4f})\n'
                f'  approach_depth={avg_depth:.4f}m  预抓取高度={gp.z + avg_depth:.4f}m\n'
                f'  请确认后调用: ros2 service call /confirm_grasp std_srvs/srv/Trigger {{}}{RESET}'
            )

            response.success = True
            response.message = (
                '推理 %d 个，过滤 z>%.1fm 得 %d 个 → /goal_poses；融合 → /goal_pose '
                '(x=%.4f y=%.4f z=%.4f depth=%.4f)。调用 /confirm_grasp 确认'
                % (n, MIN_Z, m, gp.x, gp.y, gp.z, avg_depth)
            )
        except Exception as e:
            self.get_logger().error('推理异常: %s' % e)
            response.success = False
            response.message = str(e)
        return response

    def _synthesize_goal(self, filtered_poses, filtered_scores, filtered_depths=None):
        """将过滤后的 poses 按 score 加权平均位置；Z 轴强制朝地面，Y 轴取加权平均闭合方向的水平投影。
        返回 (goal_pose, avg_depth)。"""
        from scipy.spatial.transform import Rotation as Rot

        n = len(filtered_poses.poses)
        s = np.array(filtered_scores, dtype=np.float64)
        w = s / s.sum() if s.sum() > 0 else np.ones(n) / n

        avg_depth = 0.0
        if filtered_depths is not None and len(filtered_depths) > 0:
            # 修改为取深度的最大值，而不是加权平均值
            avg_depth = float(np.max(filtered_depths))

        xs = np.array([filtered_poses.poses[i].position.x for i in range(n)])
        ys = np.array([filtered_poses.poses[i].position.y for i in range(n)])
        zs = np.array([filtered_poses.poses[i].position.z for i in range(n)])

        # 提取每个 grasp 在 world 下旋转矩阵的 Y 轴（GraspNet 闭合方向）
        y_axes = np.zeros((n, 3))
        for i in range(n):
            q = filtered_poses.poses[i].orientation
            rot = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            y_axes[i] = rot[:, 1]

        y_avg = np.average(y_axes, axis=0, weights=w)

        # Z 轴强制朝地面（-Z_world），即 approach 方向垂直向下
        z_goal = np.array([0.0, 0.0, -1.0])

        # Gram-Schmidt 正交化：X = Y_avg × Z → Y = Z × X，保证右手系
        x_goal = np.cross(y_avg, z_goal)
        x_norm = np.linalg.norm(x_goal)
        if x_norm < 1e-6:
            x_goal = np.array([1.0, 0.0, 0.0])
        else:
            x_goal /= x_norm
        y_goal = np.cross(z_goal, x_goal)
        y_goal /= np.linalg.norm(y_goal)

        rot_matrix = np.column_stack([x_goal, y_goal, z_goal])
        quat = Rot.from_matrix(rot_matrix).as_quat()  # [x, y, z, w]

        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = filtered_poses.header.frame_id
        goal.pose.position.x = float(np.dot(w, xs))
        goal.pose.position.y = float(np.dot(w, ys))
        goal.pose.position.z = float(np.dot(w, zs))
        goal.pose.orientation.x = float(quat[0])
        goal.pose.orientation.y = float(quat[1])
        goal.pose.orientation.z = float(quat[2])
        goal.pose.orientation.w = float(quat[3])
        return goal, avg_depth

    def _cb_confirm_grasp(self, request, response):
        """确认 goal_pose 并调用 trajectory_bridge 的 /execute_movel 服务执行 MoveL。"""
        GREEN = '\033[32m'
        RED = '\033[31m'
        RESET = '\033[0m'

        if self._pending_goal is None:
            response.success = False
            response.message = '无待确认的 goal_pose，请先调用 /run_grasp'
            return response

        gp = self._pending_goal.pose.position
        gq = self._pending_goal.pose.orientation
        self.get_logger().info(
            f'{GREEN}[confirm_grasp] 确认 goal_pose: '
            f'pos=({gp.x:.4f},{gp.y:.4f},{gp.z:.4f}) '
            f'quat=({gq.x:.4f},{gq.y:.4f},{gq.z:.4f},{gq.w:.4f}) '
            f'frame={self._pending_goal.header.frame_id}{RESET}')

        if not self._movel_client.wait_for_service(timeout_sec=3.0):
            response.success = False
            response.message = '/execute_movel 服务不可用，请确认 trajectory_bridge 已启动'
            self.get_logger().error(f'{RED}[confirm_grasp] {response.message}{RESET}')
            return response

        future = self._movel_client.call_async(Trigger.Request())
        timeout = 60.0
        t0 = time.monotonic()
        while rclpy.ok() and not future.done():
            if time.monotonic() - t0 > timeout:
                break
            time.sleep(0.05)

        if not future.done() or future.result() is None:
            response.success = False
            response.message = '/execute_movel 调用超时'
            self.get_logger().error(f'{RED}[confirm_grasp] {response.message}{RESET}')
        elif future.result().success:
            movel_msg = future.result().message
            self.get_logger().info(f'{GREEN}[confirm_grasp] MoveL 成功: {movel_msg}{RESET}')
            response.success = True
            response.message = movel_msg
            self._pending_goal = None
        else:
            response.success = False
            response.message = future.result().message
            self.get_logger().error(f'{RED}[confirm_grasp] MoveL 失败: {response.message}{RESET}')

        return response

    def _ensure_soft_grasp_ctrl(self):
        """确保 SoftGraspController 已初始化并连接。"""
        if not self._soft_grasp_enabled:
            return False
            
        # 如果已经存在，直接返回 True（复用之前的连接）
        if self._soft_grasp_ctrl is not None:
            # 每次调用时重新启动一下显示窗口
            if hasattr(self._soft_grasp_ctrl, '_display') and self._soft_grasp_ctrl._display is not None:
                if self._soft_grasp_ctrl._display.stopped or self._soft_grasp_ctrl._display._thread is None:
                    from xense_gripper.sensor_display import SensorDisplay
                    self._soft_grasp_ctrl._display = SensorDisplay(
                        self._soft_grasp_ctrl._sensor_a, self._soft_grasp_ctrl._sensor_b,
                        slip_det_a=self._soft_grasp_ctrl._slip_det_a, slip_det_b=self._soft_grasp_ctrl._slip_det_b,
                    )
                self._soft_grasp_ctrl._display.start()
                
            # 关键修复：柔性夹取和“张开/闭合”按钮（xense_gripper_node）会争抢夹爪的控制权。
            # 如果夹爪被其他节点操作过，soft_grasp_ctrl 内部的 gripper 实例可能会断开或状态异常。
            # 所以每次调用柔性抓取前，我们强制让 soft_grasp_ctrl 重新连接一下夹爪硬件。
            try:
                from xensegripper import XenseGripper
                if self._soft_grasp_ctrl._gripper is None:
                    self._soft_grasp_ctrl._gripper = XenseGripper.create(mac_addr=self._soft_grasp_ctrl._gripper_mac)
                else:
                    # 尝试读取一下状态，如果报错说明连接断了，重新创建
                    try:
                        self._soft_grasp_ctrl._gripper.get_gripper_status()
                    except Exception:
                        self._soft_grasp_ctrl._gripper = XenseGripper.create(mac_addr=self._soft_grasp_ctrl._gripper_mac)
            except Exception as e:
                self.get_logger().warn(f'重连夹爪失败: {e}')
                
            return True
            
        from xense_gripper.soft_grasp_controller import SoftGraspController, GraspConfig
        cfg = GraspConfig(
            grip_force_limit=self.get_parameter('grip_force_limit').value,
            gripper_fmax=self.get_parameter('gripper_fmax').value,
            f_contact=self.get_parameter('f_contact').value,
            f_soft_max=self.get_parameter('f_soft_max').value,
            f_hard_max=self.get_parameter('f_hard_max').value,
        )
        self._soft_grasp_ctrl = SoftGraspController(
            gripper_mac=self.get_parameter('gripper_mac').value,
            sensor_a_serial=self.get_parameter('sensor_a_serial').value,
            sensor_b_serial=self.get_parameter('sensor_b_serial').value,
            sensor_a_ip=self.get_parameter('sensor_a_ip').value,
            sensor_b_ip=self.get_parameter('sensor_b_ip').value,
            config=cfg,
            show_display=True,
        )
        self._soft_grasp_ctrl.connect()
        self.get_logger().info('[soft_grasp] SoftGraspController 已连接')
        return True

    def _cb_soft_grasp(self, request, response):
        """执行三阶段柔性抓取（需 enable_soft_grasp=true）。"""
        del request
        GREEN = '\033[32m'
        RED = '\033[31m'
        RESET = '\033[0m'

        try:
            ready = self._ensure_soft_grasp_ctrl()
        except Exception as e:
            response.success = False
            response.message = f'传感器/夹爪初始化失败: {e}'
            self.get_logger().error(f'{RED}[soft_grasp] {response.message}{RESET}')
            self._soft_grasp_ctrl = None
            return response

        if not ready:
            response.success = False
            response.message = 'soft_grasp 未启用（enable_soft_grasp=false）'
            return response

        self.get_logger().info(f'{GREEN}[soft_grasp] 开始柔性抓取 ...{RESET}')
        try:
            grasp_result = self._soft_grasp_ctrl.grasp(timeout=30.0)
            if grasp_result.success:
                response.success = True
                response.message = (
                    f'抓取成功 (k={grasp_result.stiffness:.4f}, '
                    f'{grasp_result.hardness}), 调用 /release_grasp 松开')
                self.get_logger().info(
                    f'{GREEN}[soft_grasp] 成功, '
                    f'stiffness={grasp_result.stiffness:.4f}, '
                    f'{grasp_result.hardness}{RESET}')
            else:
                response.success = False
                response.message = f'抓取失败: {grasp_result.error}'
                self.get_logger().error(f'{RED}[soft_grasp] {response.message}{RESET}')
        except Exception as e:
            response.success = False
            response.message = f'抓取异常: {e}'
            self.get_logger().error(f'{RED}[soft_grasp] {response.message}{RESET}')

        return response

    def _cb_release_grasp(self, request, response):
        """松开夹爪，停止力控保持。"""
        del request
        GREEN = '\033[32m'
        RED = '\033[31m'
        RESET = '\033[0m'

        if self._soft_grasp_ctrl is None:
            response.success = False
            response.message = 'soft_grasp 未启用（enable_soft_grasp=false）'
            return response

        if not self._soft_grasp_ctrl.is_holding:
            response.success = False
            response.message = '夹爪当前未在保持状态'
            return response

        try:
            self._soft_grasp_ctrl.release(timeout=5.0)
            # 松开后关闭显示窗口
            if hasattr(self._soft_grasp_ctrl, '_display') and self._soft_grasp_ctrl._display is not None:
                self._soft_grasp_ctrl._display.stop()
            response.success = True
            response.message = '夹爪已松开'
            self.get_logger().info(f'{GREEN}[release_grasp] 已松开{RESET}')
        except Exception as e:
            response.success = False
            response.message = f'松开失败: {e}'
            self.get_logger().error(f'{RED}[release_grasp] {response.message}{RESET}')

        return response

    def _run_inference_gg(self):
        """运行 GraspNet 推理，返回 (gg, cam_frame, target) 或 (None, None, None)。"""
        import torch
        from cv_bridge import CvBridge
        bridge = CvBridge()
        w = self._camera_info.width
        h = self._camera_info.height
        fx, fy = self._camera_info.k[0], self._camera_info.k[4]
        cx, cy = self._camera_info.k[2], self._camera_info.k[5]
        depth_min = self.get_parameter('depth_min').value
        depth_max = self.get_parameter('depth_max').value
        scale = 1000.0
        camera = self._GNCameraInfo(w, h, fx, fy, cx, cy, scale)

        color_np = bridge.imgmsg_to_cv2(self._color, desired_encoding='passthrough')
        if color_np.ndim != 3 or color_np.shape[2] != 3:
            return None, None, None
        color_np = color_np.astype(np.float32) / 255.0
        depth_np = bridge.imgmsg_to_cv2(self._depth, desired_encoding='passthrough')
        if depth_np.dtype != np.uint16:
            depth_np = depth_np.astype(np.uint16)
        depth_raw = depth_np.astype(np.float32)
        workspace_mask = ((depth_raw > depth_min * scale) & (depth_raw < depth_max * scale)).astype(np.uint8) * 255

        cloud = self._create_point_cloud_from_depth_image(depth_raw, camera, organized=True)
        mask = (workspace_mask != 0) & (depth_raw > 0)
        cloud_masked = cloud[mask]
        color_masked = color_np[mask]
        num_point = self.get_parameter('num_point').value
        if len(cloud_masked) < 100:
            return None, None, None
        if len(cloud_masked) >= num_point:
            idxs = np.random.choice(len(cloud_masked), num_point, replace=False)
        else:
            idxs1 = np.arange(len(cloud_masked))
            idxs2 = np.random.choice(len(cloud_masked), num_point - len(cloud_masked), replace=True)
            idxs = np.concatenate([idxs1, idxs2], axis=0)
        cloud_sampled = cloud_masked[idxs]
        color_sampled = color_masked[idxs]

        end_points = {
            'point_clouds': torch.from_numpy(cloud_sampled[np.newaxis].astype(np.float32)).to(self._device),
            'cloud_colors': color_sampled,
        }
        with torch.no_grad():
            end_points = self._net(end_points)
            grasp_preds = self._pred_decode(end_points)
        gg = self._GraspGroup(grasp_preds[0].detach().cpu().numpy())
        if len(gg) == 0:
            return None, None, None
        gg.nms()
        gg.sort_by_score()
        if self.get_parameter('collision_thresh').value > 0:
            mfcdetector = self._ModelFreeCollisionDetector(
                cloud_masked.astype(np.float32), voxel_size=self.get_parameter('voxel_size').value
            )
            collision_mask = mfcdetector.detect(gg, approach_dist=0.05, collision_thresh=self.get_parameter('collision_thresh').value)
            gg = gg[~collision_mask]
        if len(gg) == 0:
            return None, None, None
        cam_frame = self.get_parameter('camera_frame').value
        target = self.get_parameter('target_frame').value
        return gg, cam_frame, target

    def _grasp_to_pose_stamped(self, g, cam_frame, target):
        """将单个 grasp g 转为 target 坐标系下的 PoseStamped。"""
        from scipy.spatial.transform import Rotation as R
        t_cam = g.translation
        R_cam = g.rotation_matrix
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        if target == cam_frame:
            pose_msg.header.frame_id = cam_frame
            pose_msg.pose.position.x = float(t_cam[0])
            pose_msg.pose.position.y = float(t_cam[1])
            pose_msg.pose.position.z = float(t_cam[2])
            q = R.from_matrix(R_cam).as_quat()
            pose_msg.pose.orientation.x, pose_msg.pose.orientation.y = q[0], q[1]
            pose_msg.pose.orientation.z, pose_msg.pose.orientation.w = q[2], q[3]
            return pose_msg
        if self._tf_buffer is not None:
            try:
                import tf2_geometry_msgs
                t = self._tf_buffer.lookup_transform(
                    target, cam_frame, rclpy.time.Time(), rclpy.duration.Duration(seconds=1)
                )
                p_cam = PoseStamped()
                p_cam.header.frame_id = cam_frame
                p_cam.pose.position.x, p_cam.pose.position.y, p_cam.pose.position.z = float(t_cam[0]), float(t_cam[1]), float(t_cam[2])
                q = R.from_matrix(R_cam).as_quat()
                p_cam.pose.orientation.x, p_cam.pose.orientation.y = q[0], q[1]
                p_cam.pose.orientation.z, p_cam.pose.orientation.w = q[2], q[3]
                pose_msg = tf2_geometry_msgs.do_transform_pose_stamped(p_cam, t)
                pose_msg.header.stamp = self.get_clock().now().to_msg()
                pose_msg.header.frame_id = target
                return pose_msg
            except Exception as e:
                self.get_logger().warn('TF 变换失败，使用相机系: %s' % e)
        pose_msg.header.frame_id = cam_frame
        pose_msg.pose.position.x, pose_msg.pose.position.y, pose_msg.pose.position.z = float(t_cam[0]), float(t_cam[1]), float(t_cam[2])
        q = R.from_matrix(R_cam).as_quat()
        pose_msg.pose.orientation.x, pose_msg.pose.orientation.y = q[0], q[1]
        pose_msg.pose.orientation.z, pose_msg.pose.orientation.w = q[2], q[3]
        return pose_msg

    def _run_inference_top_k(self, top_k):
        """返回得分最高的 top_k 个抓取：(best_pose, PoseArray, scores, widths, depths) 或 None。
        scores/widths/depths 与 PoseArray.poses 索引一一对应（Grasp 的 score、width、depth）。"""
        gg, cam_frame, target = self._run_inference_gg()
        if gg is None:
            return None
        n = min(top_k, len(gg))
        list_poses = [self._grasp_to_pose_stamped(gg[i], cam_frame, target) for i in range(n)]
        if not list_poses:
            return None
        best = list_poses[0]
        pose_array = PoseArray()
        pose_array.header = best.header
        pose_array.poses = [p.pose for p in list_poses]
        scores = [gg[i].score for i in range(n)]
        widths = [gg[i].width for i in range(n)]
        depths = [gg[i].depth for i in range(n)]
        return best, pose_array, scores, widths, depths

    def _base_link_to_world(self, pose_base: PoseStamped) -> PoseStamped:
        """将 base_link 下的位姿变换到 world：world = base_link 绕 Z 轴顺时针旋转 90° (Rz(-pi/2))。"""
        from scipy.spatial.transform import Rotation as R
        R_base_to_world = R.from_euler('z', -90.0, degrees=True)
        x = pose_base.pose.position.x
        y = pose_base.pose.position.y
        z = pose_base.pose.position.z
        p_base = np.array([x, y, z])
        p_world = R_base_to_world.apply(p_base)
        R_pose = R.from_quat([
            pose_base.pose.orientation.x, pose_base.pose.orientation.y,
            pose_base.pose.orientation.z, pose_base.pose.orientation.w
        ])
        R_pose_world = R_base_to_world * R_pose
        q = R_pose_world.as_quat()
        out = PoseStamped()
        out.header = pose_base.header
        out.header.frame_id = 'world'
        out.pose.position.x = float(p_world[0])
        out.pose.position.y = float(p_world[1])
        out.pose.position.z = float(p_world[2])
        out.pose.orientation.x = float(q[0])
        out.pose.orientation.y = float(q[1])
        out.pose.orientation.z = float(q[2])
        out.pose.orientation.w = float(q[3])
        return out


def main(args=None):
    rclpy.init(args=args)
    node = GraspBridgeNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
