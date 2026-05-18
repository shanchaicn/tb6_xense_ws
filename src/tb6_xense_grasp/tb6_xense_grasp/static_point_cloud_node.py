import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy


class StaticPointCloudNode(Node):
    """订阅一次点云后冻结为静态话题，方便在 RViz 中查看."""

    def __init__(self):
        super().__init__('static_point_cloud_node')
        input_topic = self.declare_parameter('input_topic', '/grasp/point_cloud').value
        output_topic = self.declare_parameter('output_topic', '/grasp/point_cloud_static').value

        # 输入点云：用可靠 + KEEP_LAST
        qos_in = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        # 输出点云：用 TRANSIENT_LOCAL，这样 RViz 新连上也能拿到这帧
        qos_out = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._snapshot = None
        self._sub = self.create_subscription(
            PointCloud2, input_topic, self._cb_cloud, qos_in
        )
        self._pub = self.create_publisher(PointCloud2, output_topic, qos_out)
        self.get_logger().info(
            f'等待第一次点云快照: input={input_topic}, output={output_topic}'
        )

    def _cb_cloud(self, msg: PointCloud2):
        if self._snapshot is not None:
            return
        self._snapshot = msg
        self._pub.publish(self._snapshot)
        self.get_logger().info(
            f'已冻结一帧点云并发布到 {self._pub.topic_name}，后续不再更新。'
        )
        # 只要这一帧，之后就不再订阅
        self.destroy_subscription(self._sub)


def main(args=None):
    rclpy.init(args=args)
    node = StaticPointCloudNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


