"""
TB6 机器人控制面板 rqt 插件。

功能：
  - JogCartesian 笛卡尔点动（按住按钮持续运动）
  - 抓取流程服务调用（Run Grasp / Confirm / Soft Grasp / Release）
  - 关节记录/恢复
  - 夹爪开合
  - 紧急停止

用法：
  ros2 run rqt_gui rqt_gui --standalone tb6_xense_move/RobotPanelPlugin
  或直接在 rqt 里从插件菜单选择 "TB6 Robot Panel"
"""

from python_qt_binding.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QPushButton, QLabel, QComboBox, QSpinBox,
    QGroupBox, QFrame, QSizePolicy,
)
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QFont
from rqt_gui_py.plugin import Plugin

from std_msgs.msg import Int32MultiArray
from std_srvs.srv import Trigger


# ── 配置 ────────────────────────────────────────────
SPEEDS = ['v10', 'v25', 'v50', 'v100', 'v200']
COORDS = ['世界坐标系 (0)', '工具坐标系 (1)']
JOG_INTERVAL_MS = 200  # Jog 发送间隔（毫秒）

AXIS_INFO = [
    (0, 'X'),
    (1, 'Y'),
    (2, 'Z'),
    (3, 'RX'),
    (4, 'RY'),
    (5, 'RZ'),
]

# 颜色定义 (3种主色调)
COLOR_PRIMARY = '#2196F3'  # 蓝色：常规操作
COLOR_SUCCESS = '#4CAF50'  # 绿色：确认/开启
COLOR_DANGER  = '#F44336'  # 红色：停止/关闭

SERVICES = [
    # (label, service_name, bg_color, group)
    ('运行 GraspNet', '/run_grasp',               COLOR_PRIMARY, 'grasp'),
    ('确认抓取',      '/confirm_grasp',            COLOR_SUCCESS, 'grasp'),
    ('柔性夹取',      '/soft_grasp',               COLOR_PRIMARY, 'grasp'),
    ('松开夹爪',      '/release_grasp',            COLOR_DANGER,  'grasp'),
    ('扫描桌面',      '/move_to_scan_table',       COLOR_SUCCESS, 'joint'),
    ('记录关节',      '/record_joint_positions',   COLOR_PRIMARY, 'joint'),
    ('恢复关节',      '/restore_joint_positions',  COLOR_PRIMARY, 'joint'),
    ('执行 MoveL',   '/execute_movel',             COLOR_PRIMARY, 'joint'),
    ('张开夹爪',      '/xense_gripper/open',       COLOR_SUCCESS, 'gripper'),
    ('闭合夹爪',      '/xense_gripper/close',      COLOR_DANGER,  'gripper'),
]


# ── 工具函数 ─────────────────────────────────────────

def _styled_btn(text, bg='#424242', fg='white', bold=False, height=36):
    """创建统一风格的按钮。"""
    btn = QPushButton(text)
    font_weight = 'bold' if bold else 'normal'
    btn.setStyleSheet(
        f'QPushButton {{'
        f'  background-color: {bg}; color: {fg};'
        f'  border: none; border-radius: 4px; padding: 4px 8px;'
        f'  font-weight: {font_weight};'
        f'}}'
        f'QPushButton:hover {{ background-color: {bg}CC; }}'
        f'QPushButton:pressed {{ background-color: {bg}88; }}'
        f'QPushButton:disabled {{ background-color: #555; color: #999; }}'
    )
    btn.setMinimumHeight(height)
    return btn


# ── 主 Widget ────────────────────────────────────────

class RobotControlWidget(QWidget):
    def __init__(self, node):
        super().__init__()
        self._node = node
        self._jog_pub = node.create_publisher(Int32MultiArray, 'jog_cartesian', 10)
        self._clients = {}  # service_name -> client
        self._jog_timer = QTimer(self)
        self._jog_timer.setInterval(JOG_INTERVAL_MS)
        self._jog_timer.timeout.connect(self._on_jog_tick)
        self._jog_axis = 0
        self._jog_dir = 1
        self._status_timer = QTimer(self)
        self._status_timer.timeout.connect(self._clear_status)

        self.setWindowTitle('TB6 机器人控制面板')
        self.setStyleSheet('QWidget { background-color: #2b2b2b; color: #e0e0e0; }')
        self._build_ui()

    # ── UI 构建 ──────────────────────────────────────

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setSpacing(8)
        root.setContentsMargins(10, 10, 10, 10)

        # 标题
        title = QLabel('TB6 机器人控制面板')
        title.setAlignment(Qt.AlignCenter)
        f = QFont()
        f.setPointSize(13)
        f.setBold(True)
        title.setFont(f)
        title.setStyleSheet('color: #90CAF9; padding: 4px;')
        root.addWidget(title)

        root.addWidget(self._make_separator())

        # 主体：左 Jog | 右 服务按钮
        body = QHBoxLayout()
        body.setSpacing(10)
        body.addWidget(self._build_jog_panel(), 1)
        body.addWidget(self._build_service_panel(), 1)
        root.addLayout(body)

        root.addWidget(self._make_separator())

        # 紧急停止
        estop = _styled_btn('紧急停止', bg=COLOR_DANGER, bold=True, height=44)
        estop.clicked.connect(self._on_estop)
        root.addWidget(estop)

        root.addWidget(self._make_separator())

        # 状态栏
        self._status_label = QLabel('就绪')
        self._status_label.setAlignment(Qt.AlignCenter)
        self._status_label.setStyleSheet(
            'color: #A5D6A7; background: #1a1a1a; border-radius: 3px; padding: 3px;')
        root.addWidget(self._status_label)

    def _build_jog_panel(self):
        box = QGroupBox('JogCartesian 点动')
        box.setStyleSheet(
            'QGroupBox { color: #90CAF9; border: 1px solid #555; border-radius: 4px;'
            ' margin-top: 8px; padding-top: 4px; }'
            'QGroupBox::title { subcontrol-origin: margin; left: 8px; }')
        layout = QVBoxLayout(box)
        layout.setSpacing(6)

        # 速度 / 坐标系 / Count 选择
        opt = QGridLayout()
        opt.setSpacing(4)
        opt.addWidget(QLabel('速度:'), 0, 0)
        self._speed_combo = QComboBox()
        self._speed_combo.addItems(SPEEDS)
        self._speed_combo.setCurrentText('v25')
        self._speed_combo.setStyleSheet(
            'QComboBox { background: #424242; color: #e0e0e0; border: 1px solid #666;'
            ' border-radius: 3px; padding: 2px 4px; }')
        opt.addWidget(self._speed_combo, 0, 1)

        opt.addWidget(QLabel('坐标系:'), 1, 0)
        self._coord_combo = QComboBox()
        self._coord_combo.addItems(COORDS)
        self._coord_combo.setStyleSheet(
            'QComboBox { background: #424242; color: #e0e0e0; border: 1px solid #666;'
            ' border-radius: 3px; padding: 2px 4px; }')
        opt.addWidget(self._coord_combo, 1, 1)

        opt.addWidget(QLabel('周期数:'), 2, 0)
        self._count_spin = QSpinBox()
        self._count_spin.setRange(10, 500)
        self._count_spin.setValue(50)
        self._count_spin.setStyleSheet(
            'QSpinBox { background: #424242; color: #e0e0e0; border: 1px solid #666;'
            ' border-radius: 3px; padding: 2px 4px; }')
        opt.addWidget(self._count_spin, 2, 1)
        layout.addLayout(opt)

        layout.addWidget(self._make_separator())

        # Jog 按钮网格
        grid = QGridLayout()
        grid.setSpacing(4)
        header = QLabel('轴       −方向     +方向')
        header.setStyleSheet('color: #9E9E9E; font-size: 11px;')
        grid.addWidget(header, 0, 0, 1, 3)

        for row, (axis_id, name) in enumerate(AXIS_INFO):
            lbl = QLabel(f'{name}')
            lbl.setStyleSheet('color: #B0BEC5; font-size: 12px; font-weight: bold;')
            lbl.setFixedWidth(30)
            grid.addWidget(lbl, row + 1, 0)

            btn_neg = _styled_btn(f'{name} −', bg=COLOR_PRIMARY, height=32)
            btn_pos = _styled_btn(f'{name} +', bg=COLOR_PRIMARY, height=32)

            btn_neg.pressed.connect(lambda a=axis_id, d=-1: self._start_jog(a, d))
            btn_neg.released.connect(self._stop_jog)
            btn_pos.pressed.connect(lambda a=axis_id, d=1: self._start_jog(a, d))
            btn_pos.released.connect(self._stop_jog)

            grid.addWidget(btn_neg, row + 1, 1)
            grid.addWidget(btn_pos, row + 1, 2)

        layout.addLayout(grid)
        return box

    def _build_service_panel(self):
        box = QGroupBox('服务调用')
        box.setStyleSheet(
            'QGroupBox { color: #90CAF9; border: 1px solid #555; border-radius: 4px;'
            ' margin-top: 8px; padding-top: 4px; }'
            'QGroupBox::title { subcontrol-origin: margin; left: 8px; }')
        layout = QVBoxLayout(box)
        layout.setSpacing(6)

        groups = {
            'grasp': ('抓取流程', []),
            'joint': ('关节控制', []),
            'gripper': ('夹爪', []),
        }
        for label, svc, bg, grp in SERVICES:
            groups[grp][1].append((label, svc, bg))

        for grp_key, (grp_title, items) in groups.items():
            sub = QGroupBox(grp_title)
            sub.setStyleSheet(
                'QGroupBox { color: #B0BEC5; border: 1px solid #444; border-radius: 3px;'
                ' margin-top: 6px; padding-top: 2px; font-size: 11px; }'
                'QGroupBox::title { subcontrol-origin: margin; left: 6px; }')
            sub_layout = QVBoxLayout(sub)
            sub_layout.setSpacing(3)
            sub_layout.setContentsMargins(6, 10, 6, 6)

            if grp_key == 'gripper':
                row = QHBoxLayout()
                for label, svc, bg in items:
                    btn = _styled_btn(label, bg=bg, height=34)
                    btn.clicked.connect(lambda checked=False, s=svc: self._call_service(s))
                    self._ensure_client(svc)
                    row.addWidget(btn)
                sub_layout.addLayout(row)
            else:
                for label, svc, bg in items:
                    btn = _styled_btn(label, bg=bg, height=36)
                    btn.clicked.connect(lambda checked=False, s=svc: self._call_service(s))
                    self._ensure_client(svc)
                    sub_layout.addWidget(btn)

            layout.addWidget(sub)

        layout.addStretch()
        return box

    def _make_separator(self):
        line = QFrame()
        line.setFrameShape(QFrame.HLine)
        line.setStyleSheet('color: #444;')
        return line

    # ── Jog 逻辑 ─────────────────────────────────────

    def _start_jog(self, axis, direction):
        self._jog_axis = axis
        self._jog_dir = direction
        self._publish_jog()
        self._jog_timer.start()

    def _stop_jog(self):
        self._jog_timer.stop()

    def _on_jog_tick(self):
        self._publish_jog()

    def _publish_jog(self):
        coord = self._coord_combo.currentIndex()
        count = self._count_spin.value()
        speed_str = self._speed_combo.currentText()
        speed_val = int(speed_str.replace('v', '')) if 'v' in speed_str else 25
        
        msg = Int32MultiArray()
        msg.data = [self._jog_axis, self._jog_dir, count, coord, speed_val]
        self._jog_pub.publish(msg)

    # ── 服务调用 ──────────────────────────────────────

    def _ensure_client(self, service_name):
        if service_name not in self._clients:
            self._clients[service_name] = self._node.create_client(
                Trigger, service_name)

    def _call_service(self, service_name):
        client = self._clients.get(service_name)
        if client is None:
            self._set_status(f'客户端未初始化: {service_name}', error=True)
            return
        if not client.service_is_ready():
            self._set_status(f'服务不可用: {service_name}', error=True)
            return
        self._set_status(f'调用 {service_name} ...')
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f, s=service_name: self._on_service_done(f, s))

    def _on_service_done(self, future, service_name):
        try:
            result = future.result()
            if result.success:
                self._set_status(f'成功: {service_name} - {result.message}')
            else:
                self._set_status(f'失败: {service_name} - {result.message}', error=True)
        except Exception as e:
            self._set_status(f'异常: {service_name} - {e}', error=True)

    # ── 紧急停止 ──────────────────────────────────────

    def _on_estop(self):
        self._jog_timer.stop()
        self._call_service('/stop_robot')
        self._set_status('已发送紧急停止', error=True)

    # ── 状态栏 ────────────────────────────────────────

    def _set_status(self, text, error=False):
        color = '#EF9A9A' if error else '#A5D6A7'
        self._status_label.setStyleSheet(
            f'color: {color}; background: #1a1a1a;'
            f' border-radius: 3px; padding: 3px;')
        self._status_label.setText(text)
        self._status_timer.stop()
        self._status_timer.start(5000)

    def _clear_status(self):
        self._status_timer.stop()
        self._set_status('就绪')

    def shutdown(self):
        self._jog_timer.stop()
        self._status_timer.stop()


# ── rqt Plugin 入口 ──────────────────────────────────

class RobotPanelPlugin(Plugin):
    def __init__(self, context):
        super().__init__(context)
        self.setObjectName('RobotPanelPlugin')
        self._widget = RobotControlWidget(context.node)
        if context.serial_number() > 1:
            self._widget.setWindowTitle(
                self._widget.windowTitle() + f' ({context.serial_number()})')
        context.add_widget(self._widget)

    def shutdown_plugin(self):
        self._widget.shutdown()

    def save_settings(self, plugin_settings, instance_settings):
        instance_settings.set_value('speed', self._widget._speed_combo.currentText())
        instance_settings.set_value('coord', self._widget._coord_combo.currentIndex())
        instance_settings.set_value('count', self._widget._count_spin.value())

    def restore_settings(self, plugin_settings, instance_settings):
        speed = instance_settings.value('speed', 'v25')
        idx = self._widget._speed_combo.findText(speed)
        if idx >= 0:
            self._widget._speed_combo.setCurrentIndex(idx)
        coord = int(instance_settings.value('coord', 0))
        self._widget._coord_combo.setCurrentIndex(coord)
        count = int(instance_settings.value('count', 50))
        self._widget._count_spin.setValue(count)
