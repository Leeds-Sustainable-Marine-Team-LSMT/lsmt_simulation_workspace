#!/usr/bin/env python3
"""PyQt5 GUI for live PID tuning and velocity telemetry on veltarget_toforce."""

from collections import deque
import os
import signal
import sys
import time

import yaml

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PyQt5 import QtCore, QtGui, QtWidgets
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


CONTROLLER_NODE = '/veltarget_toforce'
HISTORY_SECONDS = 15.0

# (param_name, label, default, min, max, decimals, step)
SURGE_PARAMS = [
    ('surge_kp', 'Kp', 200.0, 0.0, 10000.0, 2, 10.0),
    ('surge_ki', 'Ki', 40.0, 0.0, 10000.0, 2, 5.0),
    ('surge_kd', 'Kd', 0.0, 0.0, 10000.0, 2, 2.0),
    ('surge_i_limit', 'I Limit', 5.0, 0.0, 1000.0, 2, 0.5),
]

YAW_PARAMS = [
    ('yaw_kp', 'Kp', 300.0, 0.0, 10000.0, 2, 10.0),
    ('yaw_ki', 'Ki', 40.0, 0.0, 10000.0, 2, 5.0),
    ('yaw_kd', 'Kd', 20.0, 0.0, 10000.0, 2, 2.0),
    ('yaw_i_limit', 'I Limit', 5.0, 0.0, 1000.0, 2, 0.5),
]

THRUST_PARAMS = [
    ('min_thrust', 'Min Thrust (N)', -500.0, -5000.0, 0.0, 1, 25.0),
    ('max_thrust', 'Max Thrust (N)', 500.0, 0.0, 5000.0, 1, 25.0),
]

ALL_PARAM_SPECS = SURGE_PARAMS + YAW_PARAMS + THRUST_PARAMS


class LivePlotWidget(QtWidgets.QWidget):
    """Lightweight scrolling time-series plot comparing target vs actual."""

    def __init__(self, title: str, unit: str, min_half_range: float = 0.5, parent=None):
        super().__init__(parent)
        self.title = title
        self.unit = unit
        self.min_half_range = min_half_range
        self.window_s = HISTORY_SECONDS
        self.samples = deque()  # (timestamp, target, actual)
        self.setMinimumSize(320, 200)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)

    def add_sample(self, t: float, target: float, actual: float) -> None:
        self.samples.append((t, target, actual))
        cutoff = t - self.window_s
        while self.samples and self.samples[0][0] < cutoff:
            self.samples.popleft()

    def paintEvent(self, _event) -> None:
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)

        rect = self.rect()
        painter.fillRect(rect, QtGui.QColor('#1e1f22'))

        left_pad = 58
        right_pad = 14
        top_pad = 28
        bottom_pad = 24
        plot_rect = QtCore.QRectF(
            left_pad,
            top_pad,
            max(10.0, rect.width() - left_pad - right_pad),
            max(10.0, rect.height() - top_pad - bottom_pad),
        )

        # Border & grid background
        painter.fillRect(plot_rect, QtGui.QColor('#26282e'))
        painter.setPen(QtGui.QPen(QtGui.QColor('#444854'), 1))
        painter.drawRect(plot_rect)

        # Compute Y range
        y_min = -self.min_half_range
        y_max = self.min_half_range
        if self.samples:
            vals = [v for _, tgt, act in self.samples for v in (tgt, act)]
            lo = min(vals)
            hi = max(vals)
            span = max(hi - lo, 2.0 * self.min_half_range)
            mid = 0.5 * (hi + lo)
            pad = 0.15 * span
            y_min = min(mid - 0.5 * span - pad, -self.min_half_range)
            y_max = max(mid + 0.5 * span + pad, self.min_half_range)

        # Grid lines and labels
        grid_pen = QtGui.QPen(QtGui.QColor('#363942'), 1, QtCore.Qt.DotLine)
        text_pen = QtGui.QPen(QtGui.QColor('#b8bcc8'))
        font = painter.font()
        font.setPointSize(8)
        painter.setFont(font)

        def map_y(val: float) -> float:
            frac = (val - y_min) / max(1e-9, y_max - y_min)
            return plot_rect.bottom() - frac * plot_rect.height()

        for i in range(5):
            val = y_min + (y_max - y_min) * (i / 4.0)
            py = map_y(val)
            painter.setPen(grid_pen)
            painter.drawLine(QtCore.QPointF(plot_rect.left(), py), QtCore.QPointF(plot_rect.right(), py))
            painter.setPen(text_pen)
            painter.drawText(
                QtCore.QRectF(4, py - 8, left_pad - 8, 16),
                QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter,
                f'{val:.2f}',
            )

        # Emphasize zero line
        if y_min < 0.0 < y_max:
            zero_y = map_y(0.0)
            painter.setPen(QtGui.QPen(QtGui.QColor('#596070'), 1, QtCore.Qt.SolidLine))
            painter.drawLine(
                QtCore.QPointF(plot_rect.left(), zero_y),
                QtCore.QPointF(plot_rect.right(), zero_y),
            )

        # Vertical time ticks
        for frac in (0.0, 0.333, 0.667, 1.0):
            px = plot_rect.left() + frac * plot_rect.width()
            painter.setPen(grid_pen)
            painter.drawLine(QtCore.QPointF(px, plot_rect.top()), QtCore.QPointF(px, plot_rect.bottom()))
            sec_ago = -self.window_s * (1.0 - frac)
            label = 'now' if frac == 1.0 else f'{sec_ago:.0f}s'
            painter.setPen(text_pen)
            painter.drawText(
                QtCore.QRectF(px - 20, plot_rect.bottom() + 4, 40, 16),
                QtCore.Qt.AlignCenter,
                label,
            )

        # Title & legend
        title_font = QtGui.QFont(font)
        title_font.setPointSize(9)
        title_font.setBold(True)
        painter.setFont(title_font)
        painter.setPen(QtGui.QColor('#e6e8ef'))
        painter.drawText(
            QtCore.QRectF(left_pad, 4, plot_rect.width() * 0.55, 20),
            QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter,
            f'{self.title} ({self.unit})',
        )

        painter.setFont(font)
        legend_x = plot_rect.right() - 128
        painter.setPen(QtGui.QPen(QtGui.QColor('#f5b041'), 2, QtCore.Qt.DashLine))
        painter.drawLine(QtCore.QPointF(legend_x, 14), QtCore.QPointF(legend_x + 18, 14))
        painter.setPen(QtGui.QColor('#d8dce6'))
        painter.drawText(QtCore.QPointF(legend_x + 22, 18), 'Target')

        painter.setPen(QtGui.QPen(QtGui.QColor('#4ecdc4'), 2, QtCore.Qt.SolidLine))
        painter.drawLine(QtCore.QPointF(legend_x + 68, 14), QtCore.QPointF(legend_x + 86, 14))
        painter.setPen(QtGui.QColor('#d8dce6'))
        painter.drawText(QtCore.QPointF(legend_x + 90, 18), 'Actual')

        # Curves
        if len(self.samples) >= 2:
            t_now = self.samples[-1][0]
            t_start = t_now - self.window_s

            def map_x(t: float) -> float:
                frac = (t - t_start) / self.window_s
                return plot_rect.left() + frac * plot_rect.width()

            target_path = QtGui.QPainterPath()
            actual_path = QtGui.QPainterPath()
            for idx, (t, tgt, act) in enumerate(self.samples):
                px = map_x(t)
                py_t = map_y(tgt)
                py_a = map_y(act)
                if idx == 0:
                    target_path.moveTo(px, py_t)
                    actual_path.moveTo(px, py_a)
                else:
                    target_path.lineTo(px, py_t)
                    actual_path.lineTo(px, py_a)

            painter.save()
            painter.setClipRect(plot_rect)
            painter.setPen(QtGui.QPen(QtGui.QColor('#f5b041'), 2.0, QtCore.Qt.DashLine))
            painter.drawPath(target_path)
            painter.setPen(QtGui.QPen(QtGui.QColor('#4ecdc4'), 2.0, QtCore.Qt.SolidLine))
            painter.drawPath(actual_path)
            painter.restore()


class TunerNode(Node):
    """ROS 2 interface for the PID tuner GUI."""

    def __init__(self) -> None:
        super().__init__('pid_tuner_gui')
        self.actual_vx = 0.0
        self.actual_wz = 0.0
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_rx_time = 0.0
        self.left_thrust = 0.0
        self.right_thrust = 0.0
        self.has_odom = False

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self._cmd_vel_cb,
            10,
        )
        self.create_subscription(
            Odometry,
            '/odom',
            self._odom_cb,
            10,
        )
        self.create_subscription(
            Float64,
            '/wamv/thrusters/left/thrust',
            self._left_thrust_cb,
            10,
        )
        self.create_subscription(
            Float64,
            '/wamv/thrusters/right/thrust',
            self._right_thrust_cb,
            10,
        )

        self.get_params_client = self.create_client(
            GetParameters, f'{CONTROLLER_NODE}/get_parameters'
        )
        self.set_params_client = self.create_client(
            SetParameters, f'{CONTROLLER_NODE}/set_parameters'
        )

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self.cmd_vx = msg.linear.x
        self.cmd_wz = msg.angular.z
        self.last_cmd_rx_time = time.monotonic()

    def _odom_cb(self, msg: Odometry) -> None:
        self.actual_vx = msg.twist.twist.linear.x
        self.actual_wz = msg.twist.twist.angular.z
        self.has_odom = True

    def _left_thrust_cb(self, msg: Float64) -> None:
        self.left_thrust = msg.data

    def _right_thrust_cb(self, msg: Float64) -> None:
        self.right_thrust = msg.data

    def publish_cmd_vel(self, vx: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_vel_pub.publish(msg)


class PIDTunerWindow(QtWidgets.QMainWindow):
    """Main window for live velocity control and PID gain tuning."""

    def __init__(self, node: TunerNode) -> None:
        super().__init__()
        self.node = node
        self.start_time = time.monotonic()
        self.last_pub_time = 0.0

        self.active_vx = 0.0
        self.active_wz = 0.0
        self.publishing_active = False

        self.param_spinboxes = {}
        self.pending_get_future = None
        self.pending_set_future = None
        self.initial_params_loaded = False

        self.setWindowTitle('LSMT PID Tuner & Telemetry')
        self.resize(920, 640)
        self._build_ui()

        # 50 Hz UI/ROS loop
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._on_tick)
        self.timer.start(20)

    def _build_ui(self) -> None:
        central = QtWidgets.QWidget(self)
        self.setCentralWidget(central)
        main_layout = QtWidgets.QVBoxLayout(central)

        # 1. Live telemetry bar
        telemetry_box = QtWidgets.QGroupBox('Live Telemetry')
        telemetry_grid = QtWidgets.QGridLayout(telemetry_box)
        self.lbl_actual_vx = self._make_value_label('0.00 m/s')
        self.lbl_target_vx = self._make_value_label('0.00 m/s')
        self.lbl_error_vx = self._make_value_label('0.00 m/s')
        self.lbl_actual_wz = self._make_value_label('0.00 rad/s')
        self.lbl_target_wz = self._make_value_label('0.00 rad/s')
        self.lbl_error_wz = self._make_value_label('0.00 rad/s')
        self.lbl_left_thrust = self._make_value_label('0.0 N')
        self.lbl_right_thrust = self._make_value_label('0.0 N')

        headers = [
            ('Actual vx', self.lbl_actual_vx),
            ('Target vx', self.lbl_target_vx),
            ('Error vx', self.lbl_error_vx),
            ('Actual wz', self.lbl_actual_wz),
            ('Target wz', self.lbl_target_wz),
            ('Error wz', self.lbl_error_wz),
            ('Left Thrust', self.lbl_left_thrust),
            ('Right Thrust', self.lbl_right_thrust),
        ]
        for col, (label_text, val_label) in enumerate(headers):
            hdr = QtWidgets.QLabel(label_text)
            hdr.setAlignment(QtCore.Qt.AlignCenter)
            hdr.setStyleSheet('color: #666; font-size: 11px;')
            telemetry_grid.addWidget(hdr, 0, col)
            telemetry_grid.addWidget(val_label, 1, col)
        main_layout.addWidget(telemetry_box)

        # 2. Side-by-side live plots
        plots_layout = QtWidgets.QHBoxLayout()
        self.surge_plot = LivePlotWidget('Surge Velocity (vx)', 'm/s', min_half_range=0.5)
        self.yaw_plot = LivePlotWidget('Yaw Rate (wz)', 'rad/s', min_half_range=0.25)
        plots_layout.addWidget(self.surge_plot)
        plots_layout.addWidget(self.yaw_plot)
        main_layout.addLayout(plots_layout, stretch=1)

        # 3. Target Velocity controls
        target_box = QtWidgets.QGroupBox('Target Velocity (/cmd_vel @ 10 Hz)')
        target_outer = QtWidgets.QVBoxLayout(target_box)

        warn_label = QtWidgets.QLabel(
            'Warning: Manual targets publish to /cmd_vel — do not use Send/Step while Nav2 is '
            'running (will conflict). Leave idle to monitor Nav2 live.'
        )
        warn_label.setWordWrap(True)
        warn_label.setStyleSheet('color: #d35400; font-size: 11px; font-weight: bold;')
        target_outer.addWidget(warn_label)

        target_layout = QtWidgets.QHBoxLayout()
        target_outer.addLayout(target_layout)

        self.vx_spin = QtWidgets.QDoubleSpinBox()
        self.vx_spin.setRange(-5.0, 5.0)
        self.vx_spin.setSingleStep(0.1)
        self.vx_spin.setDecimals(2)
        self.vx_spin.setSuffix(' m/s')

        self.wz_spin = QtWidgets.QDoubleSpinBox()
        self.wz_spin.setRange(-2.0, 2.0)
        self.wz_spin.setSingleStep(0.05)
        self.wz_spin.setDecimals(2)
        self.wz_spin.setSuffix(' rad/s')

        send_btn = QtWidgets.QPushButton('Send Targets')
        send_btn.clicked.connect(self.send_targets)

        stop_btn = QtWidgets.QPushButton('STOP (0, 0)')
        stop_btn.setStyleSheet('background-color: #c0392b; color: white; font-weight: bold;')
        stop_btn.clicked.connect(self.stop_targets)

        step_vx_btn = QtWidgets.QPushButton('Step vx=1.0')
        step_vx_btn.clicked.connect(lambda: self._apply_preset(1.0, 0.0))

        step_wz_btn = QtWidgets.QPushButton('Step wz=0.5')
        step_wz_btn.clicked.connect(lambda: self._apply_preset(0.0, 0.5))

        self.pause_cb = QtWidgets.QCheckBox('Pause /cmd_vel')
        self.pause_cb.toggled.connect(self._on_pause_toggled)

        target_layout.addWidget(QtWidgets.QLabel('vx:'))
        target_layout.addWidget(self.vx_spin)
        target_layout.addWidget(QtWidgets.QLabel('wz:'))
        target_layout.addWidget(self.wz_spin)
        target_layout.addWidget(send_btn)
        target_layout.addWidget(stop_btn)
        target_layout.addSpacing(12)
        target_layout.addWidget(step_vx_btn)
        target_layout.addWidget(step_wz_btn)
        target_layout.addSpacing(12)
        target_layout.addWidget(self.pause_cb)
        target_layout.addStretch()
        main_layout.addWidget(target_box)

        # 4. Live PID gains
        gains_box = QtWidgets.QGroupBox(f'Live Parameters ({CONTROLLER_NODE})')
        gains_outer = QtWidgets.QVBoxLayout(gains_box)
        gains_grid = QtWidgets.QGridLayout()

        gains_grid.addWidget(QtWidgets.QLabel('<b>Surge PID</b>'), 0, 0, 1, 2)
        for row, spec in enumerate(SURGE_PARAMS, start=1):
            self._add_param_row(gains_grid, row, 0, spec)

        gains_grid.addWidget(QtWidgets.QLabel('<b>Yaw Rate PID</b>'), 0, 2, 1, 2)
        for row, spec in enumerate(YAW_PARAMS, start=1):
            self._add_param_row(gains_grid, row, 2, spec)

        gains_grid.addWidget(QtWidgets.QLabel('<b>Thrust Limits</b>'), 0, 4, 1, 2)
        for row, spec in enumerate(THRUST_PARAMS, start=1):
            self._add_param_row(gains_grid, row, 4, spec)

        gains_outer.addLayout(gains_grid)

        btn_row = QtWidgets.QHBoxLayout()
        self.read_btn = QtWidgets.QPushButton('Read Current')
        self.read_btn.clicked.connect(self.read_current_gains)
        self.apply_btn = QtWidgets.QPushButton('Apply Gains')
        self.apply_btn.setStyleSheet('font-weight: bold;')
        self.apply_btn.clicked.connect(self.apply_gains)
        self.save_btn = QtWidgets.QPushButton('Save to YAML')
        self.save_btn.clicked.connect(self.save_to_yaml)
        self.status_label = QtWidgets.QLabel('Ready.')
        self.status_label.setStyleSheet('color: #555;')

        btn_row.addWidget(self.read_btn)
        btn_row.addWidget(self.apply_btn)
        btn_row.addWidget(self.save_btn)
        btn_row.addSpacing(12)
        btn_row.addWidget(self.status_label, stretch=1)
        gains_outer.addLayout(btn_row)

        main_layout.addWidget(gains_box)

    def _make_value_label(self, initial: str) -> QtWidgets.QLabel:
        label = QtWidgets.QLabel(initial)
        label.setAlignment(QtCore.Qt.AlignCenter)
        label.setStyleSheet('font-family: monospace; font-size: 13px; font-weight: bold;')
        return label

    def _add_param_row(self, grid: QtWidgets.QGridLayout, row: int, col: int, spec: tuple) -> None:
        name, label_text, default, lo, hi, decimals, step = spec
        spin = QtWidgets.QDoubleSpinBox()
        spin.setRange(lo, hi)
        spin.setDecimals(decimals)
        spin.setSingleStep(step)
        spin.setValue(default)
        self.param_spinboxes[name] = spin
        grid.addWidget(QtWidgets.QLabel(f'{label_text}:'), row, col)
        grid.addWidget(spin, row, col + 1)

    def _set_status(self, text: str, is_error: bool = False) -> None:
        color = '#c0392b' if is_error else '#27ae60'
        self.status_label.setStyleSheet(f'color: {color}; font-weight: bold;')
        self.status_label.setText(text)

    def _apply_preset(self, vx: float, wz: float) -> None:
        self.vx_spin.setValue(vx)
        self.wz_spin.setValue(wz)
        self.send_targets()

    def _on_pause_toggled(self, paused: bool) -> None:
        if paused:
            self._set_status('/cmd_vel paused (watchdog will zero thrusters).', is_error=False)
        elif self.publishing_active:
            self.last_pub_time = 0.0
            self._set_status('/cmd_vel resumed.', is_error=False)

    def send_targets(self) -> None:
        self.active_vx = self.vx_spin.value()
        self.active_wz = self.wz_spin.value()
        self.publishing_active = True
        if self.pause_cb.isChecked():
            self.pause_cb.setChecked(False)
        self.node.publish_cmd_vel(self.active_vx, self.active_wz)
        self.last_pub_time = time.monotonic()
        self._set_status(
            f'Sending /cmd_vel: vx={self.active_vx:.2f} m/s, wz={self.active_wz:.2f} rad/s'
        )

    def stop_targets(self) -> None:
        self.vx_spin.setValue(0.0)
        self.wz_spin.setValue(0.0)
        self.active_vx = 0.0
        self.active_wz = 0.0
        self.publishing_active = True
        if self.pause_cb.isChecked():
            self.pause_cb.setChecked(False)
        self.node.publish_cmd_vel(0.0, 0.0)
        self.last_pub_time = time.monotonic()
        self._set_status('STOP sent: vx=0.00 m/s, wz=0.00 rad/s')

    def read_current_gains(self) -> None:
        if not self.node.get_params_client.service_is_ready():
            self._set_status(f'Service {CONTROLLER_NODE}/get_parameters not available.', is_error=True)
            return
        req = GetParameters.Request()
        req.names = [spec[0] for spec in ALL_PARAM_SPECS]
        self.pending_get_future = self.node.get_params_client.call_async(req)
        self._set_status('Reading parameters...')

    def apply_gains(self) -> None:
        if not self.node.set_params_client.service_is_ready():
            self._set_status(f'Service {CONTROLLER_NODE}/set_parameters not available.', is_error=True)
            return
        req = SetParameters.Request()
        params = []
        for spec in ALL_PARAM_SPECS:
            name = spec[0]
            pval = ParameterValue()
            pval.type = ParameterType.PARAMETER_DOUBLE
            pval.double_value = float(self.param_spinboxes[name].value())
            p = Parameter()
            p.name = name
            p.value = pval
            params.append(p)
        req.parameters = params
        self.pending_set_future = self.node.set_params_client.call_async(req)
        self._set_status('Applying parameters...')

    def save_to_yaml(self) -> None:
        if os.path.isdir('/ros2_ws/src/lsmt_control/config'):
            default_path = '/ros2_ws/src/lsmt_control/config/wamv_params.yaml'
        else:
            default_path = os.path.abspath(
                os.path.join(os.path.dirname(__file__), '..', 'config', 'wamv_params.yaml')
            )

        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            'Save Controller Parameters',
            default_path,
            'YAML Files (*.yaml *.yml);;All Files (*)',
        )
        if not path:
            return

        base_params = {
            'left_thruster_y': 1.027,
            'right_thruster_y': -1.027,
            'cmd_timeout': 0.5,
            'control_rate_hz': 50.0,
            'cmd_vel_topic': '/cmd_vel',
            'odom_topic': '/odom',
            'left_thrust_topic': '/wamv/thrusters/left/thrust',
            'right_thrust_topic': '/wamv/thrusters/right/thrust',
            'left_pos_topic': '/wamv/thrusters/left/pos',
            'right_pos_topic': '/wamv/thrusters/right/pos',
        }

        try:
            if os.path.isfile(path):
                with open(path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                if not isinstance(data, dict):
                    raise ValueError('Existing YAML root must be a mapping.')
            else:
                data = {}

            node_section = data.setdefault('veltarget_toforce', {})
            if not isinstance(node_section, dict):
                raise ValueError('"veltarget_toforce" section must be a mapping.')
            ros_params = node_section.setdefault('ros__parameters', {})
            if not isinstance(ros_params, dict):
                raise ValueError('"ros__parameters" section must be a mapping.')

            for key, val in base_params.items():
                ros_params.setdefault(key, val)

            for spec in ALL_PARAM_SPECS:
                name = spec[0]
                ros_params[name] = float(self.param_spinboxes[name].value())

            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(data, f, sort_keys=False, default_flow_style=False)

            self._set_status(f'Saved parameters to {path}')
        except Exception as exc:  # noqa: BLE001
            self._set_status(f'Failed to save YAML: {exc}', is_error=True)

    def _poll_futures(self) -> None:
        if self.pending_get_future is not None and self.pending_get_future.done():
            future = self.pending_get_future
            self.pending_get_future = None
            try:
                res = future.result()
                names = [spec[0] for spec in ALL_PARAM_SPECS]
                loaded = 0
                for name, pval in zip(names, res.values):
                    if pval.type == ParameterType.PARAMETER_DOUBLE:
                        self.param_spinboxes[name].setValue(pval.double_value)
                        loaded += 1
                self._set_status(f'Loaded {loaded} parameters from {CONTROLLER_NODE}.')
            except Exception as exc:  # noqa: BLE001
                self._set_status(f'Failed to read parameters: {exc}', is_error=True)

        if self.pending_set_future is not None and self.pending_set_future.done():
            future = self.pending_set_future
            self.pending_set_future = None
            try:
                res = future.result()
                failures = [r.reason for r in res.results if not r.successful]
                if failures:
                    self._set_status(f'Parameter update rejected: {"; ".join(failures)}', is_error=True)
                else:
                    self._set_status('Applied all parameters live.')
            except Exception as exc:  # noqa: BLE001
                self._set_status(f'Failed to apply parameters: {exc}', is_error=True)

    def _on_tick(self) -> None:
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self._poll_futures()

        if (
            not self.initial_params_loaded
            and self.pending_get_future is None
            and self.node.get_params_client.service_is_ready()
        ):
            self.initial_params_loaded = True
            self.read_current_gains()

        now = time.monotonic()
        if self.publishing_active and not self.pause_cb.isChecked():
            if now - self.last_pub_time >= 0.1:
                self.node.publish_cmd_vel(self.active_vx, self.active_wz)
                self.last_pub_time = now

        cmd_fresh = (now - self.node.last_cmd_rx_time) <= 0.6
        displayed_target_vx = self.node.cmd_vx if cmd_fresh else 0.0
        displayed_target_wz = self.node.cmd_wz if cmd_fresh else 0.0
        err_vx = displayed_target_vx - self.node.actual_vx
        err_wz = displayed_target_wz - self.node.actual_wz

        self.lbl_actual_vx.setText(f'{self.node.actual_vx:+.2f} m/s')
        self.lbl_target_vx.setText(f'{displayed_target_vx:+.2f} m/s')
        self.lbl_error_vx.setText(f'{err_vx:+.2f} m/s')
        self.lbl_actual_wz.setText(f'{self.node.actual_wz:+.2f} rad/s')
        self.lbl_target_wz.setText(f'{displayed_target_wz:+.2f} rad/s')
        self.lbl_error_wz.setText(f'{err_wz:+.2f} rad/s')
        self.lbl_left_thrust.setText(f'{self.node.left_thrust:+.1f} N')
        self.lbl_right_thrust.setText(f'{self.node.right_thrust:+.1f} N')

        elapsed = now - self.start_time
        self.surge_plot.add_sample(elapsed, displayed_target_vx, self.node.actual_vx)
        self.yaw_plot.add_sample(elapsed, displayed_target_wz, self.node.actual_wz)
        self.surge_plot.update()
        self.yaw_plot.update()

    def closeEvent(self, event) -> None:
        self.timer.stop()
        if self.publishing_active and not self.pause_cb.isChecked():
            self.node.publish_cmd_vel(0.0, 0.0)
        event.accept()


def main() -> int:
    rclpy.init()
    node = TunerNode()
    app = QtWidgets.QApplication(sys.argv)
    window = PIDTunerWindow(node)

    # Allow Ctrl+C in terminal to close the Qt event loop cleanly
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    window.show()
    exit_code = app.exec_()

    node.destroy_node()
    rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
