"""Panels showing one sub sensor box / one motor."""
import math
import time

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QProgressBar,
    QPushButton,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from . import protocol as P
from .plots import COLORS_EMG, COLORS_MOTOR, COLORS_XYZ, TimePlot, plot_time

STALE_SEC = 0.5  # no response for longer than this -> panel is marked stale

STYLE_OK = ""
STYLE_STALE = "QGroupBox { color: gray; }"
STYLE_FAULT = "QGroupBox { color: #c62828; font-weight: bold; }"


def _value_label(text: str = "-") -> QLabel:
    label = QLabel(text)
    label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
    label.setTextInteractionFlags(Qt.TextSelectableByMouse)
    label.setMinimumWidth(70)
    return label


def _set_style(box: QGroupBox, style: str):
    # restyling is slow, only do it on change
    if box.styleSheet() != style:
        box.setStyleSheet(style)


def _module_error_html(code: int) -> str:
    if code:
        return f"<b style='color:#c62828'>0x{code:02X}: {P.motor_module_error_text(code)}</b>"
    return "0x00: không lỗi"


def _error_html(code: int, text: str) -> str:
    if code:
        return f"<b style='color:#c62828'>0x{code:02X}: {text}</b>"
    return "0x00: không lỗi"


def _age_text(last: float | None, now: float) -> str:
    return "chưa có dữ liệu" if last is None else f"{(now - last) * 1000:.0f} ms trước"


class SubSensorPanel(QGroupBox):
    """Values of one sub sensor box (response of 0xA1..0xA5).

    imu_only: only gyro / acc are shown (0xA5, IMU on the module).
    gyro_scale / acc_scale: unit per LSB when the IMU config is known, values are then shown in dps / g.
    """

    def __init__(self, sensor_id: int, name: str, imu_only: bool = False, gyro_scale: float | None = None, acc_scale: float | None = None, parent=None):
        super().__init__(f"{name}  (0x{sensor_id:02X})", parent)
        self.sensor_id = sensor_id
        self.last_rx = None
        self.rx_count = 0
        self._latest = None  # newest data not shown yet
        self._gyro_scale = gyro_scale
        self._acc_scale = acc_scale
        self._error = False

        self.enable = QCheckBox("Đọc")
        self.enable.setChecked(True)

        grid = QGridLayout()
        self.emg = _value_label()
        self.load_cell = self._bar()
        self.hall = [self._bar() for _ in range(4)]
        self.gyro = [_value_label() for _ in range(3)]
        self.acc = [_value_label() for _ in range(3)]

        row = 0
        if not imu_only:
            grid.addWidget(QLabel("EMG"), row, 0)
            grid.addWidget(self.emg, row, 1)
            row += 1
            grid.addWidget(QLabel("LoadCell"), row, 0)
            grid.addWidget(self.load_cell, row, 1, 1, 3)
            for i, text in enumerate(("Giới hạn ĐC1 trước", "Giới hạn ĐC1 sau", "Giới hạn ĐC2 trước", "Giới hạn ĐC2 sau")):
                row += 1
                grid.addWidget(QLabel(text), row, 0)
                grid.addWidget(self.hall[i], row, 1, 1, 3)
            row += 1
        for col, axis in enumerate("XYZ"):
            grid.addWidget(QLabel(axis, alignment=Qt.AlignRight), row, col + 1)
        row += 1
        grid.addWidget(QLabel("Gyro" + (" [dps]" if gyro_scale else " [raw]")), row, 0)
        for col, label in enumerate(self.gyro):
            grid.addWidget(label, row, col + 1)
        row += 1
        grid.addWidget(QLabel("Acc" + (" [g]" if acc_scale else " [raw]")), row, 0)
        for col, label in enumerate(self.acc):
            grid.addWidget(label, row, col + 1)
        row += 1
        self.st_sensor_code = QLabel("-")
        self.st_sensor_code.setToolTip("Mã lỗi do sub sensor tự báo (byte 11, CAN 0x1Ax byte 7)")
        grid.addWidget(QLabel("Lỗi sensor"), row, 0)
        grid.addWidget(self.st_sensor_code, row, 1, 1, 3)
        row += 1
        self.st_error = QLabel("-")
        self.st_error.setToolTip("Machine error: mã lỗi MCU phát hiện (ERROR_SENSOR_xxx), lỗi đầu tiên được giữ đến khi reset module")
        grid.addWidget(QLabel("Lỗi module"), row, 0)
        grid.addWidget(self.st_error, row, 1, 1, 3)

        self.info = QLabel()
        footer = QHBoxLayout()
        footer.addWidget(self.enable)
        footer.addStretch()
        footer.addWidget(self.info)

        # IMU values stored raw (LSB), shown in dps / g when the scale is known
        self.gyro_plot = TimePlot("Gyro", ("X", "Y", "Z"), COLORS_XYZ)
        self.acc_plot = TimePlot("Acc", ("X", "Y", "Z"), COLORS_XYZ)
        gyro_full = P.IMU_RAW_FULL * (gyro_scale or 1)
        acc_full = P.IMU_RAW_FULL * (acc_scale or 1)
        self.gyro_plot.set_scales((gyro_scale or 1,) * 3, "dps" if gyro_scale else "raw", (-gyro_full, gyro_full))
        self.acc_plot.set_scales((acc_scale or 1,) * 3, "g" if acc_scale else "raw", (-acc_full, acc_full))
        self.plots = (self.gyro_plot, self.acc_plot)
        charts = QHBoxLayout()
        charts.addWidget(self.gyro_plot)
        charts.addWidget(self.acc_plot)
        # EMG raw value (sub sensor only, 0xA5 has no EMG)
        self.emg_plot = None
        if not imu_only:
            self.emg_plot = TimePlot("EMG", ("EMG",), COLORS_EMG)
            self.emg_plot.set_scales((1,), "raw", (-P.EMG_RAW_MAX, P.EMG_RAW_MAX))
            self.plots += (self.emg_plot,)

        box = QVBoxLayout(self)
        box.addLayout(grid)
        if self.emg_plot is not None:
            box.addWidget(self.emg_plot)
        box.addLayout(charts)
        box.addLayout(footer)
        self.refresh_age(time.monotonic())

    @staticmethod
    def _bar() -> QProgressBar:
        bar = QProgressBar()
        bar.setRange(-100, 100)
        bar.setValue(0)
        bar.setFormat("%v")
        bar.setMaximumHeight(16)
        return bar

    def update_data(self, data: P.SubSensorData):
        """Per frame: only store the data and append to the charts (labels are updated by refresh_values)."""
        self.last_rx = time.monotonic()
        self.rx_count += 1
        self._error = data.error != 0 or data.sensor_code != 0
        self._latest = data
        t = plot_time()
        self.gyro_plot.append(t, data.gyro)
        self.acc_plot.append(t, data.acc)
        if self.emg_plot is not None:
            self.emg_plot.append(t, (data.emg,))

    def refresh_values(self):
        """Show the latest data, called by a GUI timer (setText per frame is too slow at high poll rate)."""
        data = self._latest
        if data is None:
            return
        self._latest = None
        self.emg.setText(str(data.emg))
        self.load_cell.setValue(max(-100, min(100, data.load_cell)))
        for bar, value in zip(self.hall, data.hall):
            bar.setValue(max(-100, min(100, value)))
        for label, value in zip(self.gyro, data.gyro):
            label.setText(self._imu_text(value, self._gyro_scale, 1))
        for label, value in zip(self.acc, data.acc):
            label.setText(self._imu_text(value, self._acc_scale, 3))
        self.st_error.setText(_error_html(data.error, P.sensor_error_text(data.error)))
        self.st_sensor_code.setText(_error_html(data.sensor_code, P.sub_sensor_code_text(data.sensor_code)))

    @staticmethod
    def _imu_text(raw: int, scale: float | None, decimals: int) -> str:
        return f"{raw * scale:.{decimals}f}\n({raw})" if scale else str(raw)

    def refresh_age(self, now: float):
        stale = self.last_rx is None or (now - self.last_rx) > STALE_SEC
        _set_style(self, STYLE_FAULT if self._error else STYLE_STALE if stale else STYLE_OK)
        self.info.setText(f"RX {self.rx_count} | {_age_text(self.last_rx, now)}")


class ParamSlider:
    """One motor control parameter: slider in USB raw value, spin box in physical unit."""

    def __init__(self, grid: QGridLayout, row: int, name: str, raw_min: int, raw_max: int, raw_full: int, phys_max: float, unit: str):
        self._k = phys_max / raw_full
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(raw_min, raw_max)
        self.slider.setPageStep(max(1, (raw_max - raw_min) // 40))
        self.slider.setMinimumWidth(160)

        self.spin = QDoubleSpinBox()
        self.spin.setDecimals(3)
        self.spin.setRange(raw_min * self._k, raw_max * self._k)
        self.spin.setSingleStep(self._k * max(1, (raw_max - raw_min) // 200))
        self.spin.setSuffix(f" {unit}" if unit else "")
        self.spin.setKeyboardTracking(False)
        self.spin.setMinimumWidth(105)

        self.raw = QLabel("0")
        self.raw.setMinimumWidth(48)
        self.raw.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

        zero = QPushButton("0")
        zero.setFixedWidth(26)
        zero.setToolTip("Về 0")
        zero.clicked.connect(lambda: self.slider.setValue(0))

        grid.addWidget(QLabel(name), row, 0)
        grid.addWidget(self.slider, row, 1)
        grid.addWidget(self.spin, row, 2)
        grid.addWidget(self.raw, row, 3)
        grid.addWidget(zero, row, 4)

        self.slider.valueChanged.connect(self._on_slider)
        self.spin.valueChanged.connect(self._on_spin)
        self._on_slider(self.slider.value())

    def value(self) -> int:
        return self.slider.value()

    def _on_slider(self, raw: int):
        self.spin.blockSignals(True)
        self.spin.setValue(raw * self._k)
        self.spin.blockSignals(False)
        self.raw.setText(str(raw))

    def _on_spin(self, phys: float):
        self.slider.setValue(round(phys / self._k))


class MotorPanel(QGroupBox):
    """Status (response) and control sliders (command) of one motor 0xB1..0xB6."""

    def __init__(self, spec: P.MotorSpec, parent=None):
        super().__init__(f"{spec.name}  (0x{spec.usb_id:02X}, {spec.kind})", parent)
        self.spec = spec
        self.last_rx = None
        self.rx_count = 0
        self._latest = None  # newest data not shown yet
        self._fault = False
        self._zero_pending = False

        # ---- status ------------------------------------------------------
        status = QGridLayout()
        self.st_pos = _value_label()
        self.st_vel = _value_label()
        self.st_tor = _value_label()
        self.st_fault = QLabel("-")
        for col, (text, label) in enumerate((("Vị trí", self.st_pos), ("Vận tốc", self.st_vel), ("Mômen", self.st_tor))):
            status.addWidget(QLabel(text, alignment=Qt.AlignCenter), 0, col)
            status.addWidget(label, 1, col)
        self.st_fault.setToolTip("Mã lỗi động cơ tự báo MOTOR_FAULT_xxx (App_CANMotor.h)")
        status.addWidget(QLabel("Mã lỗi:"), 2, 0)
        status.addWidget(self.st_fault, 2, 1, 1, 2)
        self.st_module_err = QLabel("-")
        self.st_module_err.setToolTip("Mã lỗi module phát hiện ERROR_MOTOR_xxx (App_Error.h): lỗi xác nhận đầu tiên (timeout CAN...), giữ đến khi reset module")
        status.addWidget(QLabel("Lỗi module:"), 3, 0)
        status.addWidget(self.st_module_err, 3, 1, 1, 2)
        self.st_hall = QLabel("-")
        self.st_hall.setToolTip("Giới hạn Hall của khớp (tab Giới hạn Hall): khi chạm, động cơ được giữ tại vị trí cuối cùng dưới giới hạn, lệnh vượt quá bị bỏ qua")
        status.addWidget(QLabel("Giới hạn Hall:"), 4, 0)
        status.addWidget(self.st_hall, 4, 1, 1, 2)

        # ---- control -----------------------------------------------------
        self.enable = QCheckBox("Đọc / gửi")
        self.enable.setChecked(True)
        self.enable.setToolTip("Bỏ chọn: không gửi frame cho động cơ này (cũng không đọc được trạng thái)")
        self.mode = QComboBox()
        for mode in (P.MOTOR_MODE_STOP, P.MOTOR_MODE_START, P.MOTOR_MODE_MIT, P.MOTOR_MODE_POSITION):
            self.mode.addItem(P.MOTOR_MODE_NAMES[mode], mode)
        zero_btn = QPushButton("Set zero")
        zero_btn.setToolTip("Gửi 1 lần mode 2 (Set zero point) ở lần đọc kế tiếp")
        zero_btn.clicked.connect(self.request_zero)
        reset_btn = QPushButton("Slider về 0")
        reset_btn.clicked.connect(self.reset_sliders)

        top = QHBoxLayout()
        top.addWidget(self.enable)
        top.addWidget(QLabel("Mode"))
        top.addWidget(self.mode)
        top.addWidget(zero_btn)
        top.addStretch()
        top.addWidget(reset_btn)

        grid = QGridLayout()
        s = spec
        pos_raw_limit = min(P.POS_RAW_FULL, math.floor(math.pi * P.POS_RAW_FULL / s.pos_max))
        self.pos = ParamSlider(
            grid, 0, "Position", -pos_raw_limit, pos_raw_limit, P.POS_RAW_FULL, s.pos_max, "rad"
        )
        self.vel = ParamSlider(grid, 1, "Velocity", P.S12_RAW_MIN, P.S12_RAW_MAX, P.S12_RAW_FULL, s.vel_max, "rad/s")
        self.kp = ParamSlider(grid, 2, "Kp", P.U12_RAW_MIN, P.U12_RAW_MAX, P.U12_RAW_FULL, s.kp_max, "")
        self.kd = ParamSlider(grid, 3, "Kd", P.U12_RAW_MIN, P.U12_RAW_MAX, P.U12_RAW_FULL, s.kd_max, "")
        self.tor = ParamSlider(grid, 4, "Torque", P.S12_RAW_MIN, P.S12_RAW_MAX, P.S12_RAW_FULL, s.tor_max, "Nm")
        grid.setColumnStretch(1, 1)

        self.info = QLabel()

        # feedback position / velocity / torque, stored raw and scaled by set_plot_unit()
        self.plot = TimePlot(f"Phản hồi {spec.name}", ("Vị trí", "Vận tốc", "Mômen"), COLORS_MOTOR)
        self.plots = (self.plot,)
        self.set_plot_unit(physical=True)

        box = QVBoxLayout(self)
        box.addLayout(status)
        box.addLayout(top)
        box.addLayout(grid)
        box.addWidget(self.plot)
        box.addWidget(self.info, alignment=Qt.AlignRight)
        self.refresh_age(time.monotonic())

    # ---- command ---------------------------------------------------------
    def request_zero(self):
        self._zero_pending = True

    def take_zero_request(self) -> bool:
        """True once after "Set zero" was pressed."""
        pending, self._zero_pending = self._zero_pending, False
        return pending

    def reset_sliders(self):
        for p in (self.pos, self.vel, self.kp, self.kd, self.tor):
            p.slider.setValue(0)

    def set_stop(self):
        self.mode.setCurrentIndex(self.mode.findData(P.MOTOR_MODE_STOP))

    def build_command(self, mode: int | None = None) -> bytes:
        """Motor frame with the current sliders, mode = selected mode when None."""
        mode = self.mode.currentData() if mode is None else mode
        return P.cmd_motor(self.spec.usb_id, mode, self.pos.value(), self.vel.value(), self.kp.value(), self.kd.value(), self.tor.value())

    # ---- status ----------------------------------------------------------
    def set_plot_unit(self, physical: bool):
        """physical: rad, rad/s, Nm on one axis; otherwise % of each full scale (curves are comparable)."""
        s = self.spec
        if physical:
            full = max(s.pos_max, s.vel_max, s.tor_max)
            self.plot.set_scales((s.pos_max / P.POS_RAW_FULL, s.vel_max / P.S12_RAW_FULL, s.tor_max / P.S12_RAW_FULL), "rad | rad/s | Nm", (-full, full))
        else:
            self.plot.set_scales((100 / P.POS_RAW_FULL, 100 / P.S12_RAW_FULL, 100 / P.S12_RAW_FULL), "% thang đo", (-100, 100))

    def update_status(self, st: P.MotorStatus):
        """Per frame: only store the status and append to the chart (labels are updated by refresh_values)."""
        self.last_rx = time.monotonic()
        self.rx_count += 1
        self._fault = st.fault
        self._latest = st
        self.plot.append(plot_time(), (st.pos, st.vel, st.tor))

    def refresh_values(self):
        """Show the latest status, called by a GUI timer."""
        st = self._latest
        if st is None:
            return
        self._latest = None
        s = self.spec
        self.st_pos.setText(f"{st.pos * s.pos_max / P.POS_RAW_FULL:.3f} rad\n({st.pos})")
        self.st_vel.setText(f"{st.vel * s.vel_max / P.S12_RAW_FULL:.3f} rad/s\n({st.vel})")
        self.st_tor.setText(f"{st.tor * s.tor_max / P.S12_RAW_FULL:.3f} Nm\n({st.tor})")
        self.st_fault.setText(_error_html(st.fault_code, P.fault_text(st.fault_code)))
        self.st_module_err.setText(_module_error_html(st.module_error))
        text = P.hall_state_text(st.hall_state)
        self.st_hall.setText(f"<b style='color:#e65100'>{text}</b>" if st.hall_state else text)

    def refresh_age(self, now: float):
        stale = self.last_rx is None or (now - self.last_rx) > STALE_SEC
        _set_style(self, STYLE_FAULT if self._fault else STYLE_STALE if stale else STYLE_OK)
        self.info.setText(f"RX {self.rx_count} | {_age_text(self.last_rx, now)}")


class HallLimitPage(QWidget):
    """Hall limits of the joints (0xC0): current |hall|, limit of each channel, state of the motor."""

    def __init__(self, on_read, on_save, parent=None):
        super().__init__(parent)
        self._current = {}  # (sensor id, channel 0..3) -> hall value
        self.limit_spins = {}  # channel index 0..15 -> QSpinBox
        self.cur_labels = {}  # channel index -> QLabel
        self.state_labels = {}  # motor id -> QLabel

        grid = QGridLayout()
        heads = ("Khớp", "Cảm biến", "Hall trước", "Giới hạn trước", "Hall sau", "Giới hạn sau", "Động cơ")
        for col, text in enumerate(heads):
            grid.addWidget(QLabel(f"<b>{text}</b>"), 0, col)
        for row, j in enumerate(P.HALL_JOINTS, start=1):
            grid.addWidget(QLabel(j.name), row, 0)
            grid.addWidget(QLabel(f"0x{j.sensor_id:02X} Hall {j.hall + 1} → 0x{j.motor_id:02X}"), row, 1)
            for cur_col, limit_col, ch_local, index, side in (
                (2, 3, j.hall * 2, j.ch_front, "trước"),
                (4, 5, j.hall * 2 + 1, j.ch_back, "sau"),
            ):
                cur = _value_label("-")
                spin = QSpinBox()
                spin.setRange(0, P.HALL_LIMIT_MAX)
                spin.setSuffix(" %")
                spin.setSpecialValueText("tắt")
                spin.setToolTip("Dừng khi |Hall| >= giá trị này (0 = không kiểm tra kênh này)")
                self.cur_labels[index] = cur
                self.limit_spins[index] = spin
                grid.addWidget(cur, row, cur_col)

                take = QPushButton("Lấy hiện tại")
                take.setToolTip(f"Chép |Hall| phía {side} đang đo vào ô giới hạn phía {side}")
                take.clicked.connect(
                    lambda _=False, jj=j, ch=ch_local, idx=index: self.take_current(jj, ch, idx)
                )
                limit_cell = QWidget()
                limit_layout = QHBoxLayout(limit_cell)
                limit_layout.setContentsMargins(0, 0, 0, 0)
                limit_layout.addWidget(spin)
                limit_layout.addWidget(take)
                grid.addWidget(limit_cell, row, limit_col)
            state = QLabel("-")
            self.state_labels[j.motor_id] = state
            grid.addWidget(state, row, 6)
        grid.setColumnStretch(7, 1)

        read_btn = QPushButton("Đọc từ module")
        read_btn.clicked.connect(on_read)
        save_btn = QPushButton("Lưu vào flash")
        save_btn.setToolTip("Gửi 0xC0: module lưu 16 giới hạn vào flash. Module phải ở STOP hoặc STARTUP")
        save_btn.clicked.connect(on_save)
        self.result = QLabel("-")
        buttons = QHBoxLayout()
        buttons.addWidget(read_btn)
        buttons.addWidget(save_btn)
        buttons.addWidget(self.result, 1)

        note = QLabel(
            "Cách đặt giới hạn: RUN, để động cơ ở STOP và đưa khớp từ từ tới từng vị trí giới hạn. Bấm riêng "
            "<b>Lấy hiện tại</b> ở cột trước hoặc sau để điền giới hạn phía đó (hoặc nhập số). Sau đó gửi STOP "
            "rồi bấm <b>Lưu vào flash</b>.<br>"
            "Khi |Hall| của khớp đạt giới hạn, module giữ động cơ ở vị trí cuối cùng dưới giới hạn; phần lệnh vượt quá "
            "(vị trí, vận tốc, mômen theo chiều đó) bị bỏ qua. Lệnh quay vào trong được thực hiện bình thường."
        )
        note.setWordWrap(True)
        note.setStyleSheet("color: gray;")

        box = QVBoxLayout(self)
        box.addLayout(grid)
        box.addLayout(buttons)
        box.addWidget(note)
        box.addStretch()

    def update_hall(self, sensor_id: int, hall: tuple):
        for ch in range(4):
            self._current[(sensor_id, ch)] = hall[ch]
            index = (sensor_id - 0xA1) * 4 + ch
            if index in self.cur_labels:
                self.cur_labels[index].setText(f"{hall[ch]} %")

    def update_motor_state(self, motor_id: int, state: int):
        label = self.state_labels.get(motor_id)
        if label is not None:
            text = P.hall_state_text(state)
            label.setText(f"<b style='color:#e65100'>{text}</b>" if state else text)

    def take_current(self, joint: P.HallJoint, ch_local: int, index: int):
        value = self._current.get((joint.sensor_id, ch_local))
        if value is not None:
            self.limit_spins[index].setValue(min(abs(value), P.HALL_LIMIT_MAX))

    def limits(self) -> list:
        """16 limits, channels without a joint (hall 2 of the hips) = 0."""
        return [self.limit_spins[i].value() if i in self.limit_spins else 0 for i in range(P.HALL_LIMIT_CH_NUM)]

    def set_limits(self, limits):
        for i, spin in self.limit_spins.items():
            spin.setValue(limits[i])

    def set_result(self, text: str, ok: bool):
        self.result.setText(f"<b style='color:{'#2e7d32' if ok else '#c62828'}'>{text}</b>")
