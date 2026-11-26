"""Main window: COM connection, module mode (0xF0), polling of sub sensors / motors, charts, log."""
import os
import sys
import time
from datetime import datetime

import serial
from PyQt5.QtCore import QDateTime, Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDateTimeEdit,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from . import protocol as P
from .file_log import FileLog
from .plots import plot_time
from .serial_link import SerialLink, available_ports
from .widgets import HallLimitPage, MotorPanel, SubSensorPanel

POLL_PUSH_MS = 20  # slider / mode changes reach the polling thread within this time
POLL_DEFAULT_MS = 3  # 11 devices -> each device (chart) gets a new point every ~33 ms
PLOT_REFRESH_MS = 33  # ~30 redraws per second
VALUE_REFRESH_MS = 100  # panel text values

STATE_COLORS = {"STARTUP": "#1565c0", "RUN": "#2e7d32", "STOP": "#ef6c00", "ERROR": "#c62828"}

# force reset: the module resets 200 ms after the command, USB is enumerated again
RESET_CLOSE_MS = 300  # close the port after the module has answered
RESET_RECONNECT_MS = 500  # retry period of reconnect
RESET_RECONNECT_TIMEOUT_S = 10.0


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Exoskeleton USB-CAN Test")
        self.resize(1280, 860)

        self.link = SerialLink(self)
        self.link.frame_received.connect(self.on_frame)
        self.link.raw_rx.connect(lambda b: self.log_raw("RX", b))
        self.link.raw_tx.connect(self.on_tx)
        self.link.lost.connect(self.link.close)
        self.link.closed.connect(self.on_closed)

        self.cnt = dict(tx=0, rx=0, sum_err=0, nak=0)
        self.sensor_panels = {sid: SubSensorPanel(sid, name) for sid, name in P.SUB_SENSORS if sid != P.BACK_SENSOR_ID}
        self.sensor_panels[P.BACK_SENSOR_ID] = SubSensorPanel(
            P.BACK_SENSOR_ID, dict(P.SUB_SENSORS)[P.BACK_SENSOR_ID], imu_only=True, gyro_scale=P.BACK_GYRO_DPS_PER_LSB, acc_scale=P.BACK_ACC_G_PER_LSB
        )
        self.motor_panels = {m.usb_id: MotorPanel(m) for m in P.MOTORS}
        self._last_error = {}  # frame id -> last error code, to log changes
        self.file_log = FileLog()
        self._reset_port = None  # COM port to reopen after force reset, None: no reset in progress
        self._reset_deadline = 0.0
        self.reconnect_timer = QTimer(self)
        self.reconnect_timer.timeout.connect(self.try_reconnect)

        central = QWidget()
        layout = QVBoxLayout(central)
        layout.addLayout(self._build_connection_bar())
        top = QHBoxLayout()
        top.addWidget(self._build_mode_box(), 3)
        top.addWidget(self._build_poll_box(), 2)
        top.addWidget(self._build_plot_box(), 2)
        layout.addLayout(top)
        layout.addWidget(self._build_tabs(), 1)
        self.setCentralWidget(central)
        self.counter_label = QLabel()
        self.statusBar().addPermanentWidget(self.counter_label)

        # polling frames are sent by the serial link thread; GUI only refreshes the frame list
        self.poll_push_timer = QTimer(self)
        self.poll_push_timer.timeout.connect(self.push_poll_frames)
        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self.refresh_ui)
        self.ui_timer.start(200)
        # panel values (text) are refreshed by timer, not per frame: keeps per-frame work cheap at high poll rate
        self.value_timer = QTimer(self)
        self.value_timer.timeout.connect(self.refresh_values)
        self.value_timer.start(VALUE_REFRESH_MS)
        # precise timer: the coarse Windows timer turns 33 ms into ~47 ms
        self.plot_timer = QTimer(self)
        self.plot_timer.setTimerType(Qt.PreciseTimer)
        self.plot_timer.timeout.connect(self.redraw_plots)
        self.plot_timer.start(PLOT_REFRESH_MS)

        self.refresh_ports()
        self.set_connected(False)
        self.refresh_ui()

    # ======================================================================
    # UI build
    # ======================================================================
    def _build_connection_bar(self):
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(320)
        refresh = QPushButton("Làm mới")
        refresh.clicked.connect(self.refresh_ports)
        self.connect_btn = QPushButton("Kết nối")
        self.connect_btn.clicked.connect(self.toggle_connection)
        self.conn_label = QLabel()

        bar = QHBoxLayout()
        bar.addWidget(QLabel("COM port:"))
        bar.addWidget(self.port_combo)
        bar.addWidget(refresh)
        bar.addWidget(self.connect_btn)
        bar.addWidget(self.conn_label)
        bar.addStretch()
        return bar

    def _build_mode_box(self):
        box = QGroupBox("Chế độ module (0xF0)")
        self.state_label = QLabel("?")
        font = QFont()
        font.setPointSize(16)
        font.setBold(True)
        self.state_label.setFont(font)
        self.state_label.setMinimumWidth(130)
        self.state_label.setAlignment(Qt.AlignCenter)

        self.use_now = QCheckBox("Dùng giờ hiện tại")
        self.use_now.setChecked(True)
        self.date_edit = QDateTimeEdit(QDateTime.currentDateTime())
        self.date_edit.setDisplayFormat("yyyy-MM-dd HH:mm:ss")
        self.date_edit.setEnabled(False)
        self.use_now.toggled.connect(lambda on: self.date_edit.setEnabled(not on))

        btn_run = QPushButton("RUN (kích hoạt)")
        btn_run.clicked.connect(lambda: self.send_active(P.REQ_RUN))
        btn_stop = QPushButton("STOP")
        btn_stop.clicked.connect(lambda: self.send_active(P.REQ_STOP))
        btn_startup = QPushButton("STARTUP")
        btn_startup.setToolTip("Chỉ được chấp nhận khi module đang STOP và mọi động cơ đã dừng")
        btn_startup.clicked.connect(lambda: self.send_active(P.REQ_STARTUP))
        btn_reset = QPushButton("FORCE RESET")
        btn_reset.setStyleSheet("QPushButton { background:#6a1b9a; color:white; font-weight:bold; padding:6px; }")
        btn_reset.setToolTip("0xFE: module dừng động cơ / subsensor rồi khởi động lại (xóa lỗi, về STARTUP). Ứng dụng tự kết nối lại.")
        btn_reset.clicked.connect(self.force_reset)
        btn_boot = QPushButton("BOOTLOADER (DFU)")
        btn_boot.setToolTip("0xFE khóa 0xB0: module dừng động cơ / subsensor rồi vào bootloader USB DFU của ST để nạp firmware bằng STM32CubeProgrammer")
        btn_boot.clicked.connect(self.enter_bootloader)
        self.mode_buttons = (btn_run, btn_stop, btn_startup, btn_reset, btn_boot)

        grid = QGridLayout(box)
        grid.addWidget(QLabel("Trạng thái:"), 0, 0)
        grid.addWidget(self.state_label, 0, 1)
        grid.addWidget(self.use_now, 0, 2)
        grid.addWidget(self.date_edit, 0, 3)
        grid.addWidget(btn_run, 1, 0)
        grid.addWidget(btn_stop, 1, 1)
        grid.addWidget(btn_startup, 1, 2)
        grid.addWidget(btn_reset, 1, 3)
        note = QLabel("Trạng thái chỉ cập nhật khi module phản hồi lệnh 0xF0.")
        note.setStyleSheet("color: gray;")
        grid.addWidget(note, 2, 0, 1, 3)
        grid.addWidget(btn_boot, 2, 3)
        return box

    def _build_poll_box(self):
        box = QGroupBox("Đọc tuần tự (master → slave)")
        self.poll_enable = QCheckBox("Tự động đọc")
        self.poll_enable.toggled.connect(lambda _: self.update_poll_timer())
        self.poll_interval = QSpinBox()
        self.poll_interval.setRange(2, 1000)
        self.poll_interval.setValue(POLL_DEFAULT_MS)
        self.poll_interval.setSuffix(" ms / frame")
        self.poll_interval.valueChanged.connect(lambda _: self.update_poll_timer())
        self.poll_sensors = QCheckBox("Subsensor (0xA1–A5)")
        self.poll_sensors.setChecked(True)
        self.poll_motors = QCheckBox("Motor (0xB1–B6)")
        self.poll_motors.setChecked(True)
        self.cycle_label = QLabel()
        self.cycle_label.setStyleSheet("color: gray;")
        for w in (self.poll_sensors, self.poll_motors):
            w.toggled.connect(lambda _: self.refresh_ui())

        grid = QGridLayout(box)
        grid.addWidget(self.poll_enable, 0, 0)
        grid.addWidget(self.poll_interval, 0, 1)
        grid.addWidget(self.poll_sensors, 1, 0)
        grid.addWidget(self.poll_motors, 1, 1)
        grid.addWidget(self.cycle_label, 2, 0, 1, 2)
        return box

    def _build_plot_box(self):
        box = QGroupBox("Biểu đồ")
        self.plot_show = QCheckBox("Hiện biểu đồ")
        self.plot_show.setChecked(True)
        self.plot_show.toggled.connect(self.show_plots)
        self.plot_pause = QCheckBox("Tạm dừng")
        self.plot_pause.setToolTip("Dừng cuộn để xem lại; khi tạm dừng có thể kéo / zoom trục thời gian bằng chuột")
        self.plot_pause.toggled.connect(self.pause_plots)
        self.plot_window = QSpinBox()
        self.plot_window.setRange(2, 600)
        self.plot_window.setValue(2)
        self.plot_window.setSuffix(" s")
        self.plot_unit = QComboBox()
        self.plot_unit.addItem("Giá trị vật lý", True)
        self.plot_unit.addItem("% thang đo", False)
        self.plot_unit.setToolTip("Đơn vị trục Y của biểu đồ động cơ")
        self.plot_unit.currentIndexChanged.connect(lambda _: self.set_motor_plot_unit())
        clear = QPushButton("Xóa dữ liệu")
        clear.clicked.connect(self.clear_plots)
        reset_y = QPushButton("Đặt lại trục Y")
        reset_y.setToolTip("Trục Y cố định theo thang đo đầy đủ, chỉ đổi khi người dùng lăn chuột / kéo trên trục Y. Nút này trả về thang mặc định")
        reset_y.clicked.connect(self.reset_plots_y)

        grid = QGridLayout(box)
        grid.addWidget(self.plot_show, 0, 0)
        grid.addWidget(self.plot_pause, 0, 1)
        grid.addWidget(QLabel("Khoảng hiển thị"), 1, 0)
        grid.addWidget(self.plot_window, 1, 1)
        grid.addWidget(QLabel("Trục Y động cơ"), 2, 0)
        grid.addWidget(self.plot_unit, 2, 1)
        grid.addWidget(reset_y, 3, 0)
        grid.addWidget(clear, 3, 1)
        return box

    def _build_tabs(self):
        tabs = QTabWidget()

        # motors: column 0 = right leg, column 1 = left leg
        motor_page = QWidget()
        grid = QGridLayout(motor_page)
        for i, spec in enumerate(P.MOTORS):
            grid.addWidget(self.motor_panels[spec.usb_id], i % 3, i // 3)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(motor_page)
        tabs.addTab(scroll, "Motor")

        # column 0 = right leg, column 1 = left leg, back IMU below over both columns
        sensor_page = QWidget()
        grid = QGridLayout(sensor_page)
        for i, sid in enumerate(P.SUB_SENSOR_IDS[:4]):
            grid.addWidget(self.sensor_panels[sid], i % 2, i // 2)
        grid.addWidget(self.sensor_panels[P.BACK_SENSOR_ID], 2, 0, 1, 2)
        grid.setRowStretch(3, 1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(sensor_page)
        tabs.addTab(scroll, "Subsensor")

        self.hall_page = HallLimitPage(self.read_hall_limit, self.save_hall_limit)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.hall_page)
        tabs.addTab(scroll, "Giới hạn Hall")

        log_page = QWidget()
        v = QVBoxLayout(log_page)
        opts = QHBoxLayout()
        self.log_raw_cb = QCheckBox("Hiện byte thô TX/RX")
        clear = QPushButton("Xóa log")
        self.file_log_btn = QPushButton("Ghi file .log")
        self.file_log_btn.setCheckable(True)
        self.file_log_btn.setToolTip("Ghi mọi frame TX/RX (hex + giải mã) và thông báo vào file .log")
        self.file_log_btn.toggled.connect(self.toggle_file_log)
        self.file_log_label = QLabel()
        self.file_log_label.setStyleSheet("color: gray;")
        opts.addWidget(self.log_raw_cb)
        opts.addWidget(self.file_log_btn)
        opts.addWidget(self.file_log_label)
        opts.addStretch()
        opts.addWidget(clear)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(5000)
        self.log_view.setFont(QFont("Consolas", 9))
        clear.clicked.connect(self.log_view.clear)
        v.addLayout(opts)
        v.addWidget(self.log_view)
        tabs.addTab(log_page, "Log")
        return tabs

    # ======================================================================
    # Connection
    # ======================================================================
    def refresh_ports(self):
        current = self.port_combo.currentData()
        self.port_combo.clear()
        for device, desc in available_ports():
            self.port_combo.addItem(f"{device}  –  {desc}", device)
        index = self.port_combo.findData(current)
        if index >= 0:
            self.port_combo.setCurrentIndex(index)

    def toggle_connection(self):
        if self.link.is_open:
            self.link.close()
            return
        port = self.port_combo.currentData()
        if not port:
            QMessageBox.warning(self, "COM port", "Không tìm thấy COM port nào.")
            return
        try:
            self.link.open(port)
        except serial.SerialException as e:
            QMessageBox.critical(self, "COM port", f"Không mở được {port}:\n{e}")
            return
        self.log(f"Đã kết nối {port}")
        self.set_connected(True)

    def on_closed(self, reason: str):
        self.set_connected(False)
        if self._reset_port is not None:
            # expected: the module resets and USB is enumerated again
            self.log(f"Module đang reset, chờ {self._reset_port} xuất hiện lại để tự kết nối...")
            self.reconnect_timer.start(RESET_RECONNECT_MS)
            return
        self.log(f"Đã ngắt kết nối. {reason}".strip())
        if reason:
            QMessageBox.warning(self, "COM port", reason)

    def try_reconnect(self):
        """After force reset: reopen the same COM port when it is enumerated again."""
        port = self._reset_port
        if port is None:
            self.reconnect_timer.stop()
            return
        if time.monotonic() > self._reset_deadline:
            self.reconnect_timer.stop()
            self._reset_port = None
            self.log(f"Không kết nối lại được {port} sau {RESET_RECONNECT_TIMEOUT_S:.0f} s")
            QMessageBox.warning(self, "Force reset", f"Không kết nối lại được {port}. Kiểm tra module rồi bấm Kết nối.")
            return
        if port not in (device for device, _ in available_ports()):
            return
        try:
            self.link.open(port)
        except serial.SerialException:
            return  # port is not ready yet, retry
        self.reconnect_timer.stop()
        self._reset_port = None
        self.refresh_ports()
        self.log(f"Đã kết nối lại {port} sau reset")
        self.set_connected(True)

    def set_connected(self, connected: bool):
        self.connect_btn.setText("Ngắt kết nối" if connected else "Kết nối")
        self.port_combo.setEnabled(not connected)
        self.conn_label.setText("● Đã kết nối" if connected else "○ Chưa kết nối")
        self.conn_label.setStyleSheet("color:#2e7d32;" if connected else "color:gray;")
        for b in self.mode_buttons:
            b.setEnabled(connected)
        if not connected:
            # module state is unknown until next 0xF0 response (module may reset)
            self.state_label.setText("?")
            self.state_label.setStyleSheet("color: gray;")
        self.update_poll_timer()

    # ======================================================================
    # Commands
    # ======================================================================
    def send(self, frame: bytes) -> bool:
        return self.link.write(frame)

    def send_active(self, request: int):
        when = datetime.now() if self.use_now.isChecked() else self.date_edit.dateTime().toPyDateTime()
        names = {P.REQ_STOP: "STOP", P.REQ_RUN: "RUN", P.REQ_STARTUP: "STARTUP"}
        self.log(f"TX 0xF0 yêu cầu {names[request]}, ngày {when:%y-%m-%d %H:%M:%S}")
        self.send(P.cmd_active(request, when))

    def force_reset(self):
        port = self.port_combo.currentData()
        answer = QMessageBox.question(
            self,
            "Force reset",
            "Module sẽ dừng mọi động cơ / subsensor rồi khởi động lại.\n"
            "Lỗi đang giữ (ERROR) được xóa, module về STARTUP và cần gửi lại RUN.\n\nTiếp tục?",
        )
        if answer != QMessageBox.Yes:
            return
        self.log("TX 0xFE FORCE RESET")
        if not self.send(P.cmd_force_reset()):
            return
        for panel in self.motor_panels.values():
            panel.set_stop()
        self._reset_port = port
        self._reset_deadline = time.monotonic() + RESET_RECONNECT_TIMEOUT_S
        # the port may not report an error when USB disappears: close it ourselves
        QTimer.singleShot(RESET_CLOSE_MS, self.link.close)

    def enter_bootloader(self):
        answer = QMessageBox.question(
            self,
            "Bootloader",
            "Module sẽ dừng mọi động cơ / subsensor rồi khởi động vào bootloader USB DFU của ST.\n"
            "COM port sẽ biến mất. Nạp firmware bằng STM32CubeProgrammer (cổng USB), xem ../CANable_STM32F072C8/doc/BOOTLOADER_USB.md.\n\nTiếp tục?",
        )
        if answer != QMessageBox.Yes:
            return
        self.log("TX 0xFE vào BOOTLOADER (USB DFU)")
        if not self.send(P.cmd_force_reset(bootloader=True)):
            return
        for panel in self.motor_panels.values():
            panel.set_stop()
        # no reconnect: the module is a DFU device until it is programmed / reset
        QTimer.singleShot(RESET_CLOSE_MS, self.link.close)

    def read_hall_limit(self):
        self.log("TX 0xC0 đọc giới hạn Hall")
        self.send(P.cmd_hall_limit_read())

    def save_hall_limit(self):
        limits = self.hall_page.limits()
        answer = QMessageBox.question(
            self,
            "Lưu giới hạn Hall",
            "Lưu giới hạn Hall vào flash của module?\n\n"
            + "\n".join(f"{j.name}: trước {limits[j.ch_front] or 'tắt'}, sau {limits[j.ch_back] or 'tắt'}" for j in P.HALL_JOINTS)
            + "\n\nModule phải ở STOP hoặc STARTUP (không lưu khi RUN).",
        )
        if answer != QMessageBox.Yes:
            return
        self.log(f"TX 0xC0 lưu giới hạn Hall {limits}")
        self.send(P.cmd_hall_limit_write(limits))

    def update_poll_timer(self):
        if self.link.is_open and self.poll_enable.isChecked():
            self.push_poll_frames()
            self.link.start_poll(self.poll_interval.value())
            self.poll_push_timer.start(POLL_PUSH_MS)
        else:
            self.poll_push_timer.stop()
            self.link.stop_poll()
        self.refresh_ui()

    def poll_targets(self) -> list:
        """Frames are sent one by one (firmware USB queue holds 12 frames)."""
        targets = []
        if self.poll_sensors.isChecked():
            targets += [p for p in self.sensor_panels.values() if p.enable.isChecked()]
        if self.poll_motors.isChecked():
            targets += [p for p in self.motor_panels.values() if p.enable.isChecked()]
        return targets

    def push_poll_frames(self):
        """Give the current frames (enabled devices, slider values) to the polling thread."""
        frames = []
        for panel in self.poll_targets():
            if isinstance(panel, SubSensorPanel):
                frames.append(P.cmd_sub_sensor_read(panel.sensor_id))
                continue
            frames.append(panel.build_command())
            if panel.take_zero_request():
                self.link.send_once(panel.build_command(P.MOTOR_MODE_ZERO))
        self.link.set_poll_frames(frames)

    # ======================================================================
    # Responses
    # ======================================================================
    def on_tx(self, frame: bytes):
        self.cnt["tx"] += 1
        self.log_raw("TX", frame)
        if self.file_log.is_open:
            self.file_log.write("TX", frame, P.describe_tx(frame))

    def on_frame(self, frame: P.Frame):
        self.cnt["rx"] += 1
        if self.file_log.is_open:
            self.file_log.write("RX", frame.raw, P.describe_rx(frame))
        fid = frame.frame_id
        if not frame.checksum_ok:
            self.cnt["sum_err"] += 1
            self.log(f"Sai checksum: {frame.raw.hex(' ').upper()}")
            return
        try:
            if fid in self.motor_panels:
                status = P.decode_motor_status(frame.payload)
                self.motor_panels[fid].update_status(status)
                self.log_error_change(fid, status.fault_code, P.fault_text)
                self.log_error_change((fid, "module"), status.module_error, P.motor_module_error_text)
                self.log_error_change((fid, "hall"), status.hall_state, P.hall_state_text)
                self.hall_page.update_motor_state(fid, status.hall_state)
            elif fid in self.sensor_panels:
                data = P.decode_sub_sensor(frame.payload)
                self.sensor_panels[fid].update_data(data)
                self.log_error_change(fid, data.error, P.sensor_error_text)
                self.log_error_change((fid, "sensor"), data.sensor_code, P.sub_sensor_code_text)
                if fid != P.BACK_SENSOR_ID:
                    self.hall_page.update_hall(fid, data.hall)
            elif fid == P.ID_ACTIVE:
                state = P.STATE_NAMES.get(frame.payload[0], f"0x{frame.payload[0]:02X}")
                self.state_label.setText(state)
                self.state_label.setStyleSheet(f"color:{STATE_COLORS.get(state, 'black')};")
                self.log(f"RX 0xF0 trạng thái = {state}")
            elif fid == P.ID_NAK:
                self.cnt["nak"] += 1
                self.log("RX NAK (0x15): lệnh bị từ chối – sai frame/checksum, hoặc ngày giờ không hợp lệ (0xF0)")
            elif fid == P.ID_FORCE_RESET:
                self.log("RX 0xFE: module xác nhận, sẽ reset sau 200 ms")
            elif fid == P.ID_HALL_LIMIT:
                result, limits = P.decode_hall_limit(frame.payload)
                text = P.HALL_RESULT_TEXT.get(result, f"mã 0x{result:02X}")
                self.hall_page.set_limits(limits)
                self.hall_page.set_result(f"{text} (giới hạn đang dùng đã hiện trong bảng)", result == 0)
                self.log(f"RX 0xC0 giới hạn Hall: {text} {list(limits)}")
            elif fid == P.ID_ACK:
                self.log("RX ACK (0x06)")
            elif fid == P.ID_CAN_MESSAGE:
                self.log(f"RX {P.decode_can_message(frame.data)}")
            else:
                self.log(f"RX ID 0x{fid:02X} không xác định: {frame.raw.hex(' ').upper()}")
        except (ValueError, IndexError) as e:
            self.log(f"Frame 0x{fid:02X} lỗi dữ liệu ({e}): {frame.raw.hex(' ').upper()}")

    def log_error_change(self, key, code: int, to_text):
        """key: frame id, or (frame id, "module") for the error flag detected by the module."""
        if self._last_error.get(key, 0) != code:
            fid, kind = (key, "mã lỗi") if isinstance(key, int) else (key[0], {"module": "lỗi module", "sensor": "lỗi sensor", "hall": "giới hạn Hall"}[key[1]])
            self.log(f"0x{fid:02X} {kind} 0x{code:02X}: {to_text(code) if code else 'hết lỗi'}")
        self._last_error[key] = code

    # ======================================================================
    # Charts
    # ======================================================================
    def all_plots(self):
        for panel in (*self.motor_panels.values(), *self.sensor_panels.values()):
            yield from panel.plots

    def refresh_values(self):
        for panel in (*self.motor_panels.values(), *self.sensor_panels.values()):
            panel.refresh_values()

    def redraw_plots(self):
        if self.plot_pause.isChecked():
            return
        now = plot_time()
        window = self.plot_window.value()
        for plot in self.all_plots():
            plot.redraw(now, window)

    def show_plots(self, show: bool):
        for plot in self.all_plots():
            plot.setVisible(show)

    def pause_plots(self, paused: bool):
        for plot in self.all_plots():
            plot.set_frozen(paused)

    def reset_plots_y(self):
        for plot in self.all_plots():
            plot.reset_y()

    def clear_plots(self):
        for plot in self.all_plots():
            plot.clear_data()

    def set_motor_plot_unit(self):
        for panel in self.motor_panels.values():
            panel.set_plot_unit(self.plot_unit.currentData())

    # ======================================================================
    # Log / periodic UI
    # ======================================================================
    def log(self, text: str):
        self.log_view.appendPlainText(f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {text}")
        self.file_log.write("INFO", text=text)

    def toggle_file_log(self, on: bool):
        if not on:
            if self.file_log.is_open:
                self.log(f"Dừng ghi file: {self.file_log.path}")
                self.file_log.close()
            self.file_log_btn.setText("Ghi file .log")
            self.refresh_file_log_label()
            return
        folder = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs")
        os.makedirs(folder, exist_ok=True)
        default = os.path.join(folder, f"exo_usb_{datetime.now():%Y%m%d_%H%M%S}.log")
        path, _ = QFileDialog.getSaveFileName(self, "Ghi log giao tiếp USB", default, "Log (*.log);;Tất cả (*)")
        if not path:
            self._set_file_log_btn(False)
            return
        try:
            port = self.port_combo.currentData() if self.link.is_open else "chưa kết nối"
            self.file_log.open(path, header=f"COM port: {port}")
        except OSError as e:
            QMessageBox.critical(self, "Ghi file log", f"Không tạo được file:\n{e}")
            self._set_file_log_btn(False)
            return
        self.file_log_btn.setText("■ Dừng ghi file")
        self.log(f"Bắt đầu ghi file: {path}")

    def _set_file_log_btn(self, checked: bool):
        self.file_log_btn.blockSignals(True)
        self.file_log_btn.setChecked(checked)
        self.file_log_btn.blockSignals(False)

    def refresh_file_log_label(self):
        if self.file_log.is_open:
            self.file_log.flush()
            self.file_log_label.setText(f"{os.path.basename(self.file_log.path)} – {self.file_log.lines} dòng")
            self.file_log_label.setStyleSheet("color:#c62828;")
        else:
            self.file_log_label.setText("")

    def log_raw(self, direction: str, data: bytes):
        if self.log_raw_cb.isChecked():
            self.log(f"{direction} {data.hex(' ').upper()}")

    def refresh_ui(self):
        now = time.monotonic()
        for panel in (*self.sensor_panels.values(), *self.motor_panels.values()):
            panel.refresh_age(now)
        c = self.cnt
        self.counter_label.setText(f"TX {c['tx']}  |  RX {c['rx']}  |  Sai checksum {c['sum_err']}  |  NAK {c['nak']}")
        self.refresh_file_log_label()
        n = len(self.poll_targets())
        self.cycle_label.setText(f"{n} thiết bị → mỗi thiết bị được đọc mỗi ~{n * self.poll_interval.value()} ms")

    def closeEvent(self, event):
        self.reconnect_timer.stop()
        self._reset_port = None
        self.poll_push_timer.stop()
        self.link.stop_poll()
        self.plot_timer.stop()
        self.value_timer.stop()
        self.link.close()
        self.file_log.close()
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
