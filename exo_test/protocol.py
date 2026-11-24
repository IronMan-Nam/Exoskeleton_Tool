"""Exoskeleton USB-CDC frame protocol.

Source of truth: Document/SystemDesign.docx ("Dữ liệu giao tiếp") and firmware
CANable_STM32F072C8/Core/Src/App_USBCmd.c.

Frame (PC <-> module):
    byte 0      ID
    byte 1, 2   reserved (0x00)
    byte 3      N = number of data bytes, checksum included
    byte 4..    data[0 .. N-2]
    byte N+3    checksum = XOR(sum(byte 3 .. N+2), 0xFF)

Multi-byte values are little-endian (STM32 struct layout).
"""
import struct
from dataclasses import dataclass, field
from datetime import datetime

HEADER_LEN = 4

# ---------------------------------------------------------------------------
# Frame IDs
# ---------------------------------------------------------------------------
ID_ACK = 0x06
ID_NAK = 0x15
ID_CAN_MESSAGE = 0x80  # CAN frame bridged to USB (module in STARTUP state)
ID_ACTIVE = 0xF0
ID_FORCE_RESET = 0xFE  # software reset of the module (App_USBCmd.c cmd_force_reset)
FORCE_RESET_KEY = 0xA5  # key byte, firmware ignores the command without it
FORCE_RESET_KEY_BOOT = 0xB0  # key byte: reset into the ST bootloader (USB DFU) to program the firmware

# sub sensor boxes, order = EM_SUB_SEN_UNIT1..4, then the IMU on the module (back)
BACK_SENSOR_ID = 0xA5
SUB_SENSORS = (
    (0xA1, "Hông phải"),
    (0xA2, "Gối phải"),
    (0xA3, "Hông trái"),
    (0xA4, "Gối trái"),
    (BACK_SENSOR_ID, "Lưng – IMU trên module"),
)
# 0xA5: only gyro / acc are valid (bytes 4..11 = 0x00), LSM6DSV config in App_IMU.c: gyro ±2000 dps, acc ±2 g
BACK_GYRO_DPS_PER_LSB = 0.070
BACK_ACC_G_PER_LSB = 0.000061
SUB_SENSOR_IDS = tuple(i for i, _ in SUB_SENSORS)
SUB_SENSOR_DATA_LEN = 33  # EM_SUB_SEN_DATA_NUM: 32 data bytes + error code
SUB_SENSOR_ERROR_INDEX = 32  # EM_SUB_SEN_DATA_FAULT: machine error (detected by the module)
SUB_SENSOR_CODE_INDEX = 7  # EM_SUB_SEN_DATA_SENSOR_CODE: error reported by the sub sensor (CAN 0x1Ax byte 7)

# ---------------------------------------------------------------------------
# Module state (0xF0)
# ---------------------------------------------------------------------------
REQ_STOP = 0x00
REQ_RUN = 0x01
REQ_STARTUP = 0x02

STATE_NAMES = {0: "STARTUP", 1: "RUN", 2: "STOP", 3: "ERROR"}

# ---------------------------------------------------------------------------
# Motors
# ---------------------------------------------------------------------------
MOTOR_MODE_STOP = 0
MOTOR_MODE_START = 1
MOTOR_MODE_ZERO = 2
MOTOR_MODE_MIT = 3
MOTOR_MODE_POSITION = 4  # read current position only
MOTOR_MODE_NAMES = {MOTOR_MODE_STOP: "STOP", MOTOR_MODE_START: "START", MOTOR_MODE_ZERO: "SET ZERO", MOTOR_MODE_MIT: "MIT", MOTOR_MODE_POSITION: "GET POS"}

# USB value range of control / status parameters
POS_RAW_MIN, POS_RAW_MAX, POS_RAW_FULL = -32768, 32767, 32768
S12_RAW_MIN, S12_RAW_MAX, S12_RAW_FULL = -2048, 2048, 2048  # velocity, torque
U12_RAW_MIN, U12_RAW_MAX, U12_RAW_FULL = 0, 4096, 4096  # Kp, Kd

# full scale of sub sensor values (default fixed y range of the charts)
IMU_RAW_FULL = 32768  # gyro / acc int16
EMG_RAW_MAX = 10000  # SystemDesign.docx: EMG -10000 ~ 10000


@dataclass(frozen=True)
class MotorSpec:
    usb_id: int
    name: str
    kind: str  # "Motor4" (hip / knee) or "Motor2" (ankle)
    pos_max: float  # rad
    vel_max: float  # rad/s
    kp_max: float
    kd_max: float
    tor_max: float  # Nm


# Motor4: default limits from SystemDesign.docx (hip / knee motor)
# Motor2: MOTOR2_xxx_MAX in App_CANMotor2.h (ankle motor)
_M4 = dict(kind="Motor4", pos_max=95.5, vel_max=45.0, kp_max=500.0, kd_max=5.0, tor_max=18.0)
_M2 = dict(kind="Motor2", pos_max=12.5, vel_max=65.0, kp_max=500.0, kd_max=5.0, tor_max=2.16)

MOTORS = (
    MotorSpec(0xB1, "Hông phải", **_M4),
    MotorSpec(0xB2, "Gối phải", **_M4),
    MotorSpec(0xB3, "Mắt cá phải", **_M2),
    MotorSpec(0xB4, "Hông trái", **_M4),
    MotorSpec(0xB5, "Gối trái", **_M4),
    MotorSpec(0xB6, "Mắt cá trái", **_M2),
)
MOTOR_IDS = tuple(m.usb_id for m in MOTORS)

# common fault code bits (App_CANMotor.h MOTOR_FAULT_xxx)
MOTOR_FAULT_BITS = (
    (0x01, "Voltage"),
    (0x02, "Current"),
    (0x04, "Temperature"),
    (0x08, "Encoder"),
    (0x10, "Startup"),
    (0x20, "Comm"),
    (0x40, "Hardware"),
    (0x80, "Software"),
)


# sensor error code (byte EM_SUB_SEN_DATA_FAULT), ERROR_SENSOR_xxx in App_Error.h: one code, first error is kept until reset
SENSOR_ERROR_CODES = {
    0x01: "Timeout CAN",
}


# error code detected by the module for each motor (byte 11 of 0xB1..B6 response), ERROR_MOTOR_xxx in App_Error.h:
# one code, first error is kept until reset of the module
MOTOR_MODULE_ERROR_CODES = {
    0x01: "Timeout CAN",
}


def _bits_text(code: int, bits: tuple) -> str:
    names = [name for bit, name in bits if code & bit]
    unknown = code & ~sum(bit for bit, _ in bits) & 0xFF
    if unknown:
        names.append(f"bit chưa định nghĩa 0x{unknown:02X}")
    return ", ".join(names) if names else "-"


def fault_text(code: int) -> str:
    return _bits_text(code, MOTOR_FAULT_BITS)


# sensor code (byte 11 of 0xA1..A5 response): error reported by the sub sensor itself, SystemDesign.docx
# 0xA5 (IMU on the module): 0x05 when the IMU init does not finish in 1 s
# 0x03, 0x06 ~ 0x09: EMG electrode diagnosis of the sub sensor (SubSensor App_EmgDiag.c, U1_SENSOR_CODE_xxx in DataDef.h)
SUB_SENSOR_CODES = {
    0x01: "Ngày tháng không đúng",
    0x02: "Cảm biến Hall lỗi",
    0x03: "EMG hở: điện cực tuột / chưa dán, nhiễu 50 Hz làm bão hòa",
    0x04: "Cảm biến LoadCell hở",
    0x05: "IMU không giao tiếp được",
    0x06: "EMG dính rail: offset điện cực quá lớn (gel khô), thay điện cực",
    0x07: "EMG nhiễu 50 Hz cao: tiếp xúc kém, lau da / thay điện cực",
    0x08: "EMG chập chờn: điện cực lỏng / nhiễu chuyển động, dán chắc lại",
    0x09: "EMG phẳng: chập 2 điện cực (mồ hôi, gel lem) hoặc lỗi mạch",
}


def sub_sensor_code_text(code: int) -> str:
    return _code_text(code, SUB_SENSOR_CODES)


def sensor_error_text(code: int) -> str:
    return _code_text(code, SENSOR_ERROR_CODES)


def _code_text(code: int, codes: dict) -> str:
    if code == 0:
        return "-"
    return codes.get(code, f"mã chưa định nghĩa 0x{code:02X}")


def motor_module_error_text(code: int) -> str:
    return _code_text(code, MOTOR_MODULE_ERROR_CODES)


# ---------------------------------------------------------------------------
# Frame build / parse
# ---------------------------------------------------------------------------
def checksum(body: bytes) -> int:
    """XOR(sum(bytes), 0xFF), body starts at byte 3 (N)."""
    return (sum(body) & 0xFF) ^ 0xFF


def build_frame(frame_id: int, payload: bytes = b"") -> bytes:
    """Build a frame; N and the checksum byte are added here."""
    body = bytes([len(payload) + 1]) + payload
    return bytes([frame_id, 0x00, 0x00]) + body + bytes([checksum(body)])


@dataclass
class Frame:
    frame_id: int
    data: bytes  # data[0 .. N-1], checksum byte included
    raw: bytes

    @property
    def payload(self) -> bytes:
        """Data without the checksum byte."""
        return self.data[:-1]

    @property
    def has_checksum(self) -> bool:
        return self.frame_id in (ID_ACTIVE, ID_FORCE_RESET) or self.frame_id in SUB_SENSOR_IDS or self.frame_id in MOTOR_IDS

    @property
    def checksum_ok(self) -> bool:
        if not self.has_checksum:
            return True
        if not self.data:
            return False
        return checksum(self.raw[3 : 3 + len(self.data)]) == self.data[-1]


class FrameParser:
    """Re-assemble frames from the CDC byte stream (a USB packet may hold a part or several frames)."""

    def __init__(self):
        self._buf = bytearray()

    def reset(self):
        self._buf.clear()

    def feed(self, chunk: bytes) -> list:
        self._buf.extend(chunk)
        frames = []
        while len(self._buf) >= HEADER_LEN:
            # reserved bytes must be 0, otherwise we are out of sync: drop one byte
            if self._buf[1] != 0 or self._buf[2] != 0:
                del self._buf[0]
                continue
            size = self._buf[3]
            if len(self._buf) < HEADER_LEN + size:
                break
            raw = bytes(self._buf[: HEADER_LEN + size])
            del self._buf[: HEADER_LEN + size]
            frames.append(Frame(raw[0], raw[HEADER_LEN:], raw))
        return frames


# ---------------------------------------------------------------------------
# Commands PC -> module
# ---------------------------------------------------------------------------
def cmd_active(request: int, when: datetime | None = None) -> bytes:
    """0xF0: mode request + date (YY MM DD hh mm ss)."""
    when = when or datetime.now()
    date = bytes([when.year % 100, when.month, when.day, when.hour, when.minute, when.second])
    return build_frame(ID_ACTIVE, bytes([request]) + date)


def cmd_force_reset(bootloader: bool = False) -> bytes:
    """0xFE: key byte (N = 2). The module answers 0xFE, stops motors / sub sensors, then resets after 200 ms.
    bootloader=True: the module restarts in the ST bootloader (USB DFU) instead of the application."""
    return build_frame(ID_FORCE_RESET, bytes([FORCE_RESET_KEY_BOOT if bootloader else FORCE_RESET_KEY]))


def cmd_sub_sensor_read(sensor_id: int) -> bytes:
    """0xA1..0xA5: read sensor data (N = 1, checksum only)."""
    return build_frame(sensor_id)


def cmd_motor(motor_id: int, mode: int, pos: int, vel: int, kp: int, kd: int, tor: int) -> bytes:
    """0xB1..0xB6: mode + position / velocity / Kp / Kd / torque (USB raw values)."""
    return build_frame(motor_id, bytes([mode]) + struct.pack("<hhHHh", pos, vel, kp, kd, tor))


# ---------------------------------------------------------------------------
# Responses module -> PC
# ---------------------------------------------------------------------------
@dataclass
class SubSensorData:
    emg: int
    load_cell: int
    hall: tuple  # motor 1 front, motor 1 back, motor 2 front, motor 2 back
    gyro: tuple  # x, y, z
    acc: tuple  # x, y, z
    error: int  # machine error ERROR_SENSOR_xxx (detected by the module), 0 = no error
    sensor_code: int = 0  # error reported by the sub sensor, 0 = no error (always 0 for 0xA5)


def decode_sub_sensor(payload: bytes) -> SubSensorData:
    if len(payload) < SUB_SENSOR_DATA_LEN:
        raise ValueError(f"sub sensor payload {len(payload)} bytes, expected {SUB_SENSOR_DATA_LEN}")
    (emg,) = struct.unpack_from("<h", payload, 0)
    load_cell, h1f, h1b, h2f, h2b = struct.unpack_from("<5b", payload, 2)
    gyro = struct.unpack_from("<3h", payload, 8)
    acc = struct.unpack_from("<3h", payload, 16)
    return SubSensorData(emg, load_cell, (h1f, h1b, h2f, h2b), gyro, acc, payload[SUB_SENSOR_ERROR_INDEX], payload[SUB_SENSOR_CODE_INDEX])


MOTOR_STATUS_LEN = 7  # MOTOR_STATUS_PARAM_BYTE
MOTOR_RESP_LEN = 8  # MOTOR_RESP_DATA_NUM: status + module error code (1 byte)


@dataclass
class MotorStatus:
    pos: int
    vel: int
    tor: int
    fault_code: int  # MOTOR_FAULT_xxx bits reported by the motor, 0 = no fault
    module_error: int = 0  # ERROR_MOTOR_xxx code detected by the module (timeout...), 0 = no error

    @property
    def fault(self) -> bool:
        return self.fault_code != 0 or self.module_error != 0


def decode_motor_status(payload: bytes) -> MotorStatus:
    if len(payload) < MOTOR_STATUS_LEN:
        raise ValueError(f"motor status payload {len(payload)} bytes, expected {MOTOR_STATUS_LEN}")
    st = MotorStatus(*struct.unpack_from("<hhhB", payload, 0))
    # old firmware sends only the status (7 bytes)
    if len(payload) >= MOTOR_RESP_LEN:
        st.module_error = payload[MOTOR_STATUS_LEN]
    return st


@dataclass
class CanMessage:
    ide: int
    rtr: int
    arb_id: int
    dlc: int
    data: bytes = field(default=b"")

    def __str__(self) -> str:
        kind = "EXT" if self.ide == 0x04 else "STD"
        return f"CAN {kind} 0x{self.arb_id:X} [{self.dlc}] {self.data[: self.dlc].hex(' ').upper()}"


def decode_can_message(payload: bytes) -> CanMessage:
    """0x80 payload (17 bytes, UsbCanStruct): IDE, RTR, node, -, ArbId (u32), DLC, data[8]."""
    ide, rtr = payload[0], payload[1]
    (arb_id,) = struct.unpack_from("<I", payload, 4)
    return CanMessage(ide, rtr, arb_id, payload[8], bytes(payload[9:17]))


# ---------------------------------------------------------------------------
# Text description of a frame (log file)
# ---------------------------------------------------------------------------
def describe_tx(raw: bytes) -> str:
    """Short text of a frame sent by the PC."""
    if len(raw) < HEADER_LEN:
        return "frame ngắn"
    fid, data = raw[0], raw[HEADER_LEN:-1]
    try:
        if fid == ID_ACTIVE:
            req = {REQ_STOP: "STOP", REQ_RUN: "RUN", REQ_STARTUP: "STARTUP"}.get(data[0], f"0x{data[0]:02X}")
            y, mo, d, h, mi, s = data[1:7]
            return f"0xF0 yêu cầu {req}, ngày {y:02d}-{mo:02d}-{d:02d} {h:02d}:{mi:02d}:{s:02d}"
        if fid == ID_FORCE_RESET:
            return "0xFE yêu cầu vào BOOTLOADER (USB DFU)" if data[:1] == bytes([FORCE_RESET_KEY_BOOT]) else "0xFE yêu cầu FORCE RESET"
        if fid in SUB_SENSOR_IDS:
            return f"0x{fid:02X} đọc sensor"
        if fid in MOTOR_IDS:
            pos, vel, kp, kd, tor = struct.unpack_from("<hhHHh", data, 1)
            return f"0x{fid:02X} mode={MOTOR_MODE_NAMES.get(data[0], data[0])} pos={pos} vel={vel} kp={kp} kd={kd} tor={tor}"
    except (IndexError, struct.error):
        return f"0x{fid:02X} sai độ dài"
    return f"0x{fid:02X}"


def describe_rx(frame: Frame) -> str:
    """Short text of a frame received from the module."""
    fid = frame.frame_id
    if not frame.checksum_ok:
        return f"0x{fid:02X} SAI CHECKSUM"
    try:
        if fid == ID_ACTIVE:
            return f"0xF0 trạng thái {STATE_NAMES.get(frame.payload[0], frame.payload[0])}"
        if fid == ID_FORCE_RESET:
            return "0xFE module sẽ reset"
        if fid in SUB_SENSOR_IDS:
            d = decode_sub_sensor(frame.payload)
            return (
                f"0x{fid:02X} emg={d.emg} load={d.load_cell} hall={list(d.hall)} "
                f"gyro={list(d.gyro)} acc={list(d.acc)} sensor=0x{d.sensor_code:02X} err=0x{d.error:02X}"
            )
        if fid in MOTOR_IDS:
            st = decode_motor_status(frame.payload)
            return f"0x{fid:02X} pos={st.pos} vel={st.vel} tor={st.tor} fault=0x{st.fault_code:02X} err=0x{st.module_error:02X}"
        if fid == ID_NAK:
            return "NAK"
        if fid == ID_ACK:
            return "ACK"
        if fid == ID_CAN_MESSAGE:
            return str(decode_can_message(frame.data))
    except (ValueError, IndexError, struct.error) as e:
        return f"0x{fid:02X} lỗi dữ liệu ({e})"
    return f"0x{fid:02X} không xác định"
