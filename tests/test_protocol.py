"""Frame examples are checked against the firmware rules in App_USBCmd.c. Run: python -m unittest"""
import struct
import unittest
from datetime import datetime

from exo_test import protocol as P


def firmware_sum_ok(frame: bytes) -> bool:
    """App_Cmd(): sum(&data[SIZE_INDEX], size) == data[size + SIZE_INDEX]"""
    size = frame[3]
    return P.checksum(frame[3 : 3 + size]) == frame[3 + size]


class BuildTest(unittest.TestCase):
    def test_sensor_read(self):
        frame = P.cmd_sub_sensor_read(0xA1)
        # N = 1, SUM = XOR(1, 0xFF)
        self.assertEqual(frame, bytes([0xA1, 0, 0, 0x01, 0xFE]))
        self.assertTrue(firmware_sum_ok(frame))

    def test_active(self):
        frame = P.cmd_active(P.REQ_RUN, datetime(2026, 10, 22, 21, 5, 9))
        self.assertEqual(frame[:4], bytes([0xF0, 0, 0, 8]))  # LEN_EXO_ACTIVE
        self.assertEqual(frame[4:11], bytes([1, 26, 10, 22, 21, 5, 9]))
        self.assertEqual(len(frame), 12)
        self.assertTrue(firmware_sum_ok(frame))

    def test_force_reset(self):
        frame = P.cmd_force_reset()
        # N = 2 (LEN_CMD_FORCE_RESET): key + SUM
        self.assertEqual(frame, bytes([0xFE, 0, 0, 0x02, 0xA5, ((0x02 + 0xA5) & 0xFF) ^ 0xFF]))
        self.assertTrue(firmware_sum_ok(frame))
        # key 0xB0: reset into ST bootloader (FORCE_RESET_KEY_BOOT)
        frame = P.cmd_force_reset(bootloader=True)
        self.assertEqual(frame[3:5], bytes([0x02, 0xB0]))
        self.assertTrue(firmware_sum_ok(frame))
        self.assertIn("BOOTLOADER", P.describe_tx(frame))

    def test_motor(self):
        frame = P.cmd_motor(0xB3, P.MOTOR_MODE_MIT, -32768, 2048, 4096, 0, -2048)
        self.assertEqual(frame[:5], bytes([0xB3, 0, 0, 12, 3]))  # LEN_CMD_EXO_MOTOR
        self.assertEqual(struct.unpack("<hhHHh", frame[5:15]), (-32768, 2048, 4096, 0, -2048))
        self.assertEqual(len(frame), 16)
        self.assertTrue(firmware_sum_ok(frame))


class ParseTest(unittest.TestCase):
    def test_stream_split_and_joined(self):
        status = P.build_frame(0xB1, struct.pack("<hhhB", 1000, -5, 7, 0x06))
        state = P.build_frame(0xF0, bytes([1]))
        stream = b"\x55" + status + state  # garbage byte first
        parser = P.FrameParser()
        frames = parser.feed(stream[:6]) + parser.feed(stream[6:])
        self.assertEqual([f.frame_id for f in frames], [0xB1, 0xF0])
        self.assertTrue(all(f.checksum_ok for f in frames))
        self.assertEqual(frames[0].raw[3], 8)  # N = 7 status + SUM
        st = P.decode_motor_status(frames[0].payload)
        self.assertEqual((st.pos, st.vel, st.tor, st.fault, st.fault_code), (1000, -5, 7, True, 6))
        self.assertEqual(P.fault_text(st.fault_code), "Current, Temperature")
        self.assertEqual(frames[1].payload, bytes([1]))

    def test_bad_checksum(self):
        frame = bytearray(P.build_frame(0xF0, bytes([1])))
        frame[-1] ^= 1
        (parsed,) = P.FrameParser().feed(bytes(frame))
        self.assertFalse(parsed.checksum_ok)

    def test_sub_sensor(self):
        payload = bytearray(P.SUB_SENSOR_DATA_LEN)
        struct.pack_into("<h5b", payload, 0, -1234, 50, -100, 100, 0, 1)
        struct.pack_into("<3h", payload, 8, 1, -2, 3)
        struct.pack_into("<3h", payload, 16, -4, 5, -6)
        payload[P.SUB_SENSOR_ERROR_INDEX] = 0x02
        (frame,) = P.FrameParser().feed(P.build_frame(0xA2, bytes(payload)))
        self.assertEqual(frame.raw[3], 34)  # N = 32 data + error code + SUM
        d = P.decode_sub_sensor(frame.payload)
        self.assertEqual((d.emg, d.load_cell, d.hall, d.gyro, d.acc), (-1234, 50, (-100, 100, 0, 1), (1, -2, 3), (-4, 5, -6)))
        self.assertEqual((d.error, P.sensor_error_text(d.error)), (0x02, "mã chưa định nghĩa 0x02"))

    def test_error_text(self):
        self.assertEqual(P.sensor_error_text(0), "-")
        self.assertEqual(P.sensor_error_text(0x01), "Timeout CAN")
        self.assertEqual(P.sensor_error_text(0x41), "mã chưa định nghĩa 0x41")

    def test_sub_sensor_code(self):
        # byte 11 of the frame (payload index 7): error reported by the sub sensor
        payload = bytearray(P.SUB_SENSOR_DATA_LEN)
        payload[P.SUB_SENSOR_CODE_INDEX] = 0x03
        d = P.decode_sub_sensor(bytes(payload))
        self.assertEqual((d.sensor_code, d.error), (0x03, 0))
        self.assertTrue(P.sub_sensor_code_text(d.sensor_code).startswith("EMG hở"))
        # EMG electrode diagnosis codes of the sub sensor (U1_SENSOR_CODE_EMG_xxx)
        for code in (0x06, 0x07, 0x08, 0x09):
            self.assertTrue(P.sub_sensor_code_text(code).startswith("EMG"), hex(code))
        self.assertEqual(P.sub_sensor_code_text(0x0A), "mã chưa định nghĩa 0x0A")
        frame = P.build_frame(0xA1, bytes(payload))
        self.assertEqual(frame[11], 0x03)
        self.assertEqual(P.fault_text(0x81), "Voltage, Software")

    def test_describe(self):
        tx = P.cmd_motor(0xB2, P.MOTOR_MODE_MIT, 100, -5, 800, 20, 0)
        self.assertEqual(P.describe_tx(tx), "0xB2 mode=MIT pos=100 vel=-5 kp=800 kd=20 tor=0")
        self.assertEqual(P.describe_tx(P.cmd_active(P.REQ_RUN, datetime(2026, 10, 25, 9, 5, 0))), "0xF0 yêu cầu RUN, ngày 26-10-25 09:05:00")
        self.assertEqual(P.describe_tx(P.cmd_sub_sensor_read(0xA5)), "0xA5 đọc sensor")
        (rx,) = P.FrameParser().feed(P.build_frame(0xB2, struct.pack("<hhhB", 1, 2, 3, 0x04)))
        self.assertEqual(P.describe_rx(rx), "0xB2 pos=1 vel=2 tor=3 fault=0x04 err=0x00 hall=0x00")

    def test_motor_module_error(self):
        # MOTOR_RESP_DATA_NUM = 8: status + ERROR_MOTOR_xxx code, N = 9
        frame = P.build_frame(0xB4, struct.pack("<hhhBB", 0, 0, 0, 0x00, 0x01))
        self.assertEqual(frame[3], 9)
        (rx,) = P.FrameParser().feed(frame)
        self.assertTrue(rx.checksum_ok)
        st = P.decode_motor_status(rx.payload)
        self.assertEqual((st.fault_code, st.module_error, st.fault), (0, 0x01, True))
        self.assertEqual(P.motor_module_error_text(st.module_error), "Timeout CAN")
        self.assertEqual(P.motor_module_error_text(0x0A), "mã chưa định nghĩa 0x0A")
        (rx,) = P.FrameParser().feed(P.build_frame(0xB2, bytes(3)))
        self.assertIn("lỗi dữ liệu", P.describe_rx(rx))

    def test_old_length_rejected(self):
        # firmware before the error code change: 32 byte sensor data, 8 byte motor status
        with self.assertRaises(ValueError):
            P.decode_sub_sensor(bytes(32))
        with self.assertRaises(ValueError):
            P.decode_motor_status(bytes(6))

    def test_back_imu(self):
        # 0xA5: bytes 4..11 = 0, gyro / acc from the module LSM6DSV
        frame = P.cmd_sub_sensor_read(P.BACK_SENSOR_ID)
        self.assertEqual(frame, bytes([0xA5, 0, 0, 0x01, 0xFE]))
        payload = bytearray(P.SUB_SENSOR_DATA_LEN)
        struct.pack_into("<3h", payload, 8, 1000, -1000, 0)
        struct.pack_into("<3h", payload, 16, 0, 0, 16393)
        (parsed,) = P.FrameParser().feed(P.build_frame(P.BACK_SENSOR_ID, bytes(payload)))
        self.assertTrue(parsed.checksum_ok)
        d = P.decode_sub_sensor(parsed.payload)
        self.assertEqual((d.emg, d.load_cell, d.hall), (0, 0, (0, 0, 0, 0)))
        self.assertAlmostEqual(d.gyro[0] * P.BACK_GYRO_DPS_PER_LSB, 70.0)
        self.assertAlmostEqual(d.acc[2] * P.BACK_ACC_G_PER_LSB, 1.0, places=3)

    def test_nak_and_can(self):
        can = bytearray(17)
        can[8] = 8
        struct.pack_into("<I", can, 4, 0x1A1)
        can[9:17] = bytes(range(8))
        frames = P.FrameParser().feed(bytes([P.ID_NAK, 0, 0, 0]) + bytes([P.ID_CAN_MESSAGE, 0, 0, 17]) + bytes(can))
        self.assertEqual(frames[0].frame_id, P.ID_NAK)
        self.assertEqual(str(P.decode_can_message(frames[1].data)), "CAN STD 0x1A1 [8] 00 01 02 03 04 05 06 07")



class HallLimitTest(unittest.TestCase):
    def test_read_write_frames(self):
        frame = P.cmd_hall_limit_read()
        self.assertEqual(frame[:4], bytes([0xC0, 0, 0, 1]))
        self.assertTrue(firmware_sum_ok(frame))
        limits = list(range(16))
        frame = P.cmd_hall_limit_write(limits)
        self.assertEqual(frame[3], 17)
        self.assertEqual(list(frame[4:20]), limits)
        self.assertTrue(firmware_sum_ok(frame))
        with self.assertRaises(ValueError):
            P.cmd_hall_limit_write([101] + [0] * 15)
        with self.assertRaises(ValueError):
            P.cmd_hall_limit_write([0] * 15)

    def test_response(self):
        payload = bytes([0x01]) + bytes(range(16))
        frame = P.build_frame(P.ID_HALL_LIMIT, payload)
        f = P.FrameParser().feed(frame)[0]
        self.assertTrue(f.checksum_ok)
        result, limits = P.decode_hall_limit(f.payload)
        self.assertEqual((result, limits[15]), (0x01, 15))
        self.assertIn("RUN", P.describe_rx(f))

    def test_joint_channels(self):
        # knee sub sensor: hall 1 = knee, hall 2 = ankle; hip: hall 1 only
        ch = {j.motor_id: (j.ch_front, j.ch_back) for j in P.HALL_JOINTS}
        self.assertEqual(ch[0xB1], (0, 1))
        self.assertEqual(ch[0xB2], (4, 5))
        self.assertEqual(ch[0xB3], (6, 7))
        self.assertEqual(ch[0xB6], (14, 15))

    def test_motor_hall_state(self):
        st = P.decode_motor_status(bytes(7) + bytes([0x01, 0x03]))
        self.assertEqual((st.module_error, st.hall_state), (0x01, 0x03))
        self.assertEqual(P.hall_state_text(st.hall_state), "đang giữ tại giới hạn")
        # firmware without hall limit: 8 bytes
        self.assertEqual(P.decode_motor_status(bytes(8)).hall_state, 0)


if __name__ == "__main__":
    unittest.main()
