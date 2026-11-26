# Exoskeleton USB-CAN Test

Ứng dụng PyQt5 dùng để kiểm tra module USB-CAN (firmware `CANable_STM32F072C8`) theo frame trong `Document/SystemDesign.docx`.

## Cài đặt và chạy

```
python -m pip install -r requirements.txt
python main.py
```

Kiểm tra phần đóng/giải mã frame (không cần phần cứng): `python -m unittest discover -s tests`

## Sử dụng

1. Chọn COM port của module rồi bấm **Kết nối**. Ứng dụng chỉ mở cổng, không cấu hình baud rate hay tham số nào khác.
2. Bấm **RUN (kích hoạt)** để gửi `0xF0` kèm ngày giờ hiện tại. Bỏ chọn "Dùng giờ hiện tại" nếu muốn tự nhập ngày để thử phần kiểm tra ngày. Firmware chỉ điều khiển động cơ khi đang ở trạng thái RUN.
   - Ở RUN, module dừng mọi động cơ nếu 500 ms không nhận được frame hợp lệ nào từ PC (rút cáp, đóng ứng dụng, tắt **Tự động đọc**). Module vẫn ở RUN; lệnh động cơ tiếp theo của PC sẽ điều khiển lại. Vì vậy khi RUN phải để **Tự động đọc** bật.
3. Chọn **Tự động đọc**. Ứng dụng gửi lần lượt từng frame (`0xA1–A5`, `0xB1–B6`) theo chu kỳ đặt trong ô "ms / frame". Hàng đợi USB của firmware chỉ có 12 frame nên không gửi dồn.
   - Mặc định 3 ms/frame: 11 thiết bị nên mỗi thiết bị (mỗi biểu đồ) có điểm mới khoảng mỗi 33 ms.
   - Việc gửi chạy ở một luồng riêng, nên vẽ biểu đồ không làm chậm nhịp gửi. Giao diện chỉ cập nhật danh sách frame (mode, slider) mỗi 20 ms, các con số trên panel cập nhật mỗi 100 ms.
4. Tab **Motor**: chọn Mode (STOP / START / MIT / GET POS) rồi kéo slider. GET POS (mode 4) chỉ đọc vị trí hiện tại, không điều khiển. Giá trị được gửi ở lần đọc kế tiếp. Nút **Set zero** gửi mode 2 một lần.
5. **STOP**: gửi `0xF0` STOP, module tự dừng mọi động cơ và subsensor.
   - **FORCE RESET** (`0xFE`, khóa `0xA5`): module dừng mọi động cơ / subsensor, trả lời `0xFE`, rồi tự khởi động lại sau 200 ms. Lỗi đang giữ được xóa và module về STARTUP, phải gửi lại RUN. COM port biến mất trong lúc reset, ứng dụng tự mở lại cổng (tối đa 10 s).
   - **BOOTLOADER (DFU)** (`0xFE`, khóa `0xB0`): module dừng động cơ / subsensor rồi khởi động vào bootloader USB DFU của ST để nạp firmware bằng STM32CubeProgrammer. COM port biến mất, ứng dụng không tự kết nối lại. Hướng dẫn nạp: `CANable_STM32F072C8/doc/BOOTLOADER_USB.md`.
6. **Biểu đồ**:
   - Mỗi động cơ có một biểu đồ vẽ vị trí, vận tốc, mômen phản hồi theo thời gian.
   - Mỗi Subsensor A1–A4 có biểu đồ EMG, cùng hai biểu đồ Gyro XYZ và Acc XYZ (giá trị raw).
   - IMU trên module (`0xA5`, lưng) chỉ có Gyro/Acc. Giá trị được đổi sang dps và g theo cấu hình trong `App_IMU.c` (±2000 dps, ±2 g). Nếu firmware đổi thang đo thì sửa `BACK_GYRO_DPS_PER_LSB` / `BACK_ACC_G_PER_LSB` trong `protocol.py`.
   - Khung "Biểu đồ" cho phép chọn khoảng thời gian hiển thị, tạm dừng để kéo/zoom xem lại, xóa dữ liệu, và đổi trục Y động cơ giữa giá trị vật lý (rad | rad/s | Nm) và % thang đo.
   - Bấm vào tên đường trong chú thích để ẩn hoặc hiện đường đó.
   - Trục Y cố định theo thang đo đầy đủ: động cơ ±max(Pos/Vel/Torque max) hoặc ±100 %, EMG ±10000, Gyro/Acc ±32768 raw (IMU lưng ±2294 dps / ±2 g). Trục Y chỉ thay đổi khi người dùng lăn chuột / kéo trên trục Y hoặc dùng menu chuột phải. Nút **Đặt lại trục Y** trả về thang mặc định.
   - Trục X là "giây trước hiện tại" (từ −khoảng hiển thị đến 0). Chỉ biểu đồ đang hiện trên màn hình mới được vẽ lại (tab khác hoặc phần đã cuộn khuất thì bỏ qua), để việc vẽ không làm trễ timer đọc tuần tự.

7. **Mã lỗi** (theo `App_Error.h` / `App_CANMotor.h` trên MCU):
   - Motor (byte 10 của phản hồi `0xB1–B6`): bit lỗi `MOTOR_FAULT_xxx` do động cơ tự báo, gồm Voltage `0x01`, Current `0x02`, Temperature `0x04`, Encoder `0x08`, Startup `0x10`, Comm `0x20`, Hardware `0x40`, Software `0x80`.
   - Lỗi module của từng motor (byte 11): mã `ERROR_MOTOR_xxx` do MCU phát hiện (Machine error code): `0x01` Timeout CAN (không phản hồi 1 s, kiểm tra ở RUN/STOP). Mỗi motor chỉ giữ lỗi xác nhận đầu tiên, đến khi reset module. Firmware cũ không gửi byte này, ứng dụng hiển thị `0x00`.
   - Subsensor, byte 11 (Sensor code): mã lỗi do sub sensor tự báo: `0x01` ngày tháng không đúng, `0x02` Hall lỗi, `0x03` EMG hở, `0x04` LoadCell hở, `0x05` IMU không giao tiếp được (với `0xA5` là IMU trên module không init được trong 1 s).
   - Chẩn đoán điện cực EMG (sub sensor phân tích tín hiệu ADC thô mỗi 200 ms, mã giữ đến khi tín hiệu tốt lại 1 s):

     | Mã | Chẩn đoán | Dấu hiệu | Cách xử lý |
     |---|---|---|---|
     | `0x03` | Điện cực tuột / chưa dán | Chạm cả 2 rail, 50 Hz rất lớn (EMG lên mức cao nhất) | Kiểm tra dây và miếng dán |
     | `0x06` | Dính rail | Offset điện cực vượt ±165 mV, tín hiệu nằm ở một rail | Gel khô: thay điện cực mới |
     | `0x07` | Nhiễu 50 Hz cao | 50 Hz lớn nhưng chưa bão hòa | Lau da bằng cồn, chờ khô, thay điện cực |
     | `0x08` | Chập chờn | Đường nền nhảy mạnh nhiều lần trong 2 s | Dán chắc lại, thêm băng keo giữ |
     | `0x09` | Tín hiệu phẳng | Gần như không có tín hiệu | Lau mồ hôi / gel lem giữa 2 điện cực, kiểm tra mạch |
   - Subsensor, byte 36 (Machine error): mã lỗi MCU phát hiện: `0x01` Timeout CAN (A1–A4, kiểm tra ở RUN). Mỗi sensor chỉ giữ lỗi xác nhận đầu tiên, đến khi reset module.
   - Panel có lỗi đổi tiêu đề sang màu đỏ. Mỗi lần mã lỗi thay đổi, log ghi lại một dòng.

8. **Ghi file .log** (tab Log): bấm nút để chọn nơi lưu (mặc định `logs/exo_usb_<ngày>_<giờ>.log`), bấm lần nữa để dừng.
   - Mỗi frame TX/RX ghi một dòng `thời gian | TX/RX | byte hex | giải mã`, kèm các dòng `INFO` là thông báo của ứng dụng.
   - File được đẩy xuống đĩa mỗi 200 ms, và tự đóng khi tắt ứng dụng.

9. **Giới hạn Hall** (tab Giới hạn Hall, lệnh `0xC0`): module dừng động cơ khi cảm biến Hall của khớp đạt giới hạn.
   - Gối có 2 Hall: Hall 1 cho động cơ gối, Hall 2 cho động cơ mắt cá. Hông chỉ dùng Hall 1. Mỗi Hall có kênh trước và sau, mỗi kênh một giới hạn 0 ~ 100 % (0 = không kiểm tra), so với |giá trị Hall|.
   - Đặt giới hạn: gửi RUN, để động cơ ở STOP, đưa khớp từ từ tới từng vị trí giới hạn. Bấm riêng **Lấy hiện tại** ở cột trước hoặc sau để điền giới hạn phía đó (hoặc nhập số). Sau đó gửi STOP và bấm **Lưu vào flash** (module từ chối lưu khi đang RUN). **Đọc từ module** hiện giới hạn đang dùng.
   - Khi chạm giới hạn: module giữ động cơ ở vị trí cuối cùng mà Hall còn dưới giới hạn, phần lệnh vượt quá (vị trí, vận tốc, mômen theo chiều đó, Set zero) bị bỏ qua, Kp tối thiểu 400 để giữ được vị trí. Lệnh quay vào trong được thực hiện; module thôi giữ khi Hall xuống dưới (giới hạn − 5 %).
   - Trạng thái hiện ở dòng **Giới hạn Hall** của từng động cơ (byte 12 phản hồi `0xB1–B6`: bit0 chạm giới hạn, bit1 đang giữ) và trong tab Giới hạn Hall.

## Cấu trúc

| File | Nội dung |
|---|---|
| `exo_test/protocol.py` | Định nghĩa frame, checksum, ID, giới hạn động cơ (`MOTORS`), hàm encode/decode |
| `exo_test/serial_link.py` | Mở COM port, luồng đọc nền, ghép frame từ dòng byte |
| `exo_test/widgets.py` | Panel Subsensor và panel Motor (slider) |
| `exo_test/plots.py` | Biểu đồ thời gian thực (pyqtgraph) |
| `exo_test/file_log.py` | Ghi giao tiếp USB vào file .log |
| `exo_test/main_window.py` | Cửa sổ chính, đọc tuần tự, log |

Giới hạn vật lý của động cơ (Pos/Vel/Kp/Kd/Torque max) nằm trong `MOTORS` ở `protocol.py`. Các giá trị này chỉ dùng để hiển thị và quy đổi slider, còn frame luôn gửi giá trị raw theo tài liệu.
