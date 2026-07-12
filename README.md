# DAC1220E + ADS1262 — Bộ đo & hiệu chuẩn tín hiệu chính xác cao

Firmware cho vi điều khiển **STM32F030C8T6** (Arduino IDE), điều khiển **DAC1220E** để tạo điện áp chuẩn, đọc lại bằng ADC 32-bit **ADS1262IPWR** qua vòng điều khiển **PID**, hiển thị trên **OLED SSD1306**. Dùng để tạo và đo các mức điện áp nhỏ (µV) với độ chính xác cao, phục vụ hiệu chuẩn đầu đo.

## Phần cứng

| Khối | Vai trò | Kết nối |
|---|---|---|
| STM32F030C8T6 | Vi điều khiển trung tâm | — |
| DAC1220E | Xuất điện áp chuẩn 0–1.5V | PA4=CS, PA5=SCLK, PA7=SDIO (bit-bang SPI) |
| ADS1262IPWR | Đọc lại điện áp (ADC 32-bit) | PB12=CS, PB13=SCLK, PB14=MISO, PB15=MOSI, PB11=START, PA8=DRDY, PC13=RESET |
| OLED SSD1306 0.96" | Hiển thị giá trị đặt/đo | PB6=SCL, PB7=SDA (I2C) |
| Nút bấm | Điều khiển tay | PA1=UP, PA2=DOWN, PA3=RESET |

## Hai firmware trong repo

| File | Dùng khi nào |
|---|---|
| [`firmware/main_production.ino`](firmware/main_production.ino) | Firmware chạy chính thức trên thiết bị, đã hiệu chuẩn theo số liệu đo thực tế 22 điểm (0–1.5V), có vòng PID ổn định để giữ điện áp output đúng giá trị đặt. |
| [`firmware/calib_measure.ino`](firmware/calib_measure.ino) | Firmware dùng khi **hiệu chuẩn lại** thiết bị: có chế độ MANUAL (chỉnh tay từng bước 100µV) và AUTO (tự động quét qua danh sách điểm đo, dừng ở mỗi điểm để đọc multimeter). |

### Điều khiển `main_production.ino`

- Nút **UP**: +100µV (giữ >600ms nhảy nhanh 1000µV)
- Nút **DOWN**: −100µV
- Nút **RESET**: về 0V
- PID tự động giữ điện áp output bám sát giá trị đặt, có giới hạn tốc độ thay đổi (slew-rate) để output đi mượt, không vọt lố.

### Điều khiển `calib_measure.ino`

- Giữ **RESET** > 2 giây: bật/tắt chế độ AUTO
- Trong AUTO mode: UP = điểm tiếp theo, DOWN = điểm trước đó, dừng ở mỗi điểm theo thời gian `DWELL_MS` để đọc multimeter
- Danh sách điểm đo cấu hình trong mảng `AUTO_POINTS_UV[]` ở đầu file

## Những điểm hiệu chuẩn quan trọng (xem chi tiết trong comment đầu file)

- **DAC1220**: hiệu chuẩn lại từ 22 điểm đo thực tế 0–1.5V, fit tuyến tính R²=0.9999991 (gain + offset đơn giản, không phi tuyến).
- **ADS1262**: tắt PGA bypass để giảm offset cố định, sửa lỗi ép raw ADC âm về 0, hiệu chuẩn lại đạt R²=0.9999997.
- **PID**: nới giới hạn output, gộp chu kỳ đọc ADC + tính PID, thêm slew-rate limit để chống dao động/vọt lố.
- Giới hạn hiện tại: vùng target dưới ~20mV bị "kẹp đáy" ở raw≈115–117µV, chưa xác định rõ nguyên nhân phần cứng — chấp nhận bỏ qua vì không cần đo dưới ~2mV.

## Nạp firmware

1. Cài Arduino IDE + gói board STM32 (STM32duino)
2. Chọn board **STM32F030C8T6** (hoặc "Generic STM32F0 series" tùy phiên bản gói cài)
3. Mở file `.ino` tương ứng, nạp vào board
4. Mở Serial Monitor tốc độ **115200** để theo dõi log (song song với màn OLED)

## Giấy phép

Xem [LICENSE](LICENSE).
