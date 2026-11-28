# Bộ STEM ESP32

Bộ thực hành trên ESP32 DevKit 30 chân, có bốn nút nhấn, biến trở, ba LED, còi, màn hình OLED, servo SG90 và cảm biến DHT11.

- [Tài liệu hướng dẫn 2 trang](Huong_dan_su_dung_bo_STEM_ESP32.pdf) có cách sử dụng, sơ đồ khối từ ảnh mạch và chú thích GPIO.
- [Sketch Arduino](ESP32_PCB_Buttons/ESP32_PCB_Buttons.ino) dùng cho PCB trong tài liệu.

## Nạp bằng Arduino IDE

1. Tải cả thư mục `ESP32_PCB_Buttons` và mở file `ESP32_PCB_Buttons.ino` bên trong.
2. Cài gói `esp32 by Espressif Systems` và ba thư viện `U8g2`, `DHT sensor library` của Adafruit, `Adafruit Unified Sensor`.
3. Rút nguồn DC, nối ESP32 bằng cáp USB truyền dữ liệu, chọn board **DOIT ESP32 DEVKIT V1** và cổng tương ứng rồi bấm **Upload**.

Bản này đã được biên dịch với Arduino-ESP32 3.3.8, U8g2 2.36.19, DHT sensor library 1.4.7 và Adafruit Unified Sensor 1.1.15.
