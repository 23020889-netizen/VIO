#include <Arduino.h>
#include "xsens_mti.h"

// ============================================================================
// CẤU HÌNH PHẦN CỨNG (ESP32-C6 <-> XSENS MTi-3)
// ============================================================================
#define XSENS_RX_PIN    2
#define XSENS_TX_PIN    3
#define XSENS_BAUDRATE  115200

// Tần số xuất dữ liệu qua Serial USB-CDC cho VIO (50 Hz = 20 ms)
const uint32_t PRINT_INTERVAL_MS = 20;

XsensData xsensData = {0};
uint32_t lastPrintMs = 0;

void setup() {
    Serial.begin(115200);
    delay(500);

    // Khởi tạo UART1 giao tiếp với Xsens MTi-3
    xsens_mti_init(XSENS_RX_PIN, XSENS_TX_PIN, XSENS_BAUDRATE);

    // Giữ hệ quy chiếu chuẩn cho Xsens (invert_x=true, invert_y=false, invert_z=true)
    xsens_mti_set_axis_inversion(true, false, true);

    Serial.println("[ESP32C6] Xsens MTi-3 Reader Ready.");
}

void loop() {
    // Đọc liên tục luồng gói tin Xbus từ Xsens (non-blocking FSM)
    xsens_mti_update(xsensData);

    // Xuất dữ liệu định kỳ 50Hz theo đúng định dạng của vio_system/imu_stream.py
    uint32_t nowMs = millis();
    if (nowMs - lastPrintMs >= PRINT_INTERVAL_MS) {
        lastPrintMs = nowMs;

        // Chỉ in khi gói Xbus còn mới (< 300 ms): nếu UART1 mất kết nối, struct giữ giá trị cũ
        // và VIO sẽ tích phân dữ liệu "đóng băng" như thể cảm biến vẫn hoạt động.
        bool xsens_fresh = (nowMs - xsensData.last_packet_ms) < 300;
        if (xsens_fresh && (xsensData.has_orientation || xsensData.has_accel || xsensData.has_gyro)) {
            Serial.printf("[Xsens] R:%6.2f P:%6.2f Y:%6.2f | Acc:[%6.3f,%6.3f,%6.3f] | Gyr:[%6.2f,%6.2f,%6.2f]\n",
                          xsensData.roll, xsensData.pitch, xsensData.yaw,
                          xsensData.ax,   xsensData.ay,    xsensData.az,
                          xsensData.gx,   xsensData.gy,    xsensData.gz);
        } else {
            Serial.println("[Xsens] Waiting for Xbus packets on UART1...");
        }
    }
}
