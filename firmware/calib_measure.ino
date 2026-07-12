/**
 * FIRMWARE ĐO ĐẠC / HIỆU CHUẨN - DAC1220 + ADS1262
 * STM32F030C8T6 - Arduino IDE
 *
 * CÓ 2 CHẾ ĐỘ:
 *   1) MANUAL  : dùng nút UP/DN/RST chỉnh tay như cũ (bước 100µV /
 *                giữ >600ms nhảy nhanh 1000µV).
 *   2) AUTO    : tự động nhảy qua danh sách điểm đo định sẵn
 *                (mảng AUTO_POINTS_UV bên dưới), dừng DWELL_MS ở
 *                mỗi điểm để bạn đọc multimeter, rồi tự chuyển
 *                điểm tiếp theo.
 *
 * ĐIỀU KHIỂN AUTO MODE:
 *   - Giữ RST > 2 giây  -> BẬT/TẮT auto mode (toggle)
 *   - Trong auto mode:
 *       UP  (nhấn rời)  -> nhảy ngay sang điểm TIẾP THEO (bỏ qua chờ)
 *       DN  (nhấn rời)  -> quay lại điểm TRƯỚC ĐÓ
 *       RST (nhấn rời, <2s) -> KHÔNG có tác dụng trong auto (tránh
 *                               nhầm với giữ để thoát)
 *       Giữ RST >2s lần nữa -> thoát auto, về manual tại điểm hiện tại
 *   - Khi đi hết danh sách -> dừng lại ở điểm cuối, in "AUTO DONE",
 *     giữ nguyên giá trị đó cho tới khi bạn thoát auto hoặc bấm UP/DN.
 *
 * CÁCH DÙNG:
 *   1) Sửa mảng AUTO_POINTS_UV[] bên dưới cho đúng dải làm việc của
 *      bạn (đơn vị µV). Mặc định phủ 0 -> 100mV với mật độ dày ở
 *      vùng thấp (nơi nghi ngờ phi tuyến) và thưa hơn ở vùng cao.
 *   2) Nạp code, mở Serial Monitor 115200 (hoặc theo dõi OLED).
 *   3) Giữ RST 2 giây để bật AUTO.
 *   4) Ở mỗi điểm, máy tự dừng DWELL_MS (mặc định 5000ms = 5s) -
 *      trong lúc đó đo multimeter, ghi lại số liệu vào bảng.
 *      OLED hiển thị đếm ngược thời gian còn lại trước khi tự
 *      chuyển điểm, để bạn biết còn kịp đo hay không.
 *   5) Serial1 tự in mỗi điểm 1 dòng CSV:
 *        AUTO_IDX,DAC_SET(uV),DAC_CODE,ADS_RAW,ADS_RAW_uV
 *      -> copy thẳng cột này vào bảng tính, tự thêm cột "đo thực
 *      tế multimeter" bên cạnh để đối chiếu.
 *   6) Nếu cần đo lại 1 điểm, dùng UP/DN để quay lại đúng điểm đó
 *      trong auto mode.
 *
 * LƯU Ý:
 *   - DWELL_MS càng lớn thì bạn có nhiều thời gian đọc multimeter
 *     hơn nhưng đo cả bảng sẽ lâu hơn. 5s thường đủ với multimeter
 *     tay; tăng lên 8-10s nếu multimeter chậm ổn định (auto-range).
 *   - Không hiệu chuẩn (calib) trong firmware này - số liệu ra là
 *     THÔ, đúng mục đích để tự dựng bảng calib mới.
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>

HardwareSerial Serial1(PA10, PA9);

/* ============================ DAC1220 ============================ */
#define DAC_CS       PA4
#define DAC_SCLK     PA5
#define DAC_SDIO     PA7
#define DAC_LSB_UV   0.2163f   /* LSB/µV theo datasheet - KHÔNG hiệu chuẩn */

/* ============================ ADS1262 ============================ */
#define ADS_CS       PB12
#define ADS_SCLK     PB13
#define ADS_MISO     PB14
#define ADS_MOSI     PB15
#define ADS_START    PB11
#define ADS_DRDY     PA8
#define ADS_RESET    PC13
#define ADS_NV_LSB   1.1628f   /* nV/LSB theo datasheet - KHÔNG hiệu chuẩn */

/* ============================ Nút nhấn ============================ */
#define BTN_UP        PA1
#define BTN_DN        PA2
#define BTN_RST       PA3
#define STEP_UV       100
#define STEP_FAST_UV  1000
#define DAC_MAX_UV    1500000L
#define DAC_MIN_UV    0L
#define DEBOUNCE_MS   50
#define HOLD_MS       600
#define REPEAT_MS     80
#define AUTO_TOGGLE_HOLD_MS  2000   /* giữ RST 2s để bật/tắt auto */

/* ============================ OLED ============================ */
#define OLED_ADDR    0x3C
Adafruit_SSD1306 oled(128, 64, &Wire, -1);

/* ============================ Danh sách điểm đo AUTO (µV) ============================ */
/* Phủ toàn dải 0V -> 1.5V (1,500,000µV). Dày ở vùng thấp (0-100mV)
 * vì đó là nơi nghi ngờ phi tuyến nhiều nhất (kết quả đo trước cho
 * thấy sai số % lớn nhất ở vùng này), thưa hơn ở vùng cao (đã tuyến
 * tính tốt hơn). Sửa mảng này nếu muốn dày/thưa khác. */
const int32_t AUTO_POINTS_UV[] = {
    0,
    5000,      /* 5mV   */
    10000,     /* 10mV  */
    20000,     /* 20mV  */
    40000,     /* 40mV  */
    60000,     /* 60mV  */
    80000,     /* 80mV  */
    100000,    /* 100mV */
    150000,    /* 150mV */
    200000,    /* 200mV */
    300000,    /* 300mV */
    400000,    /* 400mV */
    500000,    /* 500mV */
    600000,    /* 600mV */
    700000,    /* 700mV */
    800000,    /* 800mV */
    900000,    /* 900mV */
    1000000,   /* 1.0V  */
    1100000,   /* 1.1V  */
    1200000,   /* 1.2V  */
    1300000,   /* 1.3V  */
    1400000,   /* 1.4V  */
    1500000    /* 1.5V (max DAC) */
};
const int AUTO_POINTS_N = sizeof(AUTO_POINTS_UV) / sizeof(AUTO_POINTS_UV[0]);
#define DWELL_MS  5000   /* thời gian dừng ở mỗi điểm (ms) */

/* ============================ SPI ADS1262 ============================ */
SPIClass ads_spi(ADS_MOSI, ADS_MISO, ADS_SCLK);
SPISettings adsSPI(500000, MSBFIRST, SPI_MODE1);

static void ads_cs_low()  { digitalWrite(ADS_CS, LOW);  delayMicroseconds(5); }
static void ads_cs_high() { digitalWrite(ADS_CS, HIGH); delayMicroseconds(5); }
static uint8_t ads_xfer(uint8_t b) { return ads_spi.transfer(b); }

/* ============================ Biến toàn cục ============================ */
int32_t  g_set_uv    = 0;
uint32_t g_dac_code   = 0;
int32_t  g_ads_raw    = 0;
float    g_ads_raw_uv = 0.0f;
uint32_t g_last_btn = 0, g_btn_press = 0, g_last_rep = 0;
int8_t   g_btn_held = 0;

/* auto mode state */
bool     g_auto_on   = false;
int      g_auto_idx  = 0;
uint32_t g_auto_t0   = 0;      /* mốc thời gian bắt đầu dừng tại điểm hiện tại */
bool     g_auto_done = false;  /* đã đi hết danh sách chưa */

/* theo dõi giữ nút RST để toggle auto */
uint32_t g_rst_press_t = 0;
bool     g_rst_was_down = false;
bool     g_rst_toggled_this_hold = false;

#define ADS_AVG_N 8

static void ADS_WriteReg(uint8_t reg, uint8_t val) {
    ads_spi.beginTransaction(adsSPI);
    ads_cs_low();
    ads_xfer(0x40 | (reg & 0x1F));
    ads_xfer(0x00);
    ads_xfer(val);
    ads_cs_high();
    ads_spi.endTransaction();
    delay(2);
}

static uint8_t ADS_ReadReg(uint8_t reg) {
    ads_spi.beginTransaction(adsSPI);
    ads_cs_low();
    ads_xfer(0x20 | (reg & 0x1F));
    ads_xfer(0x00);
    uint8_t v = ads_xfer(0xFF);
    ads_cs_high();
    ads_spi.endTransaction();
    delay(2);
    return v;
}

/* ============================ ADS1262 Init ============================ */
bool ADS_Init() {
    pinMode(ADS_RESET, OUTPUT);
    pinMode(ADS_CS,    OUTPUT); digitalWrite(ADS_CS,    HIGH);
    pinMode(ADS_START, OUTPUT); digitalWrite(ADS_START, LOW);
    pinMode(ADS_DRDY,  INPUT_PULLUP);
    ads_spi.begin();

    Serial1.println("HW Reset ADS1262...");
    digitalWrite(ADS_RESET, HIGH); delay(100);
    digitalWrite(ADS_RESET, LOW);  delay(10);
    digitalWrite(ADS_RESET, HIGH); delay(500);

    uint8_t id = ADS_ReadReg(0x00);
    Serial1.print("ADS1262 ID=0x"); Serial1.println(id, HEX);
    if (id == 0xFF) { Serial1.println("SPI ERROR! Check wiring."); return false; }

    Serial1.println("Enable internal Vref...");
    ADS_WriteReg(0x01, 0x06);
    delay(2500);

    ADS_WriteReg(0x02, 0x04);
    ADS_WriteReg(0x03, 0x00);
    ADS_WriteReg(0x04, 0x20);
    ADS_WriteReg(0x05, 0x04);  /* MODE2: PGA ON (gain=1, co chopper), 20SPS -
                                 * tat bypass de giam offset o tin hieu nho */
    ADS_WriteReg(0x06, 0x0B);
    ADS_WriteReg(0x0F, 0x00);
    delay(100);

    bool ok = (ADS_ReadReg(0x01) == 0x06) &&
              (ADS_ReadReg(0x05) == 0x04) &&
              (ADS_ReadReg(0x06) == 0x0B);
    if (!ok) { Serial1.println("ADS1262 verify FAIL!"); return false; }
    Serial1.println("ADS1262 config OK");

    Serial1.println("Waiting Vref ready...");
    digitalWrite(ADS_START, HIGH);
    delay(500);

    uint32_t t0 = millis();
    bool ref_ok = false;
    while (millis() - t0 < 8000) {
        ads_spi.beginTransaction(adsSPI);
        ads_cs_low();
        ads_xfer(0x12);
        uint8_t st = ads_xfer(0xFF);
        ads_xfer(0xFF); ads_xfer(0xFF); ads_xfer(0xFF); ads_xfer(0xFF);
        ads_cs_high();
        ads_spi.endTransaction();
        Serial1.print("STATUS=0x"); Serial1.println(st, HEX);
        if ((st & 0x08) == 0) { ref_ok = true; break; }
        delay(300);
        digitalWrite(ADS_RESET, LOW);  delay(1);
        digitalWrite(ADS_RESET, HIGH);
    }
    if (!ref_ok) { Serial1.println("Vref timeout!"); return false; }
    Serial1.println("ADS1262 ready.");
    return true;
}

/* ============================ ADS1262 đọc thô, có trung bình ============================ */
int32_t ADS_ReadRaw_once() {
    uint32_t t0 = millis();
    while (digitalRead(ADS_DRDY) == HIGH) {
        if (millis() - t0 > 500) return g_ads_raw;
    }
    ads_spi.beginTransaction(adsSPI);
    ads_cs_low();
    ads_xfer(0x12);
    ads_xfer(0xFF);
    uint8_t b3 = ads_xfer(0xFF);
    uint8_t b2 = ads_xfer(0xFF);
    uint8_t b1 = ads_xfer(0xFF);
    uint8_t b0 = ads_xfer(0xFF);
    ads_cs_high();
    ads_spi.endTransaction();

    /* raw là số 32-bit HAI'S COMPLEMENT CÓ DẤU - KHÔNG ép về 0 khi âm,
     * nếu không sẽ mất hoàn toàn thông tin tín hiệu nhỏ/âm thật */
    int32_t raw = ((int32_t)b3 << 24) | ((int32_t)b2 << 16) |
                  ((int32_t)b1 <<  8) |  (int32_t)b0;
    return raw;
}

void ADS_ReadRaw_avg() {
    int64_t sum = 0;
    for (int i = 0; i < ADS_AVG_N; i++) sum += ADS_ReadRaw_once();
    g_ads_raw = (int32_t)(sum / ADS_AVG_N);
    g_ads_raw_uv = ((float)g_ads_raw * ADS_NV_LSB) / 1000.0f;
}

/* ============================ DAC1220 ============================ */
static void dac_byte(uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        digitalWrite(DAC_SCLK, HIGH);
        digitalWrite(DAC_SDIO, (b >> i) & 1);
        delayMicroseconds(5);
        digitalWrite(DAC_SCLK, LOW);
        delayMicroseconds(5);
    }
}

static void DAC_Reset() {
    digitalWrite(DAC_CS, LOW); delayMicroseconds(10);
    digitalWrite(DAC_SCLK, HIGH); delayMicroseconds(260);
    digitalWrite(DAC_SCLK, LOW);  delayMicroseconds(10);
    digitalWrite(DAC_SCLK, HIGH); delayMicroseconds(500);
    digitalWrite(DAC_SCLK, LOW);  delayMicroseconds(10);
    digitalWrite(DAC_SCLK, HIGH); delayMicroseconds(900);
    digitalWrite(DAC_SCLK, LOW);  delayMicroseconds(10);
    digitalWrite(DAC_SCLK, HIGH);
    digitalWrite(DAC_CS, HIGH);
    delay(50);
}

void DAC_Write_uV_raw(float uv) {
    if (uv < 0.0f)       uv = 0.0f;
    if (uv > 1500000.0f) uv = 1500000.0f;

    uint32_t code = (0x80000UL + (uint32_t)(uv * DAC_LSB_UV)) & 0xFFFFFUL;
    g_dac_code = code;
    uint32_t dir24 = code << 4;

    digitalWrite(DAC_CS, LOW); delayMicroseconds(5);
    dac_byte(0x40);
    dac_byte((dir24 >> 16) & 0xFF);
    dac_byte((dir24 >>  8) & 0xFF);
    dac_byte((dir24 >>  0) & 0xFF);
    delayMicroseconds(5);
    digitalWrite(DAC_CS, HIGH);
    delay(20);
}

void DAC_Init() {
    pinMode(DAC_CS,   OUTPUT); digitalWrite(DAC_CS,   HIGH);
    pinMode(DAC_SCLK, OUTPUT); digitalWrite(DAC_SCLK, HIGH);
    pinMode(DAC_SDIO, OUTPUT); digitalWrite(DAC_SDIO, LOW);
    delay(100);
    DAC_Reset();
    DAC_Write_uV_raw(0);
}

/* ============================ AUTO MODE ============================ */
void auto_goto_idx(int idx) {
    if (idx < 0) idx = 0;
    if (idx >= AUTO_POINTS_N) idx = AUTO_POINTS_N - 1;
    g_auto_idx = idx;
    g_set_uv = AUTO_POINTS_UV[g_auto_idx];
    DAC_Write_uV_raw((float)g_set_uv);
    g_auto_t0 = millis();
    g_auto_done = false;

    Serial1.print(">> AUTO point "); Serial1.print(g_auto_idx + 1);
    Serial1.print("/"); Serial1.print(AUTO_POINTS_N);
    Serial1.print("  SET="); Serial1.print(g_set_uv); Serial1.println("uV");
}

void auto_enter() {
    g_auto_on = true;
    Serial1.println("=== AUTO MODE ON ===");
    auto_goto_idx(0);
}

void auto_exit() {
    g_auto_on = false;
    Serial1.println("=== AUTO MODE OFF (ve MANUAL) ===");
}

/* ============================ Nút nhấn ============================ */
void applyStepManual(int32_t s) {
    g_set_uv = constrain(g_set_uv + s, DAC_MIN_UV, DAC_MAX_UV);
    DAC_Write_uV_raw((float)g_set_uv);
}

void handleButtons() {
    uint32_t now = millis();

    /* ---- Xử lý giữ RST để toggle auto (kiểm tra độc lập, luôn chạy) ---- */
    bool rst_down = (digitalRead(BTN_RST) == LOW);
    if (rst_down && !g_rst_was_down) {
        g_rst_press_t = now;
        g_rst_toggled_this_hold = false;
    }
    if (rst_down && !g_rst_toggled_this_hold &&
        (now - g_rst_press_t > AUTO_TOGGLE_HOLD_MS)) {
        g_rst_toggled_this_hold = true;
        if (g_auto_on) auto_exit(); else auto_enter();
    }
    bool rst_short_release = (!rst_down && g_rst_was_down && !g_rst_toggled_this_hold);
    g_rst_was_down = rst_down;

    /* ---- AUTO MODE ---- */
    if (g_auto_on) {
        bool up_down = (digitalRead(BTN_UP) == LOW);
        bool dn_down = (digitalRead(BTN_DN) == LOW);

        static bool up_prev = false, dn_prev = false;
        if (up_down && !up_prev) {           /* nhấn rời UP: điểm tiếp theo */
            if (g_auto_idx < AUTO_POINTS_N - 1) auto_goto_idx(g_auto_idx + 1);
        }
        if (dn_down && !dn_prev) {           /* nhấn rời DN: điểm trước đó */
            if (g_auto_idx > 0) auto_goto_idx(g_auto_idx - 1);
        }
        up_prev = up_down; dn_prev = dn_down;

        /* tự động chuyển điểm khi hết DWELL_MS */
        if (!g_auto_done && (now - g_auto_t0 >= DWELL_MS)) {
            if (g_auto_idx < AUTO_POINTS_N - 1) {
                auto_goto_idx(g_auto_idx + 1);
            } else {
                g_auto_done = true;
                Serial1.println(">> AUTO DONE - da het danh sach diem do.");
            }
        }
        return; /* trong auto mode, không xử lý UP/DN kiểu manual step */
    }

    /* ---- MANUAL MODE (giữ nguyên hành vi cũ) ---- */
    if (rst_short_release) { /* RST nhấn rời (không giữ đủ 2s) -> reset về 0 */
        g_set_uv = 0;
        DAC_Write_uV_raw(0);
        Serial1.println("RST -> 0uV");
    }

    int8_t raw = 0;
    if (digitalRead(BTN_UP) == LOW) raw =  1;
    if (digitalRead(BTN_DN) == LOW) raw = -1;

    if (raw == 0) {
        if (g_btn_held) g_btn_held = 0;
        g_last_btn = now; return;
    }
    if (g_btn_held == 0) {
        if (now - g_last_btn > DEBOUNCE_MS) {
            g_btn_held = raw; g_btn_press = now; g_last_rep = now;
            applyStepManual(raw * STEP_UV);
        }
    } else if (g_btn_held == raw) {
        if (now - g_btn_press > HOLD_MS && now - g_last_rep >= REPEAT_MS) {
            g_last_rep = now;
            applyStepManual(raw * STEP_FAST_UV);
        }
    }
}

/* ============================ OLED ============================ */
void OLED_Update() {
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    char buf[20];

    oled.setTextSize(1);
    oled.setCursor(0, 0);
    if (g_auto_on) {
        oled.print("AUTO ");
        oled.print(g_auto_idx + 1); oled.print("/"); oled.print(AUTO_POINTS_N);
        if (!g_auto_done) {
            int32_t remain = (int32_t)DWELL_MS - (int32_t)(millis() - g_auto_t0);
            if (remain < 0) remain = 0;
            oled.print("  next:"); oled.print(remain / 1000); oled.print("s");
        } else {
            oled.print("  DONE");
        }
    } else {
        oled.print("MANUAL (giu RST 2s)");
    }

    oled.setCursor(0, 12);
    oled.print("SET:"); oled.print(g_set_uv); oled.print("uV");

    oled.setCursor(0, 22);
    oled.print("CODE:0x"); oled.print(g_dac_code, HEX);

    oled.drawLine(0, 32, 127, 32, SSD1306_WHITE);

    oled.setCursor(0, 36);
    oled.print("ADS_RAW:"); oled.print(g_ads_raw);

    oled.setCursor(0, 46);
    dtostrf(g_ads_raw_uv, 10, 2, buf);
    oled.print("RAW_uV:"); oled.print(buf);

    oled.setCursor(0, 56);
    oled.print("Do multimeter ngay!");

    oled.display();
}

/* ============================ SETUP ============================ */
void setup() {
    Serial1.begin(115200);
    delay(500);
    Serial1.println("=== FIRMWARE DO DAC/ADS - CO AUTO STEP ===");
    Serial1.println("Giu RST 2s de bat/tat AUTO mode.");
    Serial1.println("Cot CSV: AUTO_IDX,DAC_SET(uV),DAC_CODE,ADS_RAW,ADS_RAW_uV");

    pinMode(BTN_UP,  INPUT_PULLUP);
    pinMode(BTN_DN,  INPUT_PULLUP);
    pinMode(BTN_RST, INPUT_PULLUP);

    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin();

    if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        Serial1.println("OLED ERROR");
    } else {
        oled.clearDisplay();
        oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
        oled.setCursor(0, 24); oled.print("CALIB MEASURE MODE");
        oled.setCursor(0, 36); oled.print("Initializing...");
        oled.display();
    }

    DAC_Init();
    Serial1.println("DAC1220 OK");

    if (!ADS_Init()) {
        oled.clearDisplay();
        oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
        oled.setCursor(0, 24); oled.print("ADS1262 FAIL!");
        oled.setCursor(0, 36); oled.print("Reset nguon lai");
        oled.display();
        while (1) delay(1000);
    }
    Serial1.println("Ready! Nhan UP/DN chinh tay hoac giu RST 2s de AUTO.");
}

/* ============================ LOOP ============================ */
void loop() {
    static uint32_t t_disp = 0;
    uint32_t now = millis();

    handleButtons();

    if (now - t_disp >= 300) {
        t_disp = now;
        ADS_ReadRaw_avg();
        OLED_Update();

        Serial1.print(g_auto_on ? g_auto_idx : -1); Serial1.print(",");
        Serial1.print(g_set_uv);      Serial1.print(",");
        Serial1.print("0x"); Serial1.print(g_dac_code, HEX); Serial1.print(",");
        Serial1.print(g_ads_raw);     Serial1.print(",");
        Serial1.println(g_ads_raw_uv, 2);
    }
}
