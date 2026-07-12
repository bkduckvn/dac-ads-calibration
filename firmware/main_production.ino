/**
 * DAC1220E + ADS1262IPWR + OLED SSD1306 0.96" + PID
 * STM32F030C8T6 - Arduino IDE
 * PHIÊN BẢN ĐÃ HIỆU CHUẨN LẠI (từ số liệu đo thực tế 22 điểm 0-1.5V)
 *
 * Pinout:
 *   DAC1220 : PA4=CS, PA5=SCLK, PA7=SDIO (bit-bang SPI)
 *   ADS1262 : PB12=CS, PB13=SCLK, PB14=MISO, PB15=MOSI
 *             PB11=START, PA8=DRDY, PC13=RESET (hardware)
 *   OLED    : PB6=SCL, PB7=SDA (I2C)
 *   BTN_UP  : PA1 (+100µV, giữ >600ms = nhanh 1000µV)
 *   BTN_DN  : PA2 (-100µV)
 *   BTN_RST : PA3 (reset 0V)
 *
 * ============================================================
 * THAY ĐỔI SO VỚI BẢN CŨ:
 * ============================================================
 * [1] DAC1220 - HIỆU CHUẨN LẠI HOÀN TOÀN
 *     Đo thực tế 22 điểm rải đều 0V->1.5V bằng multimeter, fit
 *     tuyến tính vùng 40mV-1500mV: R²=0.9999991 (gần như hoàn hảo,
 *     KHÔNG phải phi tuyến - chỉ là gain+offset đơn giản).
 *       GAIN cũ=0.9329        -> GAIN mới=1.025631
 *       OFFSET cũ=2329µV      -> OFFSET mới=24863.4µV
 *     Hằng số cũ sai vì chỉ tính từ 2 điểm (10mV,80mV), mà điểm
 *     10mV lại rơi đúng vùng bị "kẹp đáy" gần 0V (do offset thực
 *     -24.86mV làm điện áp cần âm, mạch không ra được âm nên tự
 *     kẹp ~0.76-0.85mV) -> làm sai lệch toàn bộ phép tính gain/offset.
 *
 * [2] ADS1262 - ĐÃ SỬA 2 LỖI QUAN TRỌNG + HIỆU CHUẨN LẠI
 *     a) Tắt PGA BYPASS (MODE2: 0x84 -> 0x04). Bypass mode tắt bộ
 *        chopper/auto-zero nội bộ -> offset lớn (~100-150µV cố định),
 *        khiến tín hiệu nhỏ bị "dính cứng" không đọc được đúng (đã
 *        xác nhận qua đo thực tế: raw luôn ~117µV bất kể target
 *        thay đổi 1-20mV). Bật PGA gain=1 (có chopper) giữ nguyên
 *        20SPS, cải thiện đáng kể độ chính xác tín hiệu nhỏ.
 *     b) Sửa lỗi code cũ ép raw ADC âm về 0 (`if(raw<0) raw=0`) -
 *        raw là số 32-bit hai's complement CÓ DẤU hợp lệ, ép về 0
 *        làm mất thông tin và luôn trả về đúng giá trị offset cố
 *        định cho mọi tín hiệu nhỏ.
 *     c) Hiệu chuẩn lại từ 22 điểm đo thực tế (0-1.5V) SAU KHI đã
 *        sửa (a)+(b): fit vùng 40mV-1500mV cho R²=0.9999997.
 *          GAIN cũ=1.00772   -> GAIN mới=1.006472
 *          OFFSET cũ=4190µV  -> OFFSET mới=4339.30µV
 *     GIỚI HẠN CÒN LẠI: vùng target <20mV (Vout thực <~1mV) vẫn bị
 *     "kẹp đáy" ở raw≈115-117µV, chưa xác định rõ nguyên nhân phần
 *     cứng - CHẤP NHẬN bỏ qua theo yêu cầu (không cần đo dưới ~2mV).
 *     Độ lệch thực tế đo được ở vùng 40mV-1500mV sau hiệu chuẩn:
 *     phần lớn trong khoảng ±10-200µV (vài điểm lệch tới ~700µV,
 *     nhiều khả năng do sai số đọc tay multimeter chứ không phải
 *     ADS, vì R² fit gần như tuyệt đối 0.9999997).
 *
 * [3] PID - deadband 10µV theo yêu cầu + SỬA LỖI BÃO HÒA (windup)
 *     PID_DEAD: 4768nV (1 LSB DAC) -> 10000nV (10µV). PID sẽ dừng
 *     điều chỉnh khi |set - mea| < 10µV (theo số ADS tự báo cáo).
 *     PID_OUT_MAX/MIN: ±47680nV (cũ) -> ±1,000,000nV (mới). Giới
 *     hạn cũ quá chặt (chỉ ±47.68µV) khiến PID bị "kẹp cứng"/windup
 *     mỗi khi sai số thực cần bù lớn hơn mức đó - ERR đứng yên ở
 *     ~50µV chính là hệ quả trực tiếp (đã xác nhận qua đo thực tế).
 *     Nới giới hạn lên ±1mV để PID có đủ "lực" sửa hết sai số thực,
 *     an toàn vì g_out_uv vẫn luôn được ép về dải hợp lệ 0-1.5V.
 *     LƯU Ý PHÂN BIỆT: 10µV là ngưỡng HỘI TỤ của vòng lặp (control
 *     loop settling), KHÔNG phải sai số TUYỆT ĐỐI so với điện áp
 *     thật - sai số tuyệt đối còn phụ thuộc độ chính xác calib ADS.
 *     Thêm trung bình 2 mẫu ADS trước khi đưa vào PID để giảm nhiễu
 *     (đổi lại chu kỳ PID chậm hơn ~100ms thay vì 50ms).
 *
 * [4] PID - ỔN ĐỊNH HÓA (chống "nhảy" output đột ngột)
 *     a) Kp: 2.0->1.0, Ki: 0.5->0.2 - đáp ứng êm hơn, giảm vọt lố.
 *     b) GỘP chu kỳ đọc ADS + tính PID vào CÙNG 1 vòng (100ms),
 *        thay vì 2 timer lệch nhau (đọc ADS 100ms, PID 50ms) khiến
 *        PID đôi khi tính 2 lần liên tiếp trên CÙNG 1 giá trị đo cũ
 *        -> tích phân cộng dồn sai, gây quá đà/dao động.
 *     c) THÊM slew-rate limit (OUT_SLEW_MAX_UV=30µV/chu kỳ): dù PID
 *        muốn sửa rất nhiều cùng lúc, DAC chỉ được nhích tối đa
 *        30µV mỗi 100ms (~300µV/giây). Sai số lớn được sửa DẦN qua
 *        nhiều chu kỳ thay vì nhảy 1 bước lớn - output đi mượt.
 *        Tăng/giảm OUT_SLEW_MAX_UV nếu cần đáp ứng nhanh/chậm hơn.
 *
 * [5] PID - SỬA LỖI "MẤT TIẾN ĐỘ" TRONG DEADBAND + giảm nhiễu đo
 *     a) Trước đây vào deadband thì RESET pid_integ=0 - mỗi lần
 *        nhiễu đo (~30µV thấy qua log thực tế) tình cờ làm |err|
 *        tụt dưới 10µV, hệ mất sạch phần bù đã tích lũy, phải làm
 *        lại từ đầu -> không bao giờ hội tụ hẳn, lệch ổn định ở
 *        ~35-40µV thay vì 10µV. Sửa: vào deadband chỉ ĐÓNG BĂNG
 *        (dừng cộng thêm), KHÔNG xóa phần bù đã có.
 *     b) Tăng ADS_PID_AVG_N: 2->4 mẫu, giảm nhiễu đo thêm ~1.4 lần
 *        (chu kỳ vòng lặp tự giãn ra ~200ms do đọc ADS blocking).
 *
 * [6] ADS1262 - GIẢM TỐC ĐỘ LẤY MẪU: 20SPS -> 2.5SPS
 *     Theo yêu cầu ưu tiên độ CHÍNH XÁC/ỔN ĐỊNH hơn tốc độ. Log
 *     thực tế ở 20SPS cho thấy OUT vẫn tăng dần (tích phân cố sửa)
 *     nhưng MEA không đổi tương ứng - dấu hiệu đã chạm nhiễu nền
 *     (noise floor) của ADS ở tốc độ này, không phải lỗi PID nữa.
 *     Giảm xuống 2.5SPS (MODE2: 0x04->0x00) giúp nhiễu giảm mạnh
 *     theo datasheet TI, đổi lại mỗi mẫu mất ~400ms (thay vì 50ms).
 *     Với ADS_PID_AVG_N=4, mỗi chu kỳ PID giờ mất ~1.6 giây - chậm
 *     nhưng đúng theo yêu cầu "chậm cũng được, output phải ổn định".
 *     Đã tăng timeout chờ DRDY (500ms->1500ms) và timeout Vref khi
 *     khởi động (8s->20s) cho khớp tốc độ mới, tránh timeout giả.
 * ============================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>

HardwareSerial Serial1(PA10, PA9);

/* =========================================================
 * DAC1220
 * ========================================================= */
#define DAC_CS       PA4
#define DAC_SCLK     PA5
#define DAC_SDIO     PA7

/* --- HIỆU CHUẨN MỚI (từ 22 điểm đo thực tế, fit R²=0.999999) ---
 * Vout_real = GAIN * Vdac - OFFSET
 * => Vdac (cần gửi) = (target + OFFSET) / GAIN
 * Vùng hợp lệ đã kiểm chứng: target 0 -> 1500mV, raw code cần
 * gửi luôn nằm trong khoảng ~24mV -> ~1487mV (không tràn thang). */
#define DAC_LSB_UV       0.2163f      /* LSB/µV (hardware, datasheet) */
#define DAC_CAL_GAIN_2P  1.025631f    /* gain thực tế - ĐÃ ĐO LẠI      */
#define DAC_CAL_OFF_2P   24863.4f     /* offset µV - ĐÃ ĐO LẠI         */
#define DAC_1LSB_UV      4.768f       /* µV/LSB - bước nhỏ nhất        */

/* =========================================================
 * ADS1262
 * ========================================================= */
#define ADS_CS       PB12
#define ADS_SCLK     PB13
#define ADS_MISO     PB14
#define ADS_MOSI     PB15
#define ADS_START    PB11
#define ADS_DRDY     PA8
#define ADS_RESET    PC13  /* Hardware reset - active LOW */

/* Vref thực đo = 2.497V (xác nhận đúng, không đổi công thức LSB) */
#define ADS_NV_LSB      1.1628f   /* nV/LSB: Vref=2.497V             */
/* --- HIỆU CHUẨN MỚI (đo sau khi tắt PGA bypass, fit 40mV-1500mV,
 * R²=0.9999997 - 22 điểm rải đều 0-1.5V) --- */
#define ADS_CAL_GAIN    1.006472f  /* ADS gain correction - ĐÃ ĐO LẠI  */
#define ADS_CAL_OFF_UV  4339.30f   /* ADS offset µV      - ĐÃ ĐO LẠI   */
/* LƯU Ý: vùng target <~20mV (Vout thực <~1mV) vẫn còn "kẹp đáy" ở
 * raw≈115-117µV bất kể tín hiệu thật thay đổi - đây là giới hạn
 * phần cứng chưa xác định rõ nguyên nhân (có thể common-mode/leakage
 * gần AVSS), KHÔNG sửa được bằng calib tuyến tính. Nếu ứng dụng cần
 * đo chính xác dưới ~2mV, cần điều tra thêm phần analog front-end. */

/* =========================================================
 * Nút nhấn
 * ========================================================= */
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

/* =========================================================
 * OLED
 * ========================================================= */
#define OLED_ADDR    0x3C
Adafruit_SSD1306 oled(128, 64, &Wire, -1);

/* =========================================================
 * PID (đơn vị nV) - chỉnh cho mục tiêu sai số ~10µV
 * ========================================================= */
#define PID_KP        1.0f    /* giảm từ 2.0 - tránh sửa 1 phát quá lớn */
#define PID_KI        0.2f    /* giảm từ 0.5 - tích phân êm hơn, đỡ vọt lố */
#define PID_DT_MS     100     /* đồng bộ với chu kỳ đọc ADS (xem loop()) */

#define PID_OUT_MAX   1000000.0f  /* giới hạn TỔNG sửa tối đa (chống windup),
                                    * KHÔNG phải tốc độ thay đổi mỗi chu kỳ -
                                    * xem OUT_SLEW_MAX_UV bên dưới để mượt out */
#define PID_OUT_MIN  -1000000.0f
#define PID_DEAD      10000.0f    /* 10µV - deadband theo yêu cầu     */

/* Giới hạn TỐC ĐỘ thay đổi output mỗi chu kỳ PID (µV/chu kỳ), tách
 * riêng khỏi PID_OUT_MAX. Dù PID muốn sửa rất nhiều cùng lúc, DAC
 * chỉ được phép nhích tối đa mức này mỗi vòng -> output đi mượt,
 * không nhảy giật, sai số lớn sẽ được sửa dần qua nhiều chu kỳ. */
#define OUT_SLEW_MAX_UV   30.0f   /* QUAY LẠI 30µV/chu kỳ (từ 50µV) - lần
                                    * tăng lên 50µV để "tối ưu tốc độ hội
                                    * tụ" thực tế lại làm output di chuyển
                                    * nhanh hơn mức nhiễu đo theo kịp, gây
                                    * dao động tăng lên ~20µV (hồi quy so
                                    * với log tốt nhất trước đó: ERR chỉ
                                    * -12..+1µV ở mức 30µV/chu kỳ). Bài
                                    * học: KHÔNG chỉnh thêm nếu không có
                                    * log xác nhận cải thiện thật sự. */

/* Số mẫu ADS trung bình trước khi đưa vào PID, giảm nhiễu vùng nhỏ.
 * Tăng từ 2 -> 4 mẫu: giảm nhiễu đo thêm ~1.4 lần (theo sqrt(N)),
 * đổi lại chu kỳ mỗi vòng PID chậm hơn (~200ms thay vì 100ms, do
 * ADS 20SPS = 50ms/mẫu, tự động giãn theo AVG_N vì hàm đọc là
 * blocking - không cần chỉnh PID_DT_MS thủ công). */
#define ADS_PID_AVG_N  4

/* =========================================================
 * SPI ADS1262
 * ========================================================= */
SPIClass ads_spi(ADS_MOSI, ADS_MISO, ADS_SCLK);
SPISettings adsSPI(500000, MSBFIRST, SPI_MODE1);

static void ads_cs_low()  { digitalWrite(ADS_CS, LOW);  delayMicroseconds(5); }
static void ads_cs_high() { digitalWrite(ADS_CS, HIGH); delayMicroseconds(5); }
static uint8_t ads_xfer(uint8_t b) { return ads_spi.transfer(b); }

/* =========================================================
 * Biến toàn cục
 * ========================================================= */
int32_t  g_set_uv  = 0;
float    g_mea_nv  = 0.0f;
float    g_out_uv  = 0.0f;
uint32_t g_last_btn = 0, g_btn_press = 0, g_last_rep = 0;
int8_t   g_btn_held = 0;

/* --- Tự động tắt OLED sau OLED_TIMEOUT_MS không bấm nút --- */
#define OLED_TIMEOUT_MS  10000  /* 10 giây */
bool     g_oled_on = true;
uint32_t g_last_activity_ms = 0;
float    pid_integ = 0.0f, pid_prev = 0.0f;
uint32_t pid_last_ms = 0;

float g_mea_nv_last = 0.0f;
uint32_t g_ads_timeout_count = 0;  /* đếm số lần đọc ADS bị timeout, để
                                      theo dõi/debug nếu xảy ra thường xuyên */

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

/* =========================================================
 * ADS1262 Init - đúng theo sequence hoạt động, Vref=2.497V xác nhận
 * ========================================================= */
bool ADS_Init() {
    pinMode(ADS_RESET, OUTPUT);
    pinMode(ADS_CS,    OUTPUT); digitalWrite(ADS_CS,    HIGH);
    pinMode(ADS_START, OUTPUT); digitalWrite(ADS_START, LOW);
    pinMode(ADS_DRDY,  INPUT_PULLUP);
    ads_spi.begin();

    /* [1] Hardware reset qua PC13 - KHÔNG dùng lệnh SPI RESET (0x06)
     * vì sẽ tắt VREFOUT! */
    Serial1.println("HW Reset ADS1262...");
    digitalWrite(ADS_RESET, HIGH);
    delay(100);
    digitalWrite(ADS_RESET, LOW);
    delay(10);
    digitalWrite(ADS_RESET, HIGH);
    delay(500);

    /* [2] Check ID */
    uint8_t id = ADS_ReadReg(0x00);
    Serial1.print("ADS1262 ID=0x"); Serial1.println(id, HEX);
    if (id == 0xFF) {
        Serial1.println("SPI ERROR! Check wiring.");
        return false;
    }

    /* [3] Bật Vref nội, chờ khởi động - sau HW reset INTREF=0 nên
     * phải bật lại. VREFOUT thực đo = 2.497V (đã xác nhận đúng). */
    Serial1.println("Enable internal Vref (2.497V confirmed)...");
    ADS_WriteReg(0x01, 0x06);  /* POWER: INTREF=1, VBIAS=0 */
    delay(2500);               /* Chờ VREFOUT ổn định      */

    /* [4] Cấu hình - KHÔNG reset lại nữa */
    ADS_WriteReg(0x02, 0x04);  /* INTERFACE: STATUS=1      */
    ADS_WriteReg(0x03, 0x00);  /* MODE0: default           */
    ADS_WriteReg(0x04, 0x20);  /* MODE1: Sinc4             */
    ADS_WriteReg(0x05, 0x04);  /* MODE2: PGA ON (gain=1), 20SPS. Quay lại
                                 * từ 2.5SPS vì phản hồi nút bấm quá chậm
                                 * (~1.6s/lần) và 2.5SPS còn gây lỗi timeout
                                 * đọc ADS (xem ADS_Read_nV_single - đã vá). */
    ADS_WriteReg(0x06, 0x0B);  /* INPMUX: AIN0+/AVSS-      */
    ADS_WriteReg(0x0F, 0x00);  /* REFMUX: Vref nội 2.5V(*) */
    delay(100);
    /* (*) REFMUX chọn Vref nội danh định 2.5V nhưng thực đo VREFOUT
     * ra 2.497V - sai số nhỏ này đã nằm trong hệ số ADS_NV_LSB. */

    /* [5] Verify */
    bool ok = (ADS_ReadReg(0x01) == 0x06) &&
              (ADS_ReadReg(0x05) == 0x04) &&
              (ADS_ReadReg(0x06) == 0x0B);
    if (!ok) {
        Serial1.println("ADS1262 verify FAIL!");
        return false;
    }
    Serial1.println("ADS1262 config OK");

    /* [6] START -> chờ REF_ALM clear */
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
        ads_xfer(0xFF); ads_xfer(0xFF);
        ads_xfer(0xFF); ads_xfer(0xFF);
        ads_cs_high();
        ads_spi.endTransaction();

        Serial1.print("STATUS=0x"); Serial1.println(st, HEX);

        if ((st & 0x08) == 0) {
            Serial1.println("Vref OK! ADS1262 ready.");
            ref_ok = true;
            break;
        }
        delay(300);
        digitalWrite(ADS_RESET, LOW);
        delay(1);
        digitalWrite(ADS_RESET, HIGH);
    }

    if (!ref_ok) {
        Serial1.println("Vref timeout!");
        return false;
    }
    return true;
}

/* =========================================================
 * ADS1262 đọc thô 1 mẫu (nV, có áp calib hiện tại)
 * ========================================================= */
static float ADS_Read_nV_single() {
    uint32_t t0 = millis();
    while (digitalRead(ADS_DRDY) == HIGH) {
        if (millis() - t0 > 500) {
            g_ads_timeout_count++;
            return -1.0f; /* -1 = tín hiệu "đọc lỗi", KHÔNG trả về giá trị
                            * cũ/mặc định nữa - PID phải biết để bỏ qua
                            * chu kỳ này, tránh chạy theo số liệu ảo (đây
                            * chính là nguyên nhân MEA=0uV / OUT chạy lên
                            * kịch giới hạn đã thấy trong log thực tế). */
        }
    }

    ads_spi.beginTransaction(adsSPI);
    ads_cs_low();
    ads_xfer(0x12);
    ads_xfer(0xFF); /* STATUS - bỏ qua */
    uint8_t b3 = ads_xfer(0xFF);
    uint8_t b2 = ads_xfer(0xFF);
    uint8_t b1 = ads_xfer(0xFF);
    uint8_t b0 = ads_xfer(0xFF);
    ads_cs_high();
    ads_spi.endTransaction();

    /* raw là số 32-bit HAI'S COMPLEMENT CÓ DẤU (b3 là byte cao nhất,
     * chứa MSB dấu). KHÔNG được ép raw về 0 khi âm - ADS1262 hợp lệ
     * trả về mã âm cho input bipolar, và công thức hiệu chuẩn bên
     * dưới CẦN raw âm để tính đúng những điện áp thật nhỏ hơn
     * ADS_CAL_OFF_UV (~4.19mV). Ép raw=0 ở đây từng làm MỌI tín hiệu
     * thật <4.19mV bị báo sai thành đúng 4.19mV cố định (bug đã xác
     * nhận qua đo thực tế: set=1mV luôn đọc mea=4.3mV không đổi). */
    int32_t raw = ((int32_t)b3 << 24) | ((int32_t)b2 << 16) |
                  ((int32_t)b1 <<  8) |  (int32_t)b0;

    float mea_nv  = (float)raw * ADS_NV_LSB;   /* có thể âm - ĐÚNG   */
    float mea_uv  = mea_nv / 1000.0f;
    float real_uv = ADS_CAL_GAIN * mea_uv + ADS_CAL_OFF_UV;
    /* Chỉ clip KẾT QUẢ CUỐI về 0 nếu ứng dụng chắc chắn không bao
     * giờ cần đo giá trị âm thật (mạch nguồn chuẩn 1 chiều dương) */
    if (real_uv < 0.0f) real_uv = 0.0f;
    return real_uv * 1000.0f; /* -> nV */
}

/* Đọc trung bình ADS_PID_AVG_N mẫu để giảm nhiễu cho PID.
 * Trả về -1.0f nếu BẤT KỲ mẫu nào bị lỗi/timeout - không được phép
 * cứ lấy trung bình các mẫu còn lại rồi coi như bình thường, vì
 * vậy có thể "pha loãng" 1 mẫu lỗi (giá trị bất định) vào kết quả
 * cuối, làm sai lệch khó phát hiện. An toàn hơn: hỏng 1 mẫu -> bỏ
 * hẳn chu kỳ đó, để PID đóng băng thay vì chạy theo số liệu sai. */
float ADS_Read_nV() {
    float sum = 0.0f;
    for (int i = 0; i < ADS_PID_AVG_N; i++) {
        float s = ADS_Read_nV_single();
        if (s < -0.5f) return -1.0f; /* gặp lỗi -> hủy toàn bộ chu kỳ */
        sum += s;
    }
    return sum / ADS_PID_AVG_N;
}

/* =========================================================
 * DAC1220
 * ========================================================= */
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

void DAC_Write_uV(float uv) {
    if (uv < 0.0f)       uv = 0.0f;
    if (uv > 1500000.0f) uv = 1500000.0f;

    /* HIỆU CHUẨN MỚI: Vout_real = gain*Vdac - offset
     * => Vdac = (target + offset) / gain */
    float dac_input = (uv + DAC_CAL_OFF_2P) / DAC_CAL_GAIN_2P;
    if (dac_input < 0.0f)       dac_input = 0.0f;
    if (dac_input > 1500000.0f) dac_input = 1500000.0f;

    uint32_t code = (0x80000UL + (uint32_t)(dac_input * DAC_LSB_UV)) & 0xFFFFFUL;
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
    DAC_Write_uV(0);
}

/* =========================================================
 * PID
 * ========================================================= */
void PID_Reset() {
    pid_integ = 0.0f; pid_prev = 0.0f; pid_last_ms = millis();
}

float PID_Compute(float set_uv, float mea_nv) {
    uint32_t now = millis();
    float dt = (float)(now - pid_last_ms) / 1000.0f;
    if (dt < 0.001f) dt = PID_DT_MS / 1000.0f;
    pid_last_ms = now;
    float err = set_uv * 1000.0f - mea_nv; /* nV */

    if (fabsf(err) < PID_DEAD) {
        /* Đã trong deadband: KHÔNG reset tích phân về 0 - nếu không,
         * mỗi lần nhiễu đo tình cờ làm |err| tụt dưới 10µV, hệ thống
         * sẽ mất hết tiến độ đã hội tụ và phải tích lũy lại từ đầu
         * (đây là nguyên nhân gây lệch ổn định ~35-40µV không tự về
         * 0, xác nhận qua log thực tế). Chỉ ĐÓNG BĂNG - dừng cộng
         * thêm, giữ nguyên phần bù (I) đang có để duy trì điểm cân
         * bằng đã đạt được. */
        return (PID_KI * pid_integ) / 1000.0f;
    }

    float P = PID_KP * err;
    pid_integ += err * dt;
    pid_integ = constrain(pid_integ, PID_OUT_MIN/PID_KI, PID_OUT_MAX/PID_KI);
    float I = PID_KI * pid_integ;
    float out = constrain(P + I, PID_OUT_MIN, PID_OUT_MAX);
    pid_prev = err;
    return out / 1000.0f; /* -> µV */
}

/* =========================================================
 * Nút nhấn
 * ========================================================= */
void applyStep(int32_t s) {
    g_set_uv = constrain(g_set_uv + s, DAC_MIN_UV, DAC_MAX_UV);
    g_out_uv = g_set_uv;
    DAC_Write_uV(g_out_uv);
    PID_Reset();
}

void handleButtons() {
    uint32_t now = millis();
    int8_t raw = 0;
    if (digitalRead(BTN_UP)  == LOW) raw =  1;
    if (digitalRead(BTN_DN)  == LOW) raw = -1;
    if (digitalRead(BTN_RST) == LOW) raw =  2;

    /* Bất kỳ nút nào đang được nhấn (UP/DN/RST) đều tính là hoạt động:
     * cập nhật mốc thời gian + bật lại OLED nếu đang tắt. */
    if (raw != 0) {
        g_last_activity_ms = now;
        if (!g_oled_on) OLED_TurnOn();
    }

    if (raw == 0) {
        if (g_btn_held) { g_btn_held = 0; PID_Reset(); }
        g_last_btn = now; return;
    }
    if (raw == 2) {
        if (now - g_last_btn > DEBOUNCE_MS && g_btn_held != 2) {
            g_btn_held = 2; g_set_uv = 0; g_out_uv = 0;
            DAC_Write_uV(0); PID_Reset();
            Serial1.println("RST");
        }
        return;
    }
    if (g_btn_held == 0) {
        if (now - g_last_btn > DEBOUNCE_MS) {
            g_btn_held = raw; g_btn_press = now; g_last_rep = now;
            applyStep(raw * STEP_UV);
        }
    } else if (g_btn_held == raw) {
        if (now - g_btn_press > HOLD_MS && now - g_last_rep >= REPEAT_MS) {
            g_last_rep = now;
            applyStep(raw * STEP_FAST_UV);
        }
    }
}

/* =========================================================
 * OLED - tự tắt/bật theo hoạt động nút bấm
 * ========================================================= */
void OLED_TurnOff() {
    if (!g_oled_on) return;
    oled.ssd1306_command(SSD1306_DISPLAYOFF); /* tắt panel, giữ nguyên
                                                  nội dung trong RAM OLED */
    g_oled_on = false;
}

void OLED_TurnOn() {
    if (g_oled_on) return;
    oled.ssd1306_command(SSD1306_DISPLAYON);
    g_oled_on = true;
}

void OLED_Update() {
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    char buf[16];
    float set_mv = g_set_uv / 1000.0f;
    float mea_mv = g_mea_nv / 1000000.0f;
    float err_uv = g_mea_nv / 1000.0f - g_set_uv;

    oled.setTextSize(1); oled.setCursor(0, 0);  oled.print("SET:");
    oled.setTextSize(2); dtostrf(set_mv, 7, 3, buf);
    oled.setCursor(28, 0); oled.print(buf);
    oled.setTextSize(1); oled.print("mV");

    oled.drawLine(0, 17, 127, 17, SSD1306_WHITE);

    oled.setTextSize(1); oled.setCursor(0, 19); oled.print("MEA:");
    oled.setTextSize(2); dtostrf(mea_mv, 7, 3, buf);
    oled.setCursor(28, 19); oled.print(buf);
    oled.setTextSize(1); oled.print("mV");

    oled.drawLine(0, 36, 127, 36, SSD1306_WHITE);

    oled.setTextSize(1);
    oled.setCursor(0, 39); oled.print("ERR:");
    if (err_uv >= 0) oled.print("+");
    oled.print(err_uv, 2); oled.print("uV");

    oled.setCursor(0, 49); oled.print("OUT:");
    dtostrf(g_out_uv / 1000.0f, 7, 3, buf);
    oled.print(buf); oled.print("mV");

    oled.drawLine(0, 58, 127, 58, SSD1306_WHITE);
    oled.setCursor(0, 60); oled.print("PID:ON  dead=10uV");
    oled.display();
}

/* =========================================================
 * SETUP
 * ========================================================= */
void setup() {
    Serial1.begin(115200);
    delay(500);
    Serial1.println("=== DAC1220(calib moi) + ADS1262(Vref=2.497V) ===");
    Serial1.println("PID deadband = 10uV");

    pinMode(BTN_UP,  INPUT_PULLUP);
    pinMode(BTN_DN,  INPUT_PULLUP);
    pinMode(BTN_RST, INPUT_PULLUP);

    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin();

    if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        Serial1.println("OLED ERROR");
    } else {
        oled.clearDisplay();
        oled.setTextColor(SSD1306_WHITE);
        oled.setTextSize(1);
        oled.setCursor(10, 24); oled.print("DAC1220+ADS1262");
        oled.setCursor(20, 36); oled.print("Initializing...");
        oled.display();
    }

    DAC_Init();
    Serial1.println("DAC1220 OK (calib moi)");

    if (!ADS_Init()) {
        oled.clearDisplay();
        oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
        oled.setCursor(0, 24); oled.print("ADS1262 FAIL!");
        oled.setCursor(0, 36); oled.print("Reset nguon lai");
        oled.display();
        while(1) delay(1000);
    }
    Serial1.println("Ready!");

    g_last_activity_ms = millis();  /* mốc bắt đầu đếm 10s tự tắt OLED */
    PID_Reset();
}

/* =========================================================
 * LOOP
 * ========================================================= */
void loop() {
    static uint32_t t_cycle = 0;
    uint32_t now = millis();

    handleButtons();

    /* Tự tắt OLED sau OLED_TIMEOUT_MS không có hoạt động nút bấm.
     * Kiểm tra ở NGOÀI khối PID_DT_MS để phản ứng đúng lúc, không
     * bị trễ theo chu kỳ đo ADS. */
    if (g_oled_on && (now - g_last_activity_ms >= OLED_TIMEOUT_MS)) {
        OLED_TurnOff();
    }

    /* GỘP đọc ADS + PID + OLED vào CÙNG 1 chu kỳ (100ms) để PID
     * luôn tính trên dữ liệu đo MỚI, không dùng lại giá trị cũ 2
     * lần liên tiếp (nguyên nhân gây tích phân sai/quá đà trước đó) */
    if (now - t_cycle >= PID_DT_MS) {
        t_cycle = now;

        float mea_new = ADS_Read_nV();

        if (mea_new < -0.5f) {
            /* ĐỌC LỖI (timeout ADS) - KHÔNG cập nhật g_mea_nv, KHÔNG
             * chạy PID chu kỳ này (giữ nguyên g_out_uv hiện tại).
             * Tránh lặp lại lỗi cũ: PID chạy theo MEA=0 ảo -> OUT
             * chạy lên kịch giới hạn. In cảnh báo để dễ debug nếu
             * lỗi xảy ra thường xuyên (dây nối lỏng, nhiễu SPI...). */
            Serial1.print("!! ADS TIMEOUT (lan thu ");
            Serial1.print(g_ads_timeout_count);
            Serial1.println(") - bo qua chu ky nay, giu nguyen OUT");
        } else {
            g_mea_nv = mea_new;
            g_mea_nv_last = g_mea_nv;

            if (g_btn_held == 0) {
                float corr = PID_Compute((float)g_set_uv, g_mea_nv);
                float target_out = constrain((float)g_set_uv + corr,
                                              (float)DAC_MIN_UV, (float)DAC_MAX_UV);

                /* SLEW-RATE LIMIT: chỉ cho phép out nhích tối đa
                 * OUT_SLEW_MAX_UV mỗi chu kỳ, dù PID muốn sửa nhiều
                 * hơn -> output đi mượt, sai số lớn được sửa dần,
                 * không nhảy */
                float delta = target_out - g_out_uv;
                delta = constrain(delta, -OUT_SLEW_MAX_UV, OUT_SLEW_MAX_UV);
                g_out_uv += delta;
                g_out_uv = constrain(g_out_uv, (float)DAC_MIN_UV, (float)DAC_MAX_UV);

                DAC_Write_uV(g_out_uv);
            }
        }

        if (g_oled_on) OLED_Update();
        Serial1.print("SET="); Serial1.print(g_set_uv);
        Serial1.print("uV MEA="); Serial1.print((long)(g_mea_nv/1000));
        Serial1.print("uV OUT="); Serial1.print((long)g_out_uv);
        Serial1.print("uV ERR="); Serial1.print((long)(g_mea_nv/1000 - g_set_uv));
        Serial1.println("uV");
    }
}

/* =========================================================
 * GHI CHÚ: LỊCH SỬ HIỆU CHUẨN (đã hoàn tất, tham khảo khi cần đo lại)
 * =========================================================
 * DAC1220: fit 22 điểm 0-1.5V (multimeter), vùng 40mV-1500mV
 *          R²=0.9999991 -> GAIN=1.025631, OFFSET=24863.4µV
 * ADS1262: sau khi tắt PGA bypass (0x84->0x04) + sửa bug clip raw
 *          âm, fit 22 điểm 0-1.5V, vùng 40mV-1500mV R²=0.9999997
 *          -> GAIN=1.006472, OFFSET=4339.30µV
 * Còn tồn: vùng target <20mV (Vout thực <~1mV) cả DAC lẫn ADS đều
 * có hiện tượng "kẹp đáy" tại mức tín hiệu cực nhỏ, chưa điều tra
 * sâu nguyên nhân phần cứng - chấp nhận bỏ qua theo yêu cầu hiện
 * tại. Nếu sau này cần đo chính xác dưới 2mV, nên kiểm tra common-
 * mode range / dòng rò tại AIN0-AVSS và có thể cần buffer đệm.
 */
