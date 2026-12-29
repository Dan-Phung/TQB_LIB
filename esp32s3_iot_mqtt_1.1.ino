/*
  ESP32-S3: SHT3x + SCD40 + GY-302 (BH1750) + OLED U8g2
            + Cam bien bui min Sharp GP2Y1014AU0F (GPIO10 pulse, GPIO3 ADC)
            + 3 LED trang thai (G=GPIO1, B=GPIO2, R=GPIO42)
            + Mic I2S (INMP441) + Amply I2S (MAX98357A) canh bao on ao

  I2C   : SCL = GPIO9,  SDA = GPIO8
  DUST  : PULSE = GPIO10 (qua R_B=1k -> NPN SS8050), ADC = GPIO3 (cau phan ap R2=10k, R3=20k, Cf=1nF)
  LED   : G_LED = GPIO1 (R7=330), B_LED = GPIO2 (R8=100), R_LED = GPIO42 (R9=330)
  MIC   : SCK = GPIO4,  WS = GPIO5,  SD = GPIO6    (I2S_NUM_0)
  AMPLY : LRC = GPIO16, BCLK = GPIO15, DIN = GPIO7 (I2S_NUM_1)

  Thu vien can cai (Library Manager):
    - U8g2, Adafruit SHT31 Library, Sensirion I2C SCD4x, BH1750, PubSubClient
  (I2S va ADC dung driver co san trong core ESP32, khong can cai them)

  Hoat dong: neu tieng on vuot nguong NOISE_THRESHOLD_DB lien tuc du lau,
  loa se phat am bao nhac "giu im lang", OLED hien canh bao va LED do nhay.
*/

#include <Wire.h>
#include <U8g2lib.h>
#include <Adafruit_SHT31.h>
#include <SensirionI2cScd4x.h>
#include <BH1750.h>
#include "driver/i2s.h"

// ===================== I2C =====================
#define I2C_SCL 9
#define I2C_SDA 8

// ===== Chon chip man hinh: 1 = SSD1306, 2 = SH1106 =====
#define OLED_CHIP 2

#define OLED_ADDR   0x3C
#define SHT_ADDR    0x44
#define BH1750_ADDR 0x23

// ===================== I2S =====================
// --- MIC (INMP441): chan L/R noi GND ---
#define I2S_MIC_PORT I2S_NUM_0
#define MIC_SCK_PIN  4    // Bit Clock (SCK)
#define MIC_WS_PIN   5    // L/R Clock (WS)
#define MIC_SD_PIN   6    // Data Out (SD)

// --- AMPLY (MAX98357A) ---
#define I2S_SPK_PORT I2S_NUM_1
#define SPK_SD_PIN   7    // DIN
#define SPK_SCK_PIN  15   // BCLK
#define SPK_WS_PIN   16   // LRC

#define SAMPLE_RATE  16000   // 16kHz (chuan giong noi)

// ===================== LED TRANG THAI (Active HIGH) =====================
#define LED_G_PIN    1    // Xanh la (R7 = 330 ohm)
#define LED_B_PIN    2    // Xanh duong (R8 = 100 ohm)
#define LED_R_PIN    42   // Do (R9 = 330 ohm)

// Nguong canh bao cho LED do (ngoai canh bao on)
#define CO2_WARN_PPM       1000
#define DUST_WARN_UGM3     75.0f

// Che do LED: 0 = tu dong theo trang thai, 1 = tat het, 2 = thu nghiem
volatile int ledMode = 0;

// ===================== CAM BIEN BUI MIN (Sharp GP2Y1014AU0F) =====================
#define DUST_ADC_PIN   3    // ADC1_CH2 sau cau phan ap R2=10k, R3=20k, Cf=1nF
#define DUST_PULSE_PIN 10   // Xung kich Q_DUST (NPN SS8050) qua R_B=1k -> HIGH = bat IR LED
#define DUST_R2_KOHM   10.0f
#define DUST_R3_KOHM   20.0f
#define DUST_DIV_RATIO ((DUST_R2_KOHM + DUST_R3_KOHM) / DUST_R3_KOHM)   // = 1.5
#define DUST_SAMPLES   10   // so xung lay trung binh moi lan doc

// ===================== CANH BAO ON =====================
#define NOISE_THRESHOLD_DB   65     // nguong on (dB uoc luong, chua hieu chuan)
#define TRIGGER_BLOCKS       20     // so khoi lien tiep vuot nguong (~20 x 16ms = 0.3s)
#define ALERT_COOLDOWN_MS    8000   // sau moi lan nhac, doi bao lau moi nhac lai
#define SPK_VOLUME           0.4f   // am luong loa 0.0 - 1.0
#define MUTE_SPEAKER         1      // 1 = tat tieng loa (de test o thu vien), 0 = bat loa binh thuong
#define ALERT_SHOW_MS        3000   // thoi gian hien canh bao tren OLED

// Tu dong bat giong noi neu co file "keep_silence.h" trong thu muc project
#if defined(__has_include) && __has_include("keep_silence.h")
  #define USE_VOICE_SAMPLE 1
  #include "keep_silence.h"   // const int16_t keep_silence_pcm[]; const size_t keep_silence_len;
#else
  #define USE_VOICE_SAMPLE 0
#endif

// ===================== DOI TUONG =====================
#if OLED_CHIP == 1
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, I2C_SCL, I2C_SDA);
#else
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, I2C_SCL, I2C_SDA);
#endif

Adafruit_SHT31 sht = Adafruit_SHT31(&Wire);
SensirionI2cScd4x scd4x;
BH1750 lightMeter(BH1750_ADDR);

bool oledOk = false, shtOk = false, scdOk = false, bhOk = false, dustOk = false;
volatile bool micOk = false, spkOk = false;

float shtTemp = NAN, shtHum = NAN;
float scdTemp = NAN, scdHum = NAN;
uint16_t co2 = 0;
float lux = NAN;
float dustUgm3 = NAN;
float dustVo = NAN;

volatile float noiseDb = 0;            // muc on hien tai (dB uoc luong)
volatile unsigned long alertShowUntil = 0;

unsigned long lastShtRead = 0, lastScdRead = 0, lastBhRead = 0, lastDustRead = 0, lastDraw = 0, lastLedUpdate = 0;

// ===== Bien dung chung voi MQTT =====
volatile int noiseThreshold = NOISE_THRESHOLD_DB;   // nguong on, co the doi tu xa qua MQTT
volatile bool alertEventPending = false;            // task am thanh bao co su kien -> gui MQTT
volatile bool testAlertRequest = false;             // he thong yeu cau loa phat thu

#include "mqtt_iot.h"   // WiFi + MQTT (can cac bien o tren)

// ===================== I2C TIEN ICH =====================
bool i2cDeviceExists(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void scanI2C() {
  Serial.println("Quet I2C...");
  for (uint8_t addr = 1; addr < 127; addr++) {
    if (i2cDeviceExists(addr)) Serial.printf("  Tim thay thiet bi tai 0x%02X\n", addr);
  }
  Serial.println("Quet xong.");
}

// ===================== I2S: MIC =====================
bool micInit() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = MIC_SCK_PIN;
  pins.ws_io_num = MIC_WS_PIN;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = MIC_SD_PIN;

  if (i2s_driver_install(I2S_MIC_PORT, &cfg, 0, NULL) != ESP_OK) return false;
  if (i2s_set_pin(I2S_MIC_PORT, &pins) != ESP_OK) return false;
  i2s_zero_dma_buffer(I2S_MIC_PORT);
  return true;
}

// ===================== I2S: AMPLY =====================
bool spkInit() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;   // stereo, ghi trung 2 kenh
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = true;

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = SPK_SCK_PIN;
  pins.ws_io_num = SPK_WS_PIN;
  pins.data_out_num = SPK_SD_PIN;
  pins.data_in_num = I2S_PIN_NO_CHANGE;

  if (i2s_driver_install(I2S_SPK_PORT, &cfg, 0, NULL) != ESP_OK) return false;
  if (i2s_set_pin(I2S_SPK_PORT, &pins) != ESP_OK) return false;
  i2s_zero_dma_buffer(I2S_SPK_PORT);
  return true;
}

void spkSilence(int ms) {
  const int frames = 256;
  int16_t out[frames * 2] = {0};
  int total = SAMPLE_RATE * ms / 1000;
  while (total > 0) {
    int n = min(frames, total);
    size_t w;
    i2s_write(I2S_SPK_PORT, out, n * 4, &w, portMAX_DELAY);
    total -= n;
  }
}

void spkBeep(float freq, int ms) {
  const int frames = 256;
  int16_t out[frames * 2];
  int total = SAMPLE_RATE * ms / 1000;
  int fade = SAMPLE_RATE * 5 / 1000;   // fade 5ms de tranh tieng "bop"
  float phase = 0, inc = 2.0f * PI * freq / SAMPLE_RATE;
  int done = 0;
  while (done < total) {
    int n = min(frames, total - done);
    for (int i = 0; i < n; i++) {
      int idx = done + i;
      float env = 1.0f;
      if (idx < fade) env = idx / (float)fade;
      else if (total - idx < fade) env = (total - idx) / (float)fade;
      int16_t v = (int16_t)(sinf(phase) * env * SPK_VOLUME * 30000.0f);
      phase += inc;
      if (phase > 2.0f * PI) phase -= 2.0f * PI;
      out[2 * i] = v;
      out[2 * i + 1] = v;
    }
    size_t w;
    i2s_write(I2S_SPK_PORT, out, n * 4, &w, portMAX_DELAY);
    done += n;
  }
}

#if USE_VOICE_SAMPLE
void spkPlayPcm(const int16_t *data, size_t len) {
  const int frames = 256;
  int16_t out[frames * 2];
  size_t done = 0;
  while (done < len) {
    int n = (int)min((size_t)frames, len - done);
    for (int i = 0; i < n; i++) {
      int16_t v = (int16_t)(data[done + i] * SPK_VOLUME);
      out[2 * i] = v;
      out[2 * i + 1] = v;
    }
    size_t w;
    i2s_write(I2S_SPK_PORT, out, n * 4, &w, portMAX_DELAY);
    done += n;
  }
}
#endif

void playAlert() {
#if MUTE_SPEAKER
  return;
#endif
#if USE_VOICE_SAMPLE
  spkPlayPcm(keep_silence_pcm, keep_silence_len);
#else
  // "ding - ding - dong" nhac giu im lang
  spkBeep(880, 180);
  spkSilence(80);
  spkBeep(880, 180);
  spkSilence(80);
  spkBeep(660, 350);
#endif
  spkSilence(100);
}

// ===================== TASK AM THANH (core 0) =====================
void audioTask(void *param) {
  const int N = 256;
  static int32_t buf[N];
  int overCount = 0;
  int warmup = 20;                 // bo qua ~0.3s dau cho mic on dinh
  unsigned long lastAlert = 0;
  bool hasAlerted = false;

  for (;;) {
    size_t bytes = 0;
    i2s_read(I2S_MIC_PORT, buf, sizeof(buf), &bytes, portMAX_DELAY);
    int n = bytes / 4;
    if (n == 0) continue;

    // INMP441: du lieu 24-bit nam trong khung 32-bit -> dich 8 bit
    double sum = 0, sumSq = 0;
    for (int i = 0; i < n; i++) {
      double s = (double)(buf[i] >> 8);
      sum += s;
      sumSq += s * s;
    }
    double mean = sum / n;
    double var = sumSq / n - mean * mean;      // tru DC offset cua mic
    double rms = sqrt(var > 0 ? var : 0);
    if (rms < 1) rms = 1;
    // INMP441: -26 dBFS tuong ung 94 dB SPL  ->  dB SPL ~ dBFS + 120
    float dbfs = 20.0f * log10f((float)(rms / 8388608.0));
    float db = dbfs + 120.0f;
    if (db < 0) db = 0;
    noiseDb = noiseDb * 0.7f + db * 0.3f;      // lam muot

    if (warmup > 0) { warmup--; continue; }

    // Lenh "test" tu he thong MQTT: phat thu am bao (khong gui su kien)
    if (testAlertRequest && spkOk) {
      testAlertRequest = false;
      alertShowUntil = millis() + ALERT_SHOW_MS;
      playAlert();
      for (int k = 0; k < 20; k++) {
        i2s_read(I2S_MIC_PORT, buf, sizeof(buf), &bytes, portMAX_DELAY);
      }
      overCount = 0;
      continue;
    }

    bool inCooldown = hasAlerted && (millis() - lastAlert < ALERT_COOLDOWN_MS);
    if (noiseDb > noiseThreshold && !inCooldown) overCount++;
    else overCount = 0;

    if (overCount >= TRIGGER_BLOCKS && spkOk) {
      alertShowUntil = millis() + ALERT_SHOW_MS;
      alertEventPending = true;   // bao ve he thong qua MQTT
      Serial.printf(">>> ON AO: %.0f dB > %d dB -> phat canh bao\n", noiseDb, (int)noiseThreshold);
      playAlert();

      // xa bo am thanh loa thu vao mic
      for (int k = 0; k < 20; k++) {
        i2s_read(I2S_MIC_PORT, buf, sizeof(buf), &bytes, portMAX_DELAY);
      }
      overCount = 0;
      lastAlert = millis();
      hasAlerted = true;
    }
  }
}

// ===================== OLED =====================
void drawStartup() {
  if (!oledOk) return;
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 8, "TRANG THAI THIET BI");
  u8g2.drawHLine(0, 11, 128);

  char buf[24];
  snprintf(buf, sizeof(buf), "OLED:%s", oledOk ? "OK" : "LOI");   u8g2.drawStr(0, 23, buf);
  snprintf(buf, sizeof(buf), "SHT3x:%s", shtOk ? "OK" : "LOI");   u8g2.drawStr(66, 23, buf);
  snprintf(buf, sizeof(buf), "SCD40:%s", scdOk ? "OK" : "LOI");   u8g2.drawStr(0, 35, buf);
  snprintf(buf, sizeof(buf), "BH1750:%s", bhOk ? "OK" : "LOI");   u8g2.drawStr(66, 35, buf);
  snprintf(buf, sizeof(buf), "MIC:%s", micOk ? "OK" : "LOI");     u8g2.drawStr(0, 47, buf);
  snprintf(buf, sizeof(buf), "AMP:%s", spkOk ? "OK" : "LOI");     u8g2.drawStr(66, 47, buf);
  snprintf(buf, sizeof(buf), "DUST:%s", dustOk ? "OK" : "LOI");   u8g2.drawStr(0, 59, buf);
  u8g2.drawStr(66, 59, "LED:OK");
  u8g2.sendBuffer();
}

void draw() {
  if (!oledOk) return;
  char buf[32];

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);

  // Dong 1: canh bao on hoac trang thai cam bien
  if (millis() < alertShowUntil) {
    u8g2.setDrawColor(1);
    u8g2.drawBox(0, 0, 128, 11);
    u8g2.setDrawColor(0);
    u8g2.drawStr(10, 9, "!! HAY GIU IM LANG !!");
    u8g2.setDrawColor(1);
  } else {
    String err = "";
    if (!shtOk) err += "SHT ";
    if (!scdOk) err += "SCD ";
    if (!bhOk)  err += "BH ";
    if (!micOk) err += "MIC ";
    if (!spkOk) err += "AMP ";
    if (!dustOk) err += "BUI ";
    // Luon hien trang thai ONLINE/OFFLINE; neu co cam bien loi thi xen ke moi 3 giay
    bool showErr = err.length() > 0 && ((millis() / 3000) % 2 == 1);
    if (showErr) {
      snprintf(buf, sizeof(buf), "Loi: %s", err.c_str());
      u8g2.drawStr(0, 9, buf);
    } else {
      String ns = netStatusText();
      u8g2.drawStr(0, 9, ns.c_str());
    }
  }
  u8g2.drawHLine(0, 12, 128);

  // Nhiet do + Do am (gop 1 dong de du cho cho cam bien bui)
  if (isnan(shtTemp) && isnan(shtHum)) {
    snprintf(buf, sizeof(buf), "T:--     RH:--");
  } else {
    snprintf(buf, sizeof(buf), "T:%.1fC  RH:%.1f%%", shtTemp, shtHum);
  }
  u8g2.drawStr(0, 23, buf);

  // CO2
  if (co2 == 0) snprintf(buf, sizeof(buf), "CO2     : --");
  else snprintf(buf, sizeof(buf), "CO2     : %u ppm", co2);
  u8g2.drawStr(0, 33, buf);

  // Anh sang
  if (isnan(lux)) snprintf(buf, sizeof(buf), "Anh sang: --");
  else if (lux < 1000) snprintf(buf, sizeof(buf), "Anh sang: %.1f lx", lux);
  else snprintf(buf, sizeof(buf), "Anh sang: %.0f lx", lux);
  u8g2.drawStr(0, 43, buf);

  // Bui min (Sharp GP2Y1014AU0F)
  if (isnan(dustUgm3)) snprintf(buf, sizeof(buf), "Bui min : --");
  else snprintf(buf, sizeof(buf), "Bui min : %.0f ug/m3", dustUgm3);
  u8g2.drawStr(0, 53, buf);

  // Am thanh (muc on / nguong)
  if (!micOk) snprintf(buf, sizeof(buf), "Am thanh: --");
  else snprintf(buf, sizeof(buf), "Am thanh: %.0f/%d dB", (float)noiseDb, (int)noiseThreshold);
  u8g2.drawStr(0, 63, buf);

  u8g2.sendBuffer();
}

// ===================== DOC CAM BIEN =====================
void readSHT() {
  if (!shtOk) return;
  float t = sht.readTemperature();
  float h = sht.readHumidity();
  if (!isnan(t) && !isnan(h)) { shtTemp = t; shtHum = h; }
  else { shtTemp = NAN; shtHum = NAN; }
}

void readSCD() {
  if (!scdOk) return;
  uint16_t c = 0;
  float t = 0, h = 0;
  uint16_t err = scd4x.readMeasurement(c, t, h);
  if (err == 0 && c != 0) { co2 = c; scdTemp = t; scdHum = h; }
}

void readBH() {
  if (!bhOk) return;
  if (lightMeter.measurementReady()) {
    float l = lightMeter.readLightLevel();
    lux = (l < 0) ? NAN : l;
  }
}

// ===================== CAM BIEN BUI MIN (GP2Y1014AU0F) =====================
void dustInit() {
  pinMode(DUST_PULSE_PIN, OUTPUT);
  digitalWrite(DUST_PULSE_PIN, LOW);
  analogSetPinAttenuation(DUST_ADC_PIN, ADC_11db);   // dai do toi da ~3.1V
}

void readDust() {
  uint32_t sumMv = 0;
  for (int i = 0; i < DUST_SAMPLES; i++) {
    digitalWrite(DUST_PULSE_PIN, HIGH);              // bat Q_DUST -> bat LED hong ngoai
    delayMicroseconds(280);                          // cho 0.28ms theo datasheet Sharp
    sumMv += analogReadMilliVolts(DUST_ADC_PIN);     // lay mau tai 280us
    delayMicroseconds(40);                           // tong thoi gian bat = 320us
    digitalWrite(DUST_PULSE_PIN, LOW);               // tat LED hong ngoai
    delayMicroseconds(9680);                         // hoan thanh chu ky 10ms
  }

  float vAdc = (sumMv / (float)DUST_SAMPLES) / 1000.0f;
  float vo = vAdc * DUST_DIV_RATIO;                  // quy doi nguoc qua cau phan ap (10k + 20k) / 20k = 1.5
  dustVo = vo;

  // Sharp GP2Y1014AU0F: Vo ~ 0.6V (sach) -> 3.7-4.2V (bui cao)
  // Neu Vo < 0.05V coi nhu chua cam cam bien hoac dut day
  if (vo < 0.05f) {
    dustOk = false;
    dustUgm3 = NAN;
    return;
  }

  dustOk = true;
  float density = (0.17f * vo - 0.1f) * 1000.0f;     // ug/m3
  if (density < 0.0f) density = 0.0f;
  dustUgm3 = isnan(dustUgm3) ? density : (dustUgm3 * 0.6f + density * 0.4f);   // lam muot
}

// ===================== 
// TRANG THAI =====================
void setLeds(bool g, bool b, bool r) {
  digitalWrite(LED_G_PIN, g ? HIGH : LOW);
  digitalWrite(LED_B_PIN, b ? HIGH : LOW);
  digitalWrite(LED_R_PIN, r ? HIGH : LOW);
}

void ledTestSequence() {
  setLeds(true, false, false);  delay(180);
  setLeds(false, true, false);  delay(180);
  setLeds(false, false, true);  delay(180);
  setLeds(true, true, true);    delay(200);
  setLeds(false, false, false);
}

void ledInit() {
  pinMode(LED_G_PIN, OUTPUT);
  pinMode(LED_B_PIN, OUTPUT);
  pinMode(LED_R_PIN, OUTPUT);
  setLeds(false, false, false);
}

void updateLeds() {
  unsigned long now = millis();

  if (ledMode == 1) {
    setLeds(false, false, false);
    return;
  }
  if (ledMode == 2) {
    // Che do thu nghiem: chay duoi G -> B -> R moi 250ms
    int step = (now / 250) % 3;
    setLeds(step == 0, step == 1, step == 2);
    return;
  }

  // Che do tu dong (ledMode == 0):
  // 1) LED Xanh duong (B_LED): trang thai mang WiFi / MQTT
  int net = mqttState();
  bool blueOn = false;
  if (net == 2) {
    blueOn = true;                           // MQTT ONLINE: sang lien tuc
  } else if (net == 1) {
    blueOn = ((now / 500) % 2) == 0;         // Co WiFi, cho MQTT: nhay cham 1Hz
  } else {
    blueOn = ((now / 150) % 2) == 0;         // Mat WiFi: nhay nhanh
  }

  // 2) LED Do (R_LED) & Xanh la (G_LED): canh bao on ao / chat luong khong khi
  bool noiseAlert = (now < alertShowUntil);
  bool airWarn = (co2 >= CO2_WARN_PPM) || (!isnan(dustUgm3) && dustUgm3 >= DUST_WARN_UGM3);

  bool redOn = false;
  bool greenOn = false;
  if (noiseAlert) {
    redOn = ((now / 120) % 2) == 0;          // Vuot nguong on: LED do nhay nhanh
    greenOn = false;
  } else if (airWarn) {
    redOn = true;                            // CO2 hoac bui cao: LED do sang lien tuc
    greenOn = false;
  } else {
    redOn = false;
    greenOn = true;                          // Moi truong binh thuong: LED xanh la sang
  }

  setLeds(greenOn, blueOn, redOn);
}

// ===================== SETUP / LOOP =====================
void i2cBusRecover() {
  pinMode(I2C_SDA, INPUT_PULLUP);
  if (digitalRead(I2C_SDA) == LOW) {
    Serial.println("[I2C] Canh bao: SDA dang bi keo thap -> dang go ket bus...");
    pinMode(I2C_SCL, OUTPUT);
    for (int i = 0; i < 16 && digitalRead(I2C_SDA) == LOW; i++) {
      digitalWrite(I2C_SCL, LOW);  delayMicroseconds(10);
      digitalWrite(I2C_SCL, HIGH); delayMicroseconds(10);
    }
    // Phat xung STOP de cac chip I2C nha bus
    pinMode(I2C_SDA, OUTPUT);
    digitalWrite(I2C_SDA, LOW);  delayMicroseconds(10);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(10);
    digitalWrite(I2C_SDA, HIGH); delayMicroseconds(10);
  }
  pinMode(I2C_SDA, INPUT);
  pinMode(I2C_SCL, INPUT);
  Serial.printf("[I2C] Trang thai SDA sau khoi phuc: %s\n",
                digitalRead(I2C_SDA) == HIGH ? "HIGH (OK)" : "VAN BI KEO THAP (loi phan cung!)");
}

void setup() {
  Serial.begin(115200);
  delay(500);

  ledInit();
  ledTestSequence();

  dustInit();
  readDust();
  Serial.println(dustOk ? "DUST OK" : "Loi: khong doc duoc cam bien bui (hoac Vo < 0.05V)");

  i2cBusRecover();
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  scanI2C();

  // OLED
  oledOk = i2cDeviceExists(OLED_ADDR);
  if (oledOk) {
    u8g2.setI2CAddress(OLED_ADDR << 1);
    u8g2.setBusClock(100000);   // giu I2C o 100kHz, tranh U8g2 tu day len 400kHz gay treo SDA
    u8g2.begin();
    u8g2.setContrast(200);
    // Kiem tra xem u8g2.begin() co lam ket SDA khong
    if (digitalRead(I2C_SDA) == LOW) {
      Serial.println("[OLED] LOI: u8g2.begin() lam keo thap SDA! Dang go ket cho cac cam bien khac...");
      oledOk = false;
      i2cBusRecover();
      Wire.begin(I2C_SDA, I2C_SCL);
      Wire.setClock(100000);
      Wire.setTimeOut(20);
    }
  } else {
    Serial.println("Loi: khong tim thay OLED");
  }

  // SHT3x
  shtOk = sht.begin(SHT_ADDR);
  Serial.println(shtOk ? "SHT3x OK" : "Loi: khong tim thay SHT3x");

  // SCD40
  scd4x.begin(Wire, 0x62);
  scd4x.wakeUp();
  scd4x.stopPeriodicMeasurement();
  delay(500);
  scd4x.reinit();
  delay(30);
  scdOk = (scd4x.startPeriodicMeasurement() == 0);
  Serial.println(scdOk ? "SCD40 OK" : "Loi: khong khoi dong duoc SCD40");

  // GY-302 (BH1750)
  if (i2cDeviceExists(BH1750_ADDR)) {
    bhOk = lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, BH1750_ADDR, &Wire);
  }
  Serial.println(bhOk ? "BH1750 OK" : "Loi: khong tim thay BH1750");

  // I2S: mic + amply
  micOk = micInit();
  Serial.println(micOk ? "MIC OK" : "Loi: khong khoi dong duoc MIC");
  spkOk = spkInit();
  Serial.println(spkOk ? "AMP OK" : "Loi: khong khoi dong duoc AMP");

  drawStartup();
  delay(2000);

  // WiFi + MQTT (ket noi o nen, khong chan chuong trinh)
  mqttSetup();

  // Chay doc mic + canh bao tren core 0, loop() (core 1) lo cam bien + man hinh
  if (micOk) {
    xTaskCreatePinnedToCore(audioTask, "audioTask", 6144, NULL, 2, NULL, 0);
  }
}

void loop() {
  unsigned long now = millis();

  if (now - lastShtRead >= 2000)  { lastShtRead = now;  readSHT(); }
  if (now - lastScdRead >= 5000)  { lastScdRead = now;  readSCD(); }
  if (now - lastBhRead >= 1000)   { lastBhRead = now;   readBH(); }
  if (now - lastDustRead >= 2000) { lastDustRead = now; readDust(); }

  mqttLoop();   // giu ket noi MQTT, gui du lieu dinh ky, nhan lenh

  if (now - lastLedUpdate >= 50) {
    lastLedUpdate = now;
    updateLeds();
  }

  if (now - lastDraw >= 500) {
    lastDraw = now;
    draw();
    Serial.printf("SHT3x: %.1f C, %.1f %% | CO2: %u ppm | Lux: %.1f | Bui: %.0f ug/m3 (Vo=%.2fV) | On: %.0f dB | MQTT: %d\n",
                  shtTemp, shtHum, co2, lux, dustUgm3, dustVo, (float)noiseDb, mqttState());
  }
}
