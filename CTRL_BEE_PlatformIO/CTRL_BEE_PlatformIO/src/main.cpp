// ==================== CTRL-BEE — FINAL_I2C_OK_MMA_INTERIOR ====================
// PART 1/4 — CORE + ARQUITECTURA + UTILIDADES
// -----------------------------------------------------------------------------
// I2C1 (INTERIOR)  -> Wire  (SDA=GPIO8,  SCL=GPIO9)
//   - MMA845x 0x1C  (VIBRACIÓN / INCLINACIÓN / GOLPE)  [DENTRO COLMENA]
//   - SHT30   0x44
//   - SCD41   0x62
// I2C2 (EXTERIOR)  -> Wire1 (SDA=GPIO10, SCL=GPIO11)
//   - OLED    0x3C
//   - AHT20   0x38
//   - BMP280  0x77
// ADC:
//   - BATERÍA GPIO5
//   - LUZ     GPIO6
// I2S MIC:
//   - BCLK=15, WS=17, SD=16
// REGLA DE ORO: El MMA SIEMPRE va en Wire (I2C1). No moverlo a Wire1.
// -----------------------------------------------------------------------------

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <driver/i2s.h>

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_SHT31.h>
#include <Adafruit_AHTX0.h>
#include <NimBLEDevice.h>
#include <SensirionI2cScd4x.h>

// ================= I2C / GPIO =================
#define SDA_I2C_INTERIOR 8
#define SCL_I2C_INTERIOR 9
#define SDA_I2C_EXTERIOR 10
#define SCL_I2C_EXTERIOR 11

#define PIN_LUZ     6
#define PIN_BATERIA 5

// ================= Direcciones I2C =================
#define OLED_ADDR   0x3C
#define SHT30_ADDR  0x44
#define SCD41_ADDR  0x62
#define BMP280_ADDR 0x77
#define MMA_ADDR    0x1C

// ================= OLED (Wire1) =================
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, -1);

// ================= Sensores =================
Adafruit_SHT31  sht30;       // interior centro (Wire)
Adafruit_AHTX0  aht20_ext;   // exterior (Wire1)
SensirionI2cScd4x scd41;     // interior arriba (Wire)

static uint16_t scd_co2 = 0;
static float    scd_t   = NAN;
static float    scd_h   = NAN;
static bool     scd_ok  = false;

// ================= BLE =================
static NimBLECharacteristic* bleChar = nullptr;
static void bleSendOne(const char* msg) {
  if (!bleChar) return;
  bleChar->setValue((uint8_t*)msg, strlen(msg));
  bleChar->notify();
}

// ================= BATERÍA =================
#define BAT_SAMPLES 7
#define ADC_REF_VOLT   3.3f
#define ADC_MAX        4095.0f
#define R_TOP          3197.0f   // 4k7 || 10k
#define R_BOTTOM       10000.0f
#define BAT_DIV_FACTOR ((R_TOP + R_BOTTOM) / R_BOTTOM)
#define BAT_ALPHA 0.08f

static float batBuf[BAT_SAMPLES];
static uint8_t batIdx = 0;
static bool batFilled = false;
static float batEMA = 0.0f;

static float leerBateriaVoltiosRaw() {
  uint16_t raw = analogRead(PIN_BATERIA);
  float vadc = (raw / ADC_MAX) * ADC_REF_VOLT;
  return vadc * BAT_DIV_FACTOR;
}

static float median7(float *v) {
  float a[BAT_SAMPLES];
  memcpy(a, v, sizeof(a));
  for (int i = 0; i < BAT_SAMPLES - 1; i++) {
    for (int j = i + 1; j < BAT_SAMPLES; j++) {
      if (a[j] < a[i]) { float t = a[i]; a[i] = a[j]; a[j] = t; }
    }
  }
  return a[BAT_SAMPLES / 2];
}

static float leerBateriaVoltiosFiltrado() {
  float v = leerBateriaVoltiosRaw();
  batBuf[batIdx++] = v;
  if (batIdx >= BAT_SAMPLES) { batIdx = 0; batFilled = true; }
  float med = batFilled ? median7(batBuf) : v;
  if (batEMA <= 0.001f) batEMA = med;
  batEMA = (1.0f - BAT_ALPHA) * batEMA + BAT_ALPHA * med;
  return batEMA;
}

static int bateriaPorcentaje(float vbat) {
  float p = (vbat - 3.30f) / (4.20f - 3.30f);
  if (p < 0) p = 0;
  if (p > 1) p = 1;
  return (int)roundf(p * 100.0f);
}

// ================= LUZ =================
#define LUZ_ALPHA 0.20f
static float luzEMA = 0.0f;

static uint16_t leerLuzRaw() { return (uint16_t)analogRead(PIN_LUZ); }

static float leerLuzFiltrada() {
  float x = (float)leerLuzRaw();
  if (luzEMA <= 0.001f) luzEMA = x;
  luzEMA = (1.0f - LUZ_ALPHA) * luzEMA + LUZ_ALPHA * x;
  return luzEMA;
}

// ================= FIN PART 1 =================
// ==================== CTRL-BEE — FINAL_I2C_OK_MMA_INTERIOR ====================
// PART 2/4 — MMA845x (INTERIOR — Wire) + auto-reintento
// -----------------------------------------------------------------------------
// NOTA CLAVE: El MMA está en I2C1 (Wire SDA=8 SCL=9). NO usar Wire1.
// -----------------------------------------------------------------------------

// ================= MMA845x (INTERIOR — Wire) =================
#define MMA_INT1_PIN  12

#define ANGLE_DEG     15.0f
#define TILT_TIME_MS  2000UL

#define REG_WHOAMI        0x0D
#define REG_CTRL1         0x2A
#define REG_TRANS_CFG     0x1D
#define REG_TRANS_SRC     0x1E
#define REG_TRANS_THS     0x1F
#define REG_TRANS_CNT     0x20
#define REG_OUT_X_MSB     0x01

static bool mma_ok = false;
static uint32_t mma_last_try_ms = 0;

static float vib_rms = 0.0f;
static float vib_offset = 0.0f;
static const float alpha_rms = 0.10f;
static const float alpha_g   = 0.02f;

static const float COS_LIMIT = cosf(ANGLE_DEG * DEG_TO_RAD);
static uint32_t tilt_start = 0;
static bool tilt_alarm = false;

static bool shock_latched = false;
static uint32_t shock_latch_ms = 0;

static float tilt_deg = 0.0f;

static void mmaWrite(TwoWire& w, uint8_t reg, uint8_t val) {
  w.beginTransmission(MMA_ADDR);
  w.write(reg);
  w.write(val);
  w.endTransmission(true);
}

static bool mmaReadBytes(TwoWire& w, uint8_t reg, uint8_t* buf, uint8_t n) {
  w.beginTransmission(MMA_ADDR);
  w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  uint8_t r = w.requestFrom((uint8_t)MMA_ADDR, n);
  if (r != n) return false;
  for (uint8_t i=0;i<n;i++) buf[i] = w.read();
  return true;
}

static uint8_t mmaRead(TwoWire& w, uint8_t reg) {
  uint8_t v = 0xFF;
  (void)mmaReadBytes(w, reg, &v, 1);
  return v;
}

static bool mmaReadXYZ(TwoWire& w, int16_t &x, int16_t &y, int16_t &z) {
  uint8_t d[6];
  if (!mmaReadBytes(w, REG_OUT_X_MSB, d, 6)) return false;

  x = (int16_t)((d[0] << 8) | d[1]);
  y = (int16_t)((d[2] << 8) | d[3]);
  z = (int16_t)((d[4] << 8) | d[5]);

  x >>= 2; y >>= 2; z >>= 2;
  return true;
}

static bool mmaInitOneShot() {
  pinMode(MMA_INT1_PIN, INPUT_PULLUP);

  uint8_t who = mmaRead(Wire, REG_WHOAMI);
  Serial.print("MMA WHO_AM_I = 0x");
  Serial.println(who, HEX);

  // Valores inválidos típicos si no hay dispositivo / bus mal
  if (who == 0xFF || who == 0x00) return false;

  // Standby
  mmaWrite(Wire, REG_CTRL1, 0x00);
  delay(10);

  // Transient (golpe)
  mmaWrite(Wire, REG_TRANS_CFG, 0b00011110); // X/Y/Z + latch
  mmaWrite(Wire, REG_TRANS_THS, 0x08);       // sensibilidad
  mmaWrite(Wire, REG_TRANS_CNT, 0x01);       // debounce corto

  // Active @100Hz
  mmaWrite(Wire, REG_CTRL1, 0x19);
  delay(10);

  // Calibración gravedad (1.5s)
  float sum = 0.0f;
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    int16_t x, y, z;
    if (mmaReadXYZ(Wire, x, y, z)) {
      float mag = sqrtf((float)x*x + (float)y*y + (float)z*z);
      sum += mag;
      n++;
    }
    delay(10);
  }

  vib_offset = (n > 0) ? (sum / n) : 0.0f;
  vib_rms = 0.0f;
  tilt_start = 0;
  tilt_alarm = false;
  shock_latched = false;

  Serial.print("MMA offset gravedad = ");
  Serial.println(vib_offset);

  return true;
}

// Llamar desde setup() tras Wire.begin()
static void mmaInitOrMarkFail() {
  Serial.println("Init MMA...");
  mma_ok = mmaInitOneShot();
  if (!mma_ok) {
    Serial.println("MMA init inicial FALLÓ (se reintentará)");
    mma_last_try_ms = millis();
  } else {
    Serial.println("MMA OK");
  }
}

// Llamar en loop(): reintenta cada 3s si no está OK
static void mmaRetryTask() {
  if (mma_ok) return;
  uint32_t now = millis();
  if (now - mma_last_try_ms < 3000) return;
  mma_last_try_ms = now;

  Serial.println("MMA: reintento init...");
  mma_ok = mmaInitOneShot();
  Serial.println(mma_ok ? "MMA: OK" : "MMA: FAIL");
}

// Llamar en loop(): actualiza medidas si mma_ok
static void mmaUpdate() {
  if (!mma_ok) return;

  // Golpe por INT1 (latch 1s)
  if (digitalRead(MMA_INT1_PIN) == LOW) {
    uint8_t src = mmaRead(Wire, REG_TRANS_SRC);
    if (src & 0x40) {
      shock_latched = true;
      shock_latch_ms = millis();
    }
    delay(10);
  }

  if (shock_latched && (millis() - shock_latch_ms > 1000)) {
    shock_latched = false;
  }

  int16_t x, y, z;
  if (!mmaReadXYZ(Wire, x, y, z)) return;

  float mag = sqrtf((float)x*x + (float)y*y + (float)z*z);
  if (mag < 1.0f) return;

  // Vibración RMS
  vib_offset = (1.0f - alpha_g) * vib_offset + alpha_g * mag;
  float vib = fabsf(mag - vib_offset);
  vib_rms = alpha_rms * (vib * vib) + (1.0f - alpha_rms) * vib_rms;

  // Inclinación
  float cos_theta = fabsf((float)z) / mag;
  cos_theta = fminf(1.0f, fmaxf(0.0f, cos_theta));
  tilt_deg = acosf(cos_theta) * (180.0f / PI);

  if (cos_theta < COS_LIMIT) {
    if (tilt_start == 0) tilt_start = millis();
    if (millis() - tilt_start > TILT_TIME_MS) tilt_alarm = true;
  } else {
    tilt_start = 0;
    tilt_alarm = false;
  }
}

// Helpers para JSON (usar en PART 4)
static float mmaVibrationRms() { return sqrtf(vib_rms); }
static float mmaTiltDeg()      { return tilt_deg; }
static bool  mmaTiltAlarm()    { return tilt_alarm; }
static bool  mmaShock()        { return shock_latched; }

// ================= FIN PART 2 =================
// ==================== CTRL-BEE — FINAL_I2C_OK_MMA_INTERIOR ====================
// PART 3/4 — MIC I2S (Goertzel) + SCD41 (Wire) + BMP280 mínimo (Wire1) + AHT20 (Wire1)
// -----------------------------------------------------------------------------
// Este bloque NO define pines base ni includes: vienen en PART 1.
// -----------------------------------------------------------------------------

// ================= MIC I2S + GOERTZEL =================
#define I2S_PORT I2S_NUM_0
#define PIN_I2S_BCLK  15
#define PIN_I2S_WS    17
#define PIN_I2S_SD    16

#define MIC_SAMPLE_RATE 16000
#define MIC_N_SAMPLES   256

#define MIC_NUM_BANDS 4
static const float mic_freqs[MIC_NUM_BANDS] = {150.0f, 300.0f, 600.0f, 1200.0f};

#define MIC_UPDATE_EVERY_MS 500
#define MIC_EMA_ALPHA 0.05f

static int16_t mic_samples_i16[MIC_N_SAMPLES];
static float mic_rms_ema = 0.0f;
static float mic_band_ema[MIC_NUM_BANDS] = {0, 0, 0, 0};

// Salidas para JSON
static float e150 = 0.0f, e300 = 0.0f, e600 = 0.0f, e1200 = 0.0f;
static float bee_index = 0.0f;
static float noise_index = 0.0f;

static inline float micEma(float prev, float x, float a) {
  return (1.0f - a) * prev + a * x;
}

static float micComputeRMS(const int16_t* x, int N) {
  double sum = 0.0;
  for (int i = 0; i < N; i++) sum += (double)x[i] * (double)x[i];
  return (float)sqrt(sum / (double)N);
}

static float micGoertzelRaw(const int16_t* x, int N, float freq, float fs) {
  float w = 2.0f * (float)M_PI * freq / fs;
  float cosw = cosf(w);
  float coeff = 2.0f * cosw;

  float q0 = 0.0f, q1 = 0.0f, q2 = 0.0f;
  for (int i = 0; i < N; i++) {
    q0 = coeff * q1 - q2 + (float)x[i];
    q2 = q1;
    q1 = q0;
  }
  float power = q1*q1 + q2*q2 - coeff*q1*q2;
  if (power < 0.0f) power = 0.0f;
  return power;
}

static void micI2SInit() {
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = MIC_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 4,
    .dma_buf_len = MIC_N_SAMPLES,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pins = {
    .bck_io_num = PIN_I2S_BCLK,
    .ws_io_num  = PIN_I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num  = PIN_I2S_SD
  };

  i2s_driver_install(I2S_PORT, &cfg, 0, NULL);
  i2s_set_pin(I2S_PORT, &pins);
  i2s_zero_dma_buffer(I2S_PORT);

  Serial.println("MIC I2S OK");
}

static uint32_t mic_last_ms = 0;

static void micUpdate() {
  uint32_t now = millis();
  if (now - mic_last_ms < MIC_UPDATE_EVERY_MS) return;
  mic_last_ms = now;

  size_t bytesRead = 0;
  esp_err_t r = i2s_read(I2S_PORT, mic_samples_i16, sizeof(mic_samples_i16), &bytesRead, pdMS_TO_TICKS(20));
  if (r != ESP_OK) return;

  int n = (int)(bytesRead / sizeof(int16_t));
  if (n <= 0) return;

  float rms = micComputeRMS(mic_samples_i16, n);
  mic_rms_ema = micEma(mic_rms_ema, rms, MIC_EMA_ALPHA);

  float band_raw[MIC_NUM_BANDS];
  for (int i = 0; i < MIC_NUM_BANDS; i++) {
    band_raw[i] = micGoertzelRaw(mic_samples_i16, n, mic_freqs[i], MIC_SAMPLE_RATE);
    mic_band_ema[i] = micEma(mic_band_ema[i], band_raw[i], MIC_EMA_ALPHA);
  }

  const float norm = (float)(MIC_N_SAMPLES * MIC_N_SAMPLES);
  e150  = mic_band_ema[0] / norm;
  e300  = mic_band_ema[1] / norm;
  e600  = mic_band_ema[2] / norm;
  e1200 = mic_band_ema[3] / norm;

  bee_index   = e150 + e300;
  noise_index = e600 + e1200;
}

// ================= SCD41 (Wire) =================
static bool scd_started = false;
static uint32_t scd_last_ok_ms = 0;
static uint32_t scd_last_try_ms = 0;

static bool scd41InitOneShot() {
  scd41.begin(Wire, SCD41_ADDR);

  scd41.stopPeriodicMeasurement();
  delay(200);

  int16_t err = scd41.startPeriodicMeasurement();
  if (err) {
    Serial.print("SCD41 startPeriodicMeasurement error: ");
    Serial.println(err);
    return false;
  }

  Serial.println("SCD41 iniciado (periodic)");
  return true;
}

static void scd41InitOrRetryTask() {
  // Si no está iniciado, intentamos cada 3s
  uint32_t now = millis();
  if (scd_started) return;
  if (now - scd_last_try_ms < 3000) return;
  scd_last_try_ms = now;

  scd_started = scd41InitOneShot();
  if (scd_started) {
    scd_last_ok_ms = now;
  }
}

static void scd41Update() {
  uint32_t now = millis();

  if (!scd_started) {
    scd_ok = false;
    return;
  }

  if (now - scd_last_ok_ms > 60000) {
    Serial.println("SCD41: 60s sin dato -> reinicio suave");
    scd_started = false;
    scd_ok = false;
    return;
  }

  bool ready = false;
  int16_t err = scd41.getDataReadyStatus(ready);
  if (err) { scd_ok = false; return; }
  if (!ready) return;

  uint16_t co2 = 0;
  float t = NAN, h = NAN;
  err = scd41.readMeasurement(co2, t, h);
  if (err) { scd_ok = false; return; }

  scd_co2 = co2;
  scd_t   = t;
  scd_h   = h;
  scd_ok  = true;
  scd_last_ok_ms = now;
}

// ================= AHT20 (Wire1) =================
static bool aht_ok = false;

static void aht20Init() {
  aht_ok = aht20_ext.begin(&Wire1);
  Serial.print("AHT20 exterior: ");
  Serial.println(aht_ok ? "OK" : "NO");
}

// ================= BMP280 mínimo (Wire1) =================
struct BMP280Calib {
  uint16_t dig_T1;
  int16_t  dig_T2;
  int16_t  dig_T3;
  uint16_t dig_P1;
  int16_t  dig_P2;
  int16_t  dig_P3;
  int16_t  dig_P4;
  int16_t  dig_P5;
  int16_t  dig_P6;
  int16_t  dig_P7;
  int16_t  dig_P8;
  int16_t  dig_P9;
};

static BMP280Calib bmpCal;
static bool bmp_ok = false;
static int32_t bmp_t_fine = 0;

static bool i2cReadBytes(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  w.beginTransmission(addr);
  w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  uint8_t r = w.requestFrom((int)addr, (int)n);
  if (r != n) return false;
  for (uint8_t i=0;i<n;i++) buf[i]=w.read();
  return true;
}

static bool i2cWriteByte(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t val) {
  w.beginTransmission(addr);
  w.write(reg);
  w.write(val);
  return (w.endTransmission(true) == 0);
}

static uint16_t u16LE(const uint8_t* b) { return (uint16_t)b[0] | ((uint16_t)b[1] << 8); }
static int16_t  s16LE(const uint8_t* b) { return (int16_t)u16LE(b); }

static bool bmp280Init(TwoWire& w) {
  uint8_t id = 0;
  if (!i2cReadBytes(w, BMP280_ADDR, 0xD0, &id, 1)) return false;
  if (id != 0x58) return false;

  uint8_t c[24];
  if (!i2cReadBytes(w, BMP280_ADDR, 0x88, c, 24)) return false;

  bmpCal.dig_T1 = u16LE(&c[0]);
  bmpCal.dig_T2 = s16LE(&c[2]);
  bmpCal.dig_T3 = s16LE(&c[4]);

  bmpCal.dig_P1 = u16LE(&c[6]);
  bmpCal.dig_P2 = s16LE(&c[8]);
  bmpCal.dig_P3 = s16LE(&c[10]);
  bmpCal.dig_P4 = s16LE(&c[12]);
  bmpCal.dig_P5 = s16LE(&c[14]);
  bmpCal.dig_P6 = s16LE(&c[16]);
  bmpCal.dig_P7 = s16LE(&c[18]);
  bmpCal.dig_P8 = s16LE(&c[20]);
  bmpCal.dig_P9 = s16LE(&c[22]);

  if (!i2cWriteByte(w, BMP280_ADDR, 0xF5, 0x90)) return false; // 500ms, filter x16
  if (!i2cWriteByte(w, BMP280_ADDR, 0xF4, 0x57)) return false; // osrs_t x2, osrs_p x16, normal

  return true;
}

static bool bmp280ReadRaw(TwoWire& w, int32_t& adc_T, int32_t& adc_P) {
  uint8_t d[6];
  if (!i2cReadBytes(w, BMP280_ADDR, 0xF7, d, 6)) return false;
  adc_P = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | ((int32_t)d[2] >> 4);
  adc_T = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | ((int32_t)d[5] >> 4);
  return true;
}

static int32_t bmp280CompensateT(int32_t adc_T) {
  int32_t var1, var2;
  var1 = ((((adc_T >> 3) - ((int32_t)bmpCal.dig_T1 << 1))) * ((int32_t)bmpCal.dig_T2)) >> 11;
  var2 = (((((adc_T >> 4) - ((int32_t)bmpCal.dig_T1)) * ((adc_T >> 4) - ((int32_t)bmpCal.dig_T1))) >> 12) *
          ((int32_t)bmpCal.dig_T3)) >> 14;
  bmp_t_fine = var1 + var2;
  return (bmp_t_fine * 5 + 128) >> 8;
}

static uint32_t bmp280CompensateP(int32_t adc_P) {
  int64_t var1, var2, p;
  var1 = ((int64_t)bmp_t_fine) - 128000;
  var2 = var1 * var1 * (int64_t)bmpCal.dig_P6;
  var2 = var2 + ((var1 * (int64_t)bmpCal.dig_P5) << 17);
  var2 = var2 + (((int64_t)bmpCal.dig_P4) << 35);
  var1 = ((var1 * var1 * (int64_t)bmpCal.dig_P3) >> 8) + ((var1 * (int64_t)bmpCal.dig_P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1) * (int64_t)bmpCal.dig_P1) >> 33;
  if (var1 == 0) return 0;

  p = 1048576 - adc_P;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = (((int64_t)bmpCal.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  var2 = (((int64_t)bmpCal.dig_P8) * p) >> 19;
  p = ((p + var1 + var2) >> 8) + (((int64_t)bmpCal.dig_P7) << 4);
  return (uint32_t)p;
}

static float bmp280Read_hPa(TwoWire& w) {
  if (!bmp_ok) return NAN;
  int32_t adc_T=0, adc_P=0;
  if (!bmp280ReadRaw(w, adc_T, adc_P)) return NAN;
  bmp280CompensateT(adc_T);
  uint32_t p_q24_8 = bmp280CompensateP(adc_P);
  if (p_q24_8 == 0) return NAN;
  float pa = (float)p_q24_8 / 256.0f;
  return pa / 100.0f;
}

static void bmp280InitAndReport() {
  bmp_ok = bmp280Init(Wire1);
  Serial.print("BMP280 exterior: ");
  Serial.println(bmp_ok ? "OK" : "NO");
}

// ================= FIN PART 3 =================
// ==================== CTRL-BEE — FINAL_I2C_OK_MMA_INTERIOR ====================
// PART 4/4 — setup() + loop() + JSON + BLE + OLED
// -----------------------------------------------------------------------------
// Requiere PART 1, 2 y 3 pegadas ANTES de este bloque
// -----------------------------------------------------------------------------

// ================= JSON buffers =================
static char jsonOut[900];
static char jsonBle[300];
static uint32_t lastTick = 0;

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println("CTRL-BEE FINAL_I2C_OK_MMA_INTERIOR");

  pinMode(PIN_LUZ, INPUT);
  pinMode(PIN_BATERIA, INPUT);

  // -------- I2C --------
  Wire.begin(SDA_I2C_INTERIOR, SCL_I2C_INTERIOR);   // interior
  Wire1.begin(SDA_I2C_EXTERIOR, SCL_I2C_EXTERIOR);  // exterior

  // -------- OLED --------
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED init FAIL");
  }
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);

  // -------- Sensores --------
  sht30.begin(SHT30_ADDR);

  scd_started = false;        // forzar init controlado
  scd_last_try_ms = 0;

  aht20Init();
  bmp280InitAndReport();

  // -------- MMA + MIC --------
  // -------- MMA + MIC --------
  mmaInitOrMarkFail();   // init MMA en Wire (interior). Si falla, habilita reintento
  micI2SInit();


  // -------- BLE --------
  NimBLEDevice::init("CTRL-BEE");
  NimBLEServer* server = NimBLEDevice::createServer();
  NimBLEService* service = server->createService("12345678-1234-1234-1234-1234567890ab");

  bleChar = service->createCharacteristic(
    "abcd1234-5678-1234-5678-abcdefabcdef",
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
  );

  service->start();
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID("12345678-1234-1234-1234-1234567890ab");
  adv->setName("CTRL-BEE");
  adv->start();

  lastTick = millis();
  Serial.println("SETUP COMPLETO");
}

// ================= LOOP =================
void loop() {
  // ---- tareas rápidas ----
   // ---- tareas rápidas ----
  mmaRetryTask();   // reintenta init cada 3s si MMA no está OK
  mmaUpdate();
  micUpdate();

  scd41InitOrRetryTask();
  scd41Update();

  // ---- tick 1s ----
  uint32_t now = millis();
  if (now - lastTick < 1000) return;
  lastTick += 1000;

  // ---- Sensores ----
  float t_sht = sht30.readTemperature();

  float t_int = scd_t;
  float h_int = scd_h;
  uint16_t co2 = scd_co2;

  sensors_event_t he, te;
  aht20_ext.getEvent(&he, &te);

  float p_hpa = bmp280Read_hPa(Wire1);

  float vbat = leerBateriaVoltiosFiltrado();
  int batPct = bateriaPorcentaje(vbat);

  uint16_t luzRaw = leerLuzRaw();
  float luz = leerLuzFiltrada();

  float vib = sqrtf(vib_rms);

  // ---- JSON Serial ----
  snprintf(jsonOut, sizeof(jsonOut),
    "{"
      "\"ts\":%lu,"
      "\"sensors\":{"
        "\"t_sht30\":%.2f,"
        "\"t_int\":%.2f,\"h_int\":%.2f,"
        "\"co2_ppm\":%u,"
        "\"t_ext\":%.2f,\"h_ext\":%.2f,"
        "\"p_hpa\":%.2f,"
        "\"luz_raw\":%u,\"luz\":%.1f,"
        "\"vbat\":%.3f,\"bat\":%d"
      "},"
      "\"accel\":{"
        "\"vibration_rms\":%.2f,"
        "\"tilt_deg\":%.2f,"
        "\"tilt_alarm\":%s,"
        "\"shock\":%s"
      "},"
      "\"audio\":{"
        "\"bee_index\":%.3f,"
        "\"noise_index\":%.3f"
      "}"
    "}",
    (unsigned long)now,
    t_sht,
    t_int, h_int,
    (unsigned)co2,
    te.temperature, he.relative_humidity,
    p_hpa,
    (unsigned)luzRaw, luz,
    vbat, batPct,
    vib,
    tilt_deg,
    tilt_alarm ? "true" : "false",
    shock_latched ? "true" : "false",
    bee_index,
    noise_index
  );

  Serial.println(jsonOut);
  bleSendOne(jsonOut);

  // ---- OLED ----
  display.clearDisplay();

  display.setCursor(0, 0);
  display.print("T1 "); display.print(t_sht, 0);

  display.setCursor(64, 0);
  display.print("T2 ");
  if (isnan(t_int)) display.print("--"); else display.print(t_int, 0);

  display.setCursor(0, 32);
  display.print("T3 "); display.print(te.temperature, 0);

  display.setCursor(64, 32);
  display.print("B "); display.print(batPct); display.print("%");

  display.display();
}

// ================= FIN PART 4 =================
