// Экран OLED 0,96" SSD1306 (I2C): подсказка, уровень и кривая сердца.
// Нужна библиотека U8g2 (olikraus) из Library Manager.
// Рисует отдельная задача на ядре 0, чтобы не тормозить чтение микрофонов.
#pragma once

#include <math.h>
#include <U8g2lib.h>

#define PIN_SDA 8
#define PIN_SCL 9
#define PIN_BAT 1   // делитель 100 кОм + 100 кОм от VIN+ преобразователя

// Пороги в единицах int16. Это отправные значения: подберите их по числам
// внизу экрана (С - сердце, Ш - внешний шум).
const float WEAK_LIMIT  = 40;    // тише - "слабый сигнал"
const float NOISE_LIMIT = 300;   // громче на внешнем микрофоне - "шумно"

const int SCREEN_RATE  = 4000;               // Гц, как выход прореживания
const int PER_COLUMN   = SCREEN_RATE * 3 / 128;  // на экране около 3 секунд
const int LEVEL_PERIOD = SCREEN_RATE / 5;    // уровень считается за 0,2 с

// Если картинка вверх ногами, замените U8G2_R0 на U8G2_R2
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE,
                                                PIN_SCL, PIN_SDA);

struct Biquad {
  float b0, b1, b2, a1, a2, z1 = 0, z2 = 0;

  void set(float f, bool highpass) {
    float w = 2 * PI * f / SCREEN_RATE;
    float c = cosf(w), alpha = sinf(w) / (2 * 0.7071f), a0 = 1 + alpha;
    b0 = (highpass ? (1 + c) : (1 - c)) / 2 / a0;
    b1 = (highpass ? -(1 + c) : (1 - c)) / a0;
    b2 = b0;
    a1 = -2 * c / a0;
    a2 = (1 - alpha) / a0;
  }

  float step(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

struct ScreenData {
  int16_t lo[128], hi[128];   // кольцо столбиков кривой
  int head;                   // самый старый столбик
  float heart, room;          // СКЗ за последние 0,2 с
  bool clipped;
};

static ScreenData shared = {};
static portMUX_TYPE screenLock = portMUX_INITIALIZER_UNLOCKED;
static Biquad heartHp, heartLp, roomHp, roomLp;

// Вызывается на каждый выходной отсчёт (4 кГц) из loop()
static void screenFeed(int16_t heart, int16_t room) {
  static float lo = 0, hi = 0, sumH = 0, sumR = 0;
  static int nCol = 0, nLevel = 0;
  static bool clip = false;

  float h = heartLp.step(heartHp.step(heart));   // полоса 20-200 Гц
  float r = roomLp.step(roomHp.step(room));
  if (abs((int)heart) >= 32700) clip = true;

  if (h < lo) lo = h;
  if (h > hi) hi = h;
  sumH += h * h;
  sumR += r * r;

  if (++nCol >= PER_COLUMN) {
    portENTER_CRITICAL(&screenLock);
    shared.lo[shared.head] = (int16_t)constrain(lo, -32768.0f, 32767.0f);
    shared.hi[shared.head] = (int16_t)constrain(hi, -32768.0f, 32767.0f);
    shared.head = (shared.head + 1) % 128;
    portEXIT_CRITICAL(&screenLock);
    nCol = 0;
    lo = hi = 0;
  }

  if (++nLevel >= LEVEL_PERIOD) {
    portENTER_CRITICAL(&screenLock);
    shared.heart = sqrtf(sumH / nLevel);
    shared.room = sqrtf(sumR / nLevel);
    shared.clipped = clip;
    portEXIT_CRITICAL(&screenLock);
    nLevel = 0;
    sumH = sumR = 0;
    clip = false;
  }
}

// Примерный заряд LiPo по напряжению. Возвращает -1, если напряжение не похоже
// на аккумулятор (нет делителя, выключатель OFF, питание только от USB).
static int batteryPercent() {
  static float volts = 0;
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BAT);
  float v = mv / 16 * 2 / 1000.0f;           // делитель пополам
  if (v < 2.8f || v > 4.4f) { volts = 0; return -1; }
  volts = volts == 0 ? v : volts * 0.9f + v * 0.1f;   // сглаживание

  const float u[] = {3.30f, 3.60f, 3.70f, 3.80f, 3.90f, 4.00f, 4.15f};
  const int   p[] = {0,     10,    25,    50,    65,    80,    100};
  if (volts <= u[0]) return 0;
  for (int i = 1; i < 7; i++) {
    if (volts <= u[i])
      return p[i - 1] + (p[i] - p[i - 1]) * (volts - u[i - 1]) / (u[i] - u[i - 1]);
  }
  return 100;
}

static void drawScreen(const ScreenData &d) {
  const char *status = "СЛУШАЮ";
  if (d.heart < 1 && d.room < 1) status = "НЕТ МИКРОФОНОВ";
  else if (d.clipped)            status = "ПЕРЕГРУЗКА";
  else if (d.room > NOISE_LIMIT) status = "ШУМНО, ТИШЕ";
  else if (d.heart < WEAK_LIMIT) status = "СЛАБЫЙ СИГНАЛ";

  oled.clearBuffer();
  oled.setFont(u8g2_font_6x12_t_cyrillic);
  oled.drawUTF8(0, 10, status);

  int battery = batteryPercent();
  if (battery >= 0) {
    char pct[8];
    snprintf(pct, sizeof(pct), "%d%%", battery);
    oled.drawUTF8(128 - oled.getUTF8Width(pct), 10, pct);
  }

  // уровень сердца, логарифмическая шкала 10..10000
  int bar = constrain((int)((log10f(d.heart + 1) - 1) / 3 * 128), 0, 128);
  oled.drawFrame(0, 13, 128, 5);
  oled.drawBox(0, 13, bar, 5);

  // кривая: масштаб по самому большому столбику, но не меньше 100
  int peak = 100;
  for (int i = 0; i < 128; i++) {
    peak = max(peak, max(-(int)d.lo[i], (int)d.hi[i]));
  }
  const int mid = 36, half = 16;
  for (int x = 0; x < 128; x++) {
    int i = (d.head + x) % 128;
    int top = mid - d.hi[i] * half / peak;
    int bottom = mid - d.lo[i] * half / peak;
    oled.drawVLine(x, top, bottom - top + 1);
  }

  char line[32];
  snprintf(line, sizeof(line), "С:%d  Ш:%d", (int)d.heart, (int)d.room);
  oled.drawUTF8(0, 63, line);
  oled.drawUTF8(128 - oled.getUTF8Width("TYNDA"), 63, "TYNDA");
  oled.sendBuffer();
}

static void screenTask(void *) {
  static ScreenData copy;

  oled.clearBuffer();                        // заставка при включении
  oled.setFont(u8g2_font_logisoso24_tr);
  oled.drawStr((128 - oled.getStrWidth("TYNDA")) / 2, 44, "TYNDA");
  oled.sendBuffer();
  vTaskDelay(pdMS_TO_TICKS(1500));

  for (;;) {
    portENTER_CRITICAL(&screenLock);
    copy = shared;
    portEXIT_CRITICAL(&screenLock);
    drawScreen(copy);
    vTaskDelay(pdMS_TO_TICKS(200));   // 5 кадров в секунду: меньше помех
  }
}

static void screenBegin() {
  heartHp.set(20, true);
  heartLp.set(200, false);
  roomHp.set(20, true);
  roomLp.set(200, false);
  oled.setBusClock(400000);
  oled.begin();
  xTaskCreatePinnedToCore(screenTask, "screen", 4096, NULL, 1, NULL, 0);
}
