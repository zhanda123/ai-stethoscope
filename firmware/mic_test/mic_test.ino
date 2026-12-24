// Тест двух INMP441 на ESP32-S3: читает стерео по I2S, понижает до 4 кГц
// и шлёт пакеты в компьютер через UART-порт платы. Приём: tools/record.py
//
// Arduino IDE: плата "ESP32S3 Dev Module", пакет esp32 от Espressif 3.x,
// "USB CDC On Boot: Disabled", кабель в разъём с надписью UART/COM.
//
// SCK -> GPIO4, WS -> GPIO5, SD -> GPIO6 (общие для обоих микрофонов)
// L/R: микрофон сердца -> GND (левый), внешний -> 3V3 (правый)

#include <math.h>
#include "driver/i2s_std.h"
#include "screen.h"   // OLED: SDA -> GPIO8, SCL -> GPIO9

#define PIN_SCK GPIO_NUM_4
#define PIN_WS  GPIO_NUM_5
#define PIN_SD  GPIO_NUM_6

const uint32_t BAUD     = 921600;
const uint32_t IN_RATE  = 16000;   // частота I2S
const int      DECIM    = 4;       // 16000 / 4 = 4000 Гц на выходе
const int      TAPS     = 63;
const int      BLOCK    = 256;     // входных стереоотсчётов за одно чтение
const int      OUT      = BLOCK / DECIM;
// INMP441 даёт 24 бита в старших битах 32-битного слова. Сдвиг 16 был бы
// "без усиления"; 14 даёт усиление x4. Если record.py пишет про перегрузку,
// поставьте 15 или 16.
const int      SHIFT    = 14;

static i2s_chan_handle_t rx;
static int32_t raw[BLOCK * 2];
static float fir[TAPS];
static float hist[2][TAPS];
static int histPos = 0;

// Пакет: A5 5A, номер, число отсчётов, данные int16 L,R, контрольная сумма
static uint8_t packet[4 + OUT * 4 + 1];

// ФНЧ 1500 Гц (sinc с окном Хэмминга), чтобы при прореживании не было наложения
static void makeFilter() {
  const float fc = 1500.0f / IN_RATE;
  float sum = 0;
  for (int i = 0; i < TAPS; i++) {
    int n = i - TAPS / 2;
    float s = (n == 0) ? 2 * fc : sinf(2 * PI * fc * n) / (PI * n);
    fir[i] = s * (0.54f - 0.46f * cosf(2 * PI * i / (TAPS - 1)));
    sum += fir[i];
  }
  for (int i = 0; i < TAPS; i++) fir[i] /= sum;
}

static void startI2S() {
  i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan.dma_desc_num = 8;
  chan.dma_frame_num = BLOCK;
  ESP_ERROR_CHECK(i2s_new_channel(&chan, NULL, &rx));

  i2s_std_config_t cfg = {
    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(IN_RATE),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                    I2S_SLOT_MODE_STEREO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = PIN_SCK,
      .ws = PIN_WS,
      .dout = I2S_GPIO_UNUSED,
      .din = PIN_SD,
      .invert_flags = { false, false, false },
    },
  };
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx, &cfg));
  ESP_ERROR_CHECK(i2s_channel_enable(rx));
}

static int16_t clip16(float v) {
  if (v > 32767) return 32767;
  if (v < -32768) return -32768;
  return (int16_t)v;
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(BAUD);
  makeFilter();
  screenBegin();
  startI2S();
}

void loop() {
  static uint8_t seq = 0;
  size_t got = 0;
  if (i2s_channel_read(rx, raw, sizeof(raw), &got, portMAX_DELAY) != ESP_OK) return;

  int frames = got / (2 * sizeof(int32_t));
  int count = 0;
  uint8_t *p = packet + 4;

  for (int i = 0; i < frames; i++) {
    hist[0][histPos] = (float)(raw[2 * i] >> SHIFT);
    hist[1][histPos] = (float)(raw[2 * i + 1] >> SHIFT);
    histPos = (histPos + 1) % TAPS;

    if (i % DECIM != DECIM - 1) continue;

    int16_t out[2];
    for (int ch = 0; ch < 2; ch++) {
      float acc = 0;
      int k = histPos;               // самый старый отсчёт
      for (int t = 0; t < TAPS; t++) {
        acc += fir[t] * hist[ch][k];
        if (++k == TAPS) k = 0;
      }
      int16_t s = clip16(acc);
      *p++ = s & 0xFF;
      *p++ = (s >> 8) & 0xFF;
      out[ch] = s;
    }
    screenFeed(out[0], out[1]);
    count++;
  }

  packet[0] = 0xA5;
  packet[1] = 0x5A;
  packet[2] = seq++;
  packet[3] = count;
  uint8_t sum = 0;
  for (uint8_t *q = packet + 2; q < p; q++) sum += *q;
  *p++ = sum;
  Serial.write(packet, p - packet);
}
