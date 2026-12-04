#ifdef BOARD_AMOLED18
#include "sound.h"
#include <Preferences.h>
#include <driver/i2s.h>
#include <math.h>
extern "C" {
#include "es8311/es8311.h"
}

static const int PIN_MCLK = 16, PIN_BCLK = 9, PIN_WS = 45, PIN_DOUT = 8, PIN_DIN = 10;
static const int PIN_AMP = 46;  // speaker amplifier enable
static const int RATE = 16000;
static const int VOLUME = 70;   // 0-100

// A pentatonic scale, so pings sound pleasant together
static const float NOTES[8] = {784, 880, 988, 1175, 1319, 1568, 1760, 1976};

static QueueHandle_t pings;
static bool enabled = false, ready = false;

static void audioTask(void*) {
  const int N = RATE * 180 / 1000;  // 180 ms ping
  static int16_t buf[256 * 2];      // stereo
  for (;;) {
    int note;
    if (xQueueReceive(pings, &note, portMAX_DELAY) != pdTRUE) continue;
    float f = NOTES[note & 7], ph = 0, step = 2 * (float)M_PI * f / RATE;
    for (int i = 0; i < N;) {
      int n = 0;
      for (; n < 256 && i < N; n++, i++) {
        float t = (float)i / RATE;
        float env = expf(-t * 22) * (i < 40 ? i / 40.0f : 1);  // quick attack, ring out
        float s = sinf(ph) + 0.3f * sinf(2 * ph);              // a little overtone
        ph += step;
        int16_t v = (int16_t)(s * env * 9000);
        buf[2 * n] = buf[2 * n + 1] = v;
      }
      size_t wrote;
      i2s_write(I2S_NUM_0, buf, n * 4, &wrote, portMAX_DELAY);
    }
  }
}

void soundBegin() {
  Preferences p;
  p.begin("keychain", true);
  enabled = p.getBool("sound", false);
  p.end();

  pinMode(PIN_AMP, OUTPUT);
  digitalWrite(PIN_AMP, LOW);

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = 256;
  cfg.tx_desc_auto_clear = true;  // silence between pings
  cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) != ESP_OK) {
    Serial.println("[sound] I2S failed");
    return;
  }
  i2s_pin_config_t pins = {};
  pins.mck_io_num = PIN_MCLK;
  pins.bck_io_num = PIN_BCLK;
  pins.ws_io_num = PIN_WS;
  pins.data_out_num = PIN_DOUT;
  pins.data_in_num = PIN_DIN;
  i2s_set_pin(I2S_NUM_0, &pins);

  es8311_handle_t codec = es8311_create(0, ES8311_ADDRRES_0);
  es8311_clock_config_t clk = {};
  clk.mclk_from_mclk_pin = true;
  clk.mclk_frequency = RATE * 256;
  clk.sample_frequency = RATE;
  if (!codec || es8311_init(codec, &clk, ES8311_RESOLUTION_16, ES8311_RESOLUTION_16) != ESP_OK) {
    Serial.println("[sound] ES8311 codec not found");
    return;
  }
  es8311_sample_frequency_config(codec, clk.mclk_frequency, clk.sample_frequency);
  es8311_voice_volume_set(codec, VOLUME, nullptr);

  pings = xQueueCreate(8, sizeof(int));
  xTaskCreatePinnedToCore(audioTask, "audio", 3072, nullptr, 2, nullptr, 0);
  ready = true;
  digitalWrite(PIN_AMP, enabled ? HIGH : LOW);
  Serial.printf("[sound] ready, %s\n", enabled ? "on" : "off");
}

void soundSetEnabled(bool on) {
  enabled = on;
  digitalWrite(PIN_AMP, on && ready ? HIGH : LOW);  // amplifier off saves battery
  Preferences p;
  p.begin("keychain", false);
  p.putBool("sound", on);
  p.end();
}

bool soundEnabled() { return enabled; }

void soundPing(int note) {
  if (!enabled || !ready) return;
  xQueueSend(pings, &note, 0);  // drop it if a few are already waiting
}
#endif
