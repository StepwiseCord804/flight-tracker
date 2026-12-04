#ifdef BOARD_AMOLED18
#include "amoled.h"
#include <Wire.h>
#include <driver/spi_master.h>
#include <esp_heap_caps.h>

// Pins (Waveshare pin_config.h, same on V1 and V2)
static const int PIN_SDIO0 = 4, PIN_SDIO1 = 5, PIN_SDIO2 = 6, PIN_SDIO3 = 7;
static const int PIN_SCLK = 11, PIN_CS = 12;
static const int PIN_SDA = 15, PIN_SCL = 14;
static const uint8_t EXPANDER_ADDR = 0x20;  // TCA9554: pins 0-2 power/reset the panel
static const uint8_t TOUCH_V1 = 0x38, TOUCH_V2 = 0x15;

static spi_device_handle_t spi;
static int revision = 0;
static uint8_t touchAddr = 0;
static int xOffset = 0;  // CO5300 panel memory starts 16 columns in

static const size_t CHUNK_PX = 4096;   // pixels per SPI transaction
static uint16_t* dmaBuf = nullptr;     // internal, DMA-capable

static inline void csLow() { digitalWrite(PIN_CS, LOW); }
static inline void csHigh() { digitalWrite(PIN_CS, HIGH); }

// Register write: opcode 0x02, 24-bit address = command << 8, data on 1 line.
static void writeCmd(uint8_t cmd, const uint8_t* data = nullptr, size_t len = 0) {
  spi_transaction_t t = {};
  t.cmd = 0x02;
  t.addr = (uint32_t)cmd << 8;
  if (len <= 4) {
    t.flags = len ? SPI_TRANS_USE_TXDATA : 0;
    for (size_t i = 0; i < len; i++) t.tx_data[i] = data[i];
  } else {
    t.tx_buffer = data;
  }
  t.length = len * 8;
  csLow();
  spi_device_polling_transmit(spi, &t);
  csHigh();
}

static void writeCmd8(uint8_t cmd, uint8_t v) { writeCmd(cmd, &v, 1); }

static void setWindow(int x, int y, int w, int h) {
  x += xOffset;
  uint8_t ca[4] = {(uint8_t)(x >> 8), (uint8_t)x, (uint8_t)((x + w - 1) >> 8), (uint8_t)(x + w - 1)};
  uint8_t ra[4] = {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)((y + h - 1) >> 8), (uint8_t)(y + h - 1)};
  writeCmd(0x2A, ca, 4);  // column address
  writeCmd(0x2B, ra, 4);  // row address
  writeCmd(0x2C);         // memory write
}

void amoledPush(const uint16_t* pixels, int x, int y, int w, int h) {
  if (!revision || w <= 0 || h <= 0) return;
  setWindow(x, y, w, h);
  size_t total = (size_t)w * h, sent = 0;
  csLow();
  bool first = true;
  while (sent < total) {
    size_t n = total - sent < CHUNK_PX ? total - sent : CHUNK_PX;
    memcpy(dmaBuf, pixels + sent, n * 2);  // already high byte first
    spi_transaction_ext_t t = {};
    if (first) {
      // Pixel data: opcode 0x32 and address 0x003C00 on 1 line, data on 4 lines
      t.base.flags = SPI_TRANS_MODE_QIO;
      t.base.cmd = 0x32;
      t.base.addr = 0x003C00;
      first = false;
    } else {
      // Continuation of the same write: no opcode/address
      t.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR |
                     SPI_TRANS_VARIABLE_DUMMY;
      t.command_bits = 0;
      t.address_bits = 0;
      t.dummy_bits = 0;
    }
    t.base.tx_buffer = dmaBuf;
    t.base.length = n * 16;
    spi_device_polling_transmit(spi, (spi_transaction_t*)&t);
    sent += n;
  }
  csHigh();
}

void amoledSleep(bool sleep) {
  if (!revision) return;
  if (sleep) {
    writeCmd(0x28);  // display off
    writeCmd(0x10);  // sleep in
  } else {
    writeCmd(0x11);  // sleep out
    delay(120);
    writeCmd(0x29);  // display on
  }
}

void amoledBrightness(uint8_t level) {
  if (revision) writeCmd8(0x51, level);
}

// ---------------------------------------------------------------------------
static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static void expanderPower() {
  // Config register 0x03: pins 0-2 outputs. Output register 0x01: low, then high.
  Wire.beginTransmission(EXPANDER_ADDR);
  Wire.write(0x03);
  Wire.write(0xF8);
  Wire.endTransmission();
  Wire.beginTransmission(EXPANDER_ADDR);
  Wire.write(0x01);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(20);
  Wire.beginTransmission(EXPANDER_ADDR);
  Wire.write(0x01);
  Wire.write(0x07);
  Wire.endTransmission();
  delay(50);
}

bool amoledTouch(int& x, int& y) {
  if (!touchAddr) return false;
  Wire.beginTransmission(touchAddr);
  Wire.write(0x02);  // finger count, then X high/low, Y high/low (both chips)
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)touchAddr, 5) != 5) return false;
  uint8_t n = Wire.read(), xh = Wire.read(), xl = Wire.read(), yh = Wire.read(), yl = Wire.read();
  if (n == 0 || n > 2) return false;
  x = ((xh & 0x0F) << 8) | xl;
  y = ((yh & 0x0F) << 8) | yl;
  if (x >= AMOLED_W || y >= AMOLED_H) return false;
  return true;
}

static void touchWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(touchAddr);
  Wire.write(reg);
  Wire.write(v);
  Wire.endTransmission();
}

void amoledPrepareDeepSleep() {
  if (touchAddr == TOUCH_V1) {
    touchWrite(0xA4, 0x00);  // FT3168: interrupt line held low while touched
    touchWrite(0xA5, 0x01);  // "monitor" mode: low power, wakes on touch
  } else if (touchAddr == TOUCH_V2) {
    touchWrite(0xED, 200);   // CST816: interrupt pulse 20 ms (long enough to wake on)
    touchWrite(0xFA, 0x60);  // interrupt on touch / change
    touchWrite(0xFE, 0x00);  // allow its own low-power sleep (still wakes on touch)
  }
}

int amoledBegin() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  if (i2cPresent(EXPANDER_ADDR)) expanderPower();
  else Serial.println("[amoled] I/O expander not found");

  // Revision from the touch chip; the CST816 can doze, so give it a few tries.
  for (int tries = 0; tries < 20 && !touchAddr; tries++) {
    if (i2cPresent(TOUCH_V1)) touchAddr = TOUCH_V1;
    else if (i2cPresent(TOUCH_V2)) touchAddr = TOUCH_V2;
    else delay(25);
  }
  revision = touchAddr == TOUCH_V1 ? 1 : 2;  // nothing found: assume the current V2
  xOffset = revision == 2 ? 16 : 0;
  if (touchAddr == TOUCH_V2) {
    Wire.beginTransmission(TOUCH_V2);  // keep it awake so it answers reads
    Wire.write(0xFE);
    Wire.write(0x01);
    Wire.endTransmission();
  }
  Serial.printf("[amoled] board V%d (%s touch at 0x%02X)\n", revision,
                touchAddr == TOUCH_V1 ? "FT3168" : touchAddr == TOUCH_V2 ? "CST816" : "no",
                touchAddr);

  pinMode(PIN_CS, OUTPUT);
  csHigh();
  spi_bus_config_t bus = {};
  bus.data0_io_num = PIN_SDIO0;
  bus.data1_io_num = PIN_SDIO1;
  bus.sclk_io_num = PIN_SCLK;
  bus.data2_io_num = PIN_SDIO2;
  bus.data3_io_num = PIN_SDIO3;
  bus.data4_io_num = bus.data5_io_num = bus.data6_io_num = bus.data7_io_num = -1;
  bus.max_transfer_sz = CHUNK_PX * 2 + 8;
  bus.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_GPIO_PINS;
  if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return 0;
  spi_device_interface_config_t dev = {};
  dev.command_bits = 8;
  dev.address_bits = 24;
  dev.mode = 0;
  dev.clock_speed_hz = 40 * 1000 * 1000;
  dev.spics_io_num = -1;  // CS by hand: a pixel write spans several transactions
  dev.flags = SPI_DEVICE_HALFDUPLEX;
  dev.queue_size = 1;
  if (spi_bus_add_device(SPI2_HOST, &dev, &spi) != ESP_OK) return 0;
  spi_device_acquire_bus(spi, portMAX_DELAY);
  dmaBuf = (uint16_t*)heap_caps_malloc(CHUNK_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!dmaBuf) return 0;

  // Init sequences from GFX Library for Arduino (Arduino_SH8601 / Arduino_CO5300)
  writeCmd(0x01);  // software reset
  delay(200);
  writeCmd(0x11);  // sleep out
  delay(120);
  if (revision == 1) {
    writeCmd(0x13);         // normal display mode
    writeCmd(0x20);         // inversion off
    writeCmd8(0x3A, 0x05);  // 16 bits per pixel
    writeCmd(0x29);         // display on
    writeCmd8(0x53, 0x28);  // brightness control on
    writeCmd8(0x51, 0xD0);
    writeCmd8(0x58, 0x00);  // high contrast mode off
  } else {
    writeCmd8(0xFE, 0x00);
    writeCmd8(0xC4, 0x80);  // SPI mode control
    writeCmd8(0x3A, 0x55);  // 16 bits per pixel
    writeCmd8(0x53, 0x20);
    writeCmd8(0x63, 0xFF);  // HBM brightness
    writeCmd(0x29);         // display on
    writeCmd8(0x51, 0xD0);
    writeCmd8(0x58, 0x00);
  }
  delay(10);
  writeCmd(0x20);         // inversion off
  writeCmd8(0x36, 0x00);  // MADCTL: RGB, no flips
  return revision;
}
#endif  // BOARD_AMOLED18
