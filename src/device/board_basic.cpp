// Elecrow CrowPanel 7.0" (the basic one, not the Advance: ESP32-S3-WROOM-1-N4R8, 800x480, 4 MB flash)
// Display, touch and backlight. Pins and timings follow Elecrow's own gfx_conf.h (CrowPanel_70) and
// schematic. This panel has no backlight coprocessor and no buzzer: the backlight is GPIO 2, and the
// touch chip's reset line is on a PCA9557 port expander (on the board versions that have one).
#include <sdkconfig.h>
#if !CONFIG_IDF_TARGET_ESP32P4 && defined(MESHTOP_BOARD_BASIC)
#include "board.h"

#include <algorithm>
#include <Arduino.h>
#include <Wire.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_rgb.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <esp_heap_caps.h>

#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <lvgl.h>
#include "device/serial_log.h"  // last: Serial is the tee that also keeps the log for the SD card

namespace board {

static constexpr int W = 800, H = 480;
static constexpr int I2C_SDA = 19, I2C_SCL = 20;
static constexpr int PIN_BACKLIGHT = 2;  // also switches the panel's power: low = panel off
static constexpr uint8_t ADDR_EXPANDER = 0x18;  // PCA9557: IO0 = touch reset, IO1 = touch interrupt
static constexpr uint8_t ADDR_TOUCH_A = 0x5D, ADDR_TOUCH_B = 0x14;  // GT911: which one depends on the reset sequence

static esp_lcd_panel_handle_t panel = nullptr;
static SemaphoreHandle_t vsyncSem = nullptr;
static lgfx::Touch_GT911 touch;

static bool IRAM_ATTR onVsync(esp_lcd_panel_handle_t, const esp_lcd_rgb_panel_event_data_t *, void *) {
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(vsyncSem, &woken);
  return woken == pdTRUE;
}

// See board.cpp: LVGL renders small strips into internal RAM, each copied once into the PSRAM framebuffer.
static void flush(lv_display_t *disp, const lv_area_t *a, uint8_t *px) {
  esp_lcd_panel_draw_bitmap(panel, a->x1, a->y1, a->x2 + 1, a->y2 + 1, px);
  lv_display_flush_ready(disp);
}

static void readTouch(lv_indev_t *, lv_indev_data_t *data) {
  lgfx::touch_point_t p;
  if (touch.getTouchRaw(&p, 1)) {
    data->state = LV_INDEV_STATE_PRESSED;
    data->point.x = p.x;
    data->point.y = p.y;
  } else {
    data->state = LV_INDEV_STATE_RELEASED;
  }
}

static uint32_t tick() { return millis(); }

static bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static void expander(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADDR_EXPANDER);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

// Elecrow's V3.0 start-up sequence for the touch chip: hold reset and interrupt low, release reset,
// then give the interrupt line back. Registers: 1 = output levels, 3 = direction (1 = input).
static void resetTouch() {
  expander(1, 0x00);
  expander(3, 0x00);
  delay(20);
  expander(1, 0x01);
  delay(100);
  expander(3, 0x02);
}

bool begin() {
  pinMode(PIN_BACKLIGHT, OUTPUT);
  digitalWrite(PIN_BACKLIGHT, HIGH);  // panel power on before anything is drawn

  Wire.begin(I2C_SDA, I2C_SCL);
  delay(50);
  const bool hasExpander = probe(ADDR_EXPANDER);
  if (hasExpander) resetTouch();
  uint8_t touchAddr = 0;
  for (int tries = 0; tries < 10 && !touchAddr; tries++) {
    if (probe(ADDR_TOUCH_A)) touchAddr = ADDR_TOUCH_A;
    else if (probe(ADDR_TOUCH_B)) touchAddr = ADDR_TOUCH_B;
    else delay(50);
  }
  Serial.printf("[board] basic 7.0 panel: port expander %s, touch at 0x%02X\n", hasExpander ? "found" : "not found", touchAddr);

  {
    auto cfg = touch.config();
    cfg.x_min = 0;
    cfg.x_max = W;
    cfg.y_min = 0;
    cfg.y_max = H;
    cfg.pin_int = -1;
    cfg.pin_rst = -1;
    cfg.bus_shared = false;
    cfg.offset_rotation = 0;
    cfg.i2c_port = I2C_NUM_0;
    cfg.pin_sda = I2C_SDA;
    cfg.pin_scl = I2C_SCL;
    cfg.freq = 400000;
    cfg.i2c_addr = touchAddr ? touchAddr : ADDR_TOUCH_A;
    touch.config(cfg);
  }
  Wire.end();
  if (!touch.init()) Serial.println("[board] GT911 touch init failed");

  vsyncSem = xSemaphoreCreateBinary();
  esp_lcd_rgb_panel_config_t pc = {};
  pc.clk_src = LCD_CLK_SRC_DEFAULT;
  pc.timings.pclk_hz = 15000000;  // Elecrow: 12 MHz in one example, 15 MHz in another and on the wiki
  pc.timings.h_res = W;
  pc.timings.v_res = H;
  pc.timings.hsync_pulse_width = 48;
  pc.timings.hsync_back_porch = 40;
  pc.timings.hsync_front_porch = 40;
  pc.timings.vsync_pulse_width = 31;
  pc.timings.vsync_back_porch = 13;
  pc.timings.vsync_front_porch = 1;
  pc.timings.flags.pclk_active_neg = 1;
  pc.data_width = 16;
  pc.bits_per_pixel = 16;
  pc.num_fbs = 1;
  pc.bounce_buffer_size_px = W * 20;  // see board.cpp
  pc.dma_burst_size = 64;
  pc.hsync_gpio_num = GPIO_NUM_39;
  pc.vsync_gpio_num = GPIO_NUM_40;
  pc.de_gpio_num = GPIO_NUM_41;
  pc.pclk_gpio_num = GPIO_NUM_0;
  pc.disp_gpio_num = -1;
  const int pins[16] = {15, 7, 6, 5, 4, 9, 46, 3, 8, 16, 1, 14, 21, 47, 48, 45};  // B0-B4, G0-G5, R0-R4
  for (int i = 0; i < 16; i++) pc.data_gpio_nums[i] = pins[i];
  pc.flags.fb_in_psram = 1;
  if (esp_lcd_new_rgb_panel(&pc, &panel) != ESP_OK) {
    Serial.println("[board] 20-line bounce buffers failed, retrying with 10");
    pc.bounce_buffer_size_px = W * 10;
    if (esp_lcd_new_rgb_panel(&pc, &panel) != ESP_OK) return false;
  }
  Serial.printf("[board] panel on core %d, pclk %u, bounce %u lines, internal free %u\n", xPortGetCoreID(),
                (unsigned)pc.timings.pclk_hz, (unsigned)(pc.bounce_buffer_size_px / W), (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  esp_lcd_rgb_panel_event_callbacks_t cbs = {};
  cbs.on_vsync = onVsync;
  esp_lcd_rgb_panel_register_event_callbacks(panel, &cbs, nullptr);
  esp_lcd_panel_reset(panel);
  esp_lcd_panel_init(panel);

  lv_init();
  lv_tick_set_cb(tick);
  void *fb = nullptr;
  esp_lcd_rgb_panel_get_frame_buffer(panel, 1, &fb);
  if (fb) memset(fb, 0, W * H * 2);
  static constexpr int LINES = 12;
  const size_t bufSize = W * LINES * 2;
  void *b1 = heap_caps_aligned_alloc(4, bufSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!b1) {
    Serial.println("[board] low internal RAM: draw buffer in PSRAM");
    b1 = heap_caps_aligned_alloc(4, bufSize, MALLOC_CAP_SPIRAM);
  }
  lv_display_t *d = lv_display_create(W, H);
  lv_display_set_color_format(d, LV_COLOR_FORMAT_RGB565);
  lv_display_set_flush_cb(d, flush);
  lv_display_set_buffers(d, b1, nullptr, bufSize, LV_DISPLAY_RENDER_MODE_PARTIAL);
  lv_indev_t *in = lv_indev_create();
  lv_indev_set_type(in, LV_INDEV_TYPE_POINTER);
  lv_indev_set_read_cb(in, readTouch);

  ledcAttach(PIN_BACKLIGHT, 300, 8);  // 300 Hz, as in Elecrow's example
  backlight(100);
  return true;
}

void backlight(int pct) {
  ledcWrite(PIN_BACKLIGHT, (uint32_t)(std::clamp(pct, 0, 100) * 255) / 100);
}

void beep(int) {}  // no buzzer on this panel
void loop() {}

bool touchHeld() {
  lgfx::touch_point_t p;
  return touch.getTouchRaw(&p, 1) > 0;
}

}  // namespace board

#endif  // basic CrowPanel 7.0
