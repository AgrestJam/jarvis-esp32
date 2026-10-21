/*
  Warstwa wyjscia audio: wlasny nadajnik I2S (sterownik IDF) + ring buffer
  + klasa A2DP dla biblioteki ESP32-A2DP.

  Przeniesione z bt_speaker.ino, zeby uzywac tego samego I2S w trybie
  Bluetooth i w trybie Jarvis (TTS).
*/

#pragma once

#include <Arduino.h>
#include <atomic>
#include <math.h>
#include <string.h>

#include "BluetoothA2DPSink.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "config.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ---------------------------------------------------------------- piny
static const int PIN_I2S_BCLK = 26;  // PCM5102 BCK
static const int PIN_I2S_LRCK = 22;  // PCM5102 LRCK
static const int PIN_I2S_DOUT = 25;  // PCM5102 DIN
static const int PIN_MIC_ADC = 34;   // MAX9814 OUT -> ADC1_CH6
static const int PIN_LED = 2;        // wbudowana dioda LED
static const int PIN_BUTTON = 0;     // przycisk BOOT = "push to talk"

// ---------------------------------------------------------------- I2S TX
class I2sTx {
 public:
  bool begin(uint32_t rate) {
    stop();

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);  // I2S0 zajmuje ADC continuous
    chan_cfg.dma_desc_num = I2S_DMA_DESC;
    chan_cfg.dma_frame_num = I2S_DMA_FRAMES;
    chan_cfg.auto_clear = true;  // przy braku danych I2S wysyla zera

    i2s_std_config_t std_cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(rate),
      .slot_cfg = I2S_STD_PHILIP_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
      .gpio_cfg = {
        .mclk = I2S_GPIO_UNUSED,
        .bclk = (gpio_num_t)PIN_I2S_BCLK,
        .ws = (gpio_num_t)PIN_I2S_LRCK,
        .dout = (gpio_num_t)PIN_I2S_DOUT,
        .din = I2S_GPIO_UNUSED,
        .invert_flags = {
          .mclk_inv = false,
          .bclk_inv = false,
          .ws_inv = false,
        },
      },
    };

    // APLL daje czysty zegar (PLL_160M na HW v1 wymaga dzielnika ulamkowego).
    bool wantApll = false;
#if SOC_I2S_SUPPORTS_APLL
    if (rate == 44100 || rate == 48000) {
      std_cfg.clk_cfg.clk_src = I2S_CLK_SRC_APLL;
      wantApll = true;
    }
#endif

    if (!setup(chan_cfg, std_cfg)) {
#if SOC_I2S_SUPPORTS_APLL
      if (wantApll) {  // fallback na PLL_160M
        std_cfg.clk_cfg.clk_src = I2S_CLK_SRC_DEFAULT;
        wantApll = false;
        if (!setup(chan_cfg, std_cfg)) return false;
      } else {
        return false;
      }
#else
      return false;
#endif
    }

    rate_ = rate;
    usedApll_ = wantApll;
    return true;
  }

  size_t write(const uint8_t *data, size_t len, uint32_t timeoutMs = 1000) {
    if (!chan_) return 0;
    size_t written = 0;
    esp_err_t err = i2s_channel_write(chan_, data, len, &written, timeoutMs);
    if (err != ESP_OK) {
      errors_++;
      return 0;
    }
    return written;
  }

  void stop() {
    if (chan_) {
      i2s_channel_disable(chan_);
      i2s_del_channel(chan_);
      chan_ = nullptr;
    }
  }

  bool ready() const { return chan_ != nullptr; }
  uint32_t rate() const { return rate_; }
  bool apll() const { return usedApll_; }
  uint32_t errors() const { return errors_; }

 private:
  bool setup(const i2s_chan_config_t &chan_cfg, const i2s_std_config_t &std_cfg) {
    if (i2s_new_channel(&chan_cfg, &chan_, nullptr) != ESP_OK) {
      chan_ = nullptr;
      return false;
    }
    if (i2s_channel_init_std_mode(chan_, &std_cfg) != ESP_OK) {
      stop();
      return false;
    }
    if (i2s_channel_enable(chan_) != ESP_OK) {
      stop();
      return false;
    }
    return true;
  }

  i2s_chan_handle_t chan_ = nullptr;
  uint32_t rate_ = 0;
  bool usedApll_ = false;
  uint32_t errors_ = 0;
};

// ---------------------------------------------------------------- ring buffer
// Jednokierunkowy ring buffer (SPSC) bez blokowania - producent: callback BT,
// konsument: task karmiacy I2S.
class SpscRing {
 public:
  static const size_t CAP = RING_BYTES;

  size_t write(const uint8_t *src, size_t len) {
    const size_t w = wpos_.load(std::memory_order_relaxed);
    const size_t r = rpos_.load(std::memory_order_acquire);
    const size_t used = w - r;
    size_t space = CAP - used;
    if (len > space) {
      dropped_ += (uint32_t)(len - space);
      len = space;
    }
    if (len == 0) return 0;
    size_t pos = w % CAP;
    size_t first = CAP - pos;
    if (first > len) first = len;
    memcpy(buf_ + pos, src, first);
    if (len > first) memcpy(buf_, src + first, len - first);
    wpos_.store(w + len, std::memory_order_release);
    return len;
  }

  size_t read(uint8_t *dst, size_t len) {
    const size_t r = rpos_.load(std::memory_order_relaxed);
    const size_t w = wpos_.load(std::memory_order_acquire);
    size_t avail = w - r;
    if (len > avail) len = avail;
    if (len == 0) return 0;
    size_t pos = r % CAP;
    size_t first = CAP - pos;
    if (first > len) first = len;
    memcpy(dst, buf_ + pos, first);
    if (len > first) memcpy(dst + first, buf_, len - first);
    rpos_.store(r + len, std::memory_order_release);
    return len;
  }

  void clear() {
    rpos_.store(wpos_.load(std::memory_order_acquire), std::memory_order_release);
  }

  size_t available() const {
    return wpos_.load(std::memory_order_acquire) - rpos_.load(std::memory_order_relaxed);
  }

  uint32_t dropped() const { return dropped_; }

 private:
  uint8_t buf_[CAP];
  std::atomic<size_t> wpos_{0};
  std::atomic<size_t> rpos_{0};
  uint32_t dropped_ = 0;  // tylko producent
};

// ---------------------------------------------------------------- wyjscie A2DP
// Wyjscie audio A2DP -> ring buffer -> task -> I2S -> PCM5102
class PCM5102Output : public BluetoothA2DPOutput {
 public:
  bool begin() override {
    if (!openI2s(44100)) return false;
    startFeeder();
    return true;
  }

  size_t write(const uint8_t *data, size_t len) override {
    if (!feederRunning_) {
      // I2S nieaktywne - dane dropujemy, ale zwracamy len, zeby petla w watku
      // BT nie wpadla w nieskonczona petle (biblioteka wymaga > 0 bajtow).
      dropped_ += (uint32_t)len;
      return len;
    }
    size_t n = ring_.write(data, len);
    if (n < len) dropped_ += (uint32_t)(len - n);
    bytes_ += n;
    packets_++;
    return len;
  }

  void end() override {
    stopFeeder();
    i2s_.stop();
    i2sReady_ = false;
    currentRate_ = 0;
  }

  void set_sample_rate(int rate) override {
    if (rate <= 0) return;
    if (i2sReady_ && (uint32_t)rate == currentRate_) {
      // Ta sama czestotliwosc - NIE ruszamy I2S (kazdy restart I2S daje
      // przerwe w zeglowaniu i trzask na wyjsciu).
      return;
    }
    reconfigure((uint32_t)rate);
  }

  void set_output_active(bool active) override {
    if (!active) {
      ring_.clear();
      uint8_t silence[256] = {0};
      i2s_.write(silence, sizeof(silence), 100);
    }
  }

  // ---- pomocnicze dla trybow testowych i Jarvis
  bool openI2s(uint32_t rate) {
    i2s_.stop();
    bool ok = i2s_.begin(rate);
    i2sReady_ = ok;
    currentRate_ = ok ? rate : 0;
    Serial.printf("I2S %s: BCK=%d LRCK=%d DOUT=%d rate=%lu zegar=%s DMA=%lux%lu\n",
                  ok ? "OK" : "BLAD", PIN_I2S_BCLK, PIN_I2S_LRCK, PIN_I2S_DOUT,
                  (unsigned long)rate, ok && i2s_.apll() ? "APLL" : "PLL160M",
                  (unsigned long)I2S_DMA_DESC, (unsigned long)I2S_DMA_FRAMES);
    return ok;
  }

  size_t writeDirect(const uint8_t *data, size_t len) {
    return i2s_.write(data, len, 1000);
  }

  void printStats() {
    Serial.printf("STAT: pakiety=%lu bajty=%lu ring=%lu/%lu drop=%lu i2s_err=%lu rate=%lu\n",
                  (unsigned long)packets_, (unsigned long)bytes_,
                  (unsigned long)ring_.available(), (unsigned long)SpscRing::CAP,
                  (unsigned long)(dropped_ + ring_.dropped()),
                  (unsigned long)i2s_.errors(),
                  (unsigned long)currentRate_);
  }

  uint32_t rate() const { return currentRate_; }

 private:
  void reconfigure(uint32_t rate) {
    bool feederWasRunning = feederRunning_;
    stopFeeder();
    ring_.clear();
    openI2s(rate);
    if (feederWasRunning) startFeeder();
  }

  static void feederTask(void *arg) {
    PCM5102Output *self = (PCM5102Output *)arg;
    uint8_t buf[2048];
    while (self->feederRunning_) {
      size_t n = self->ring_.read(buf, sizeof(buf));
      if (n == 0) {
        vTaskDelay(pdMS_TO_TICKS(2));
        continue;
      }
      size_t w = self->i2s_.write(buf, n, 200);
      if (w < n) {
        self->i2sShort_++;
      }
    }
    vTaskDelete(nullptr);
  }

  void startFeeder() {
    if (feederRunning_ || !i2sReady_) return;
    feederRunning_ = true;
    if (xTaskCreate(feederTask, "i2sfeed", 4096, this, 6, nullptr) != pdPASS) {
      feederRunning_ = false;
      Serial.println("I2S: nie udalo sie uruchomic taska feedera");
    }
  }

  void stopFeeder() {
    if (!feederRunning_) return;
    feederRunning_ = false;
    for (int i = 0; i < 200 && feederRunning_; i++) {
      delay(5);
    }
  }

  I2sTx i2s_;
  SpscRing ring_;
  volatile bool feederRunning_ = false;
  bool i2sReady_ = false;
  uint32_t currentRate_ = 0;
  uint32_t packets_ = 0;
  uint32_t bytes_ = 0;
  uint32_t dropped_ = 0;
  uint32_t i2sShort_ = 0;
};
