/*
  Nagrywanie z mikrofonu analogowego (MAX9814 -> ADC1) z detekcja glosu (VAD).
  Probkowanie: ADC continuous + DMA (niezalezne od zapisu flash - brak
  kompresji czasu nagrania). Zapis do LittleFS przez osobne zadanie.
*/

#include "mic_capture.h"

#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_continuous.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"

namespace {
adc_continuous_handle_t s_cont = nullptr;
adc_channel_t s_channel = ADC_CHANNEL_6;
adc_cali_handle_t s_cali = nullptr;
int s_lastRaw = 2048;
int32_t s_lastDc = 2048;

const int ADC_MID = 2048;   // 0-4095, srodek zasilania MAX9814
const int ADC_SCALE = 8;    // przeskalowanie do int16

// --- asynchroniczny zapis nagrania do LittleFS (zapis blokuje cache flash)
const size_t WAV_RING = 4096;           // probek int16 (~256 ms przy 16 kHz)
int16_t *s_ring = nullptr;
volatile uint32_t s_head = 0, s_tail = 0;
volatile bool s_stop = false, s_done = false;
volatile uint32_t s_dropped = 0;
File s_file;

void writerTask(void *) {
  while (!s_stop || s_head != s_tail) {
    if (s_head == s_tail) {
      vTaskDelay(1);
      continue;
    }
    size_t idx = s_tail % WAV_RING;
    size_t avail = s_head - s_tail;
    size_t contig = WAV_RING - idx;
    if (avail > contig) avail = contig;
    s_file.write((const uint8_t *)&s_ring[idx], avail * 2);
    s_tail += avail;
  }
  s_done = true;
  vTaskDelete(nullptr);
}

// Uruchomienie ADC continuous (DMA) na kanale s_channel.
bool startContinuous(uint32_t rate) {
  adc_continuous_handle_cfg_t acfg = {};
  acfg.max_store_buf_size = 8192;
  acfg.conv_frame_size = 512;
  if (adc_continuous_new_handle(&acfg, &s_cont) != ESP_OK) {
    s_cont = nullptr;
    return false;
  }
  adc_digi_pattern_config_t pat = {};
  pat.atten = ADC_ATTEN_DB_12;
  pat.channel = (uint8_t)s_channel;
  pat.unit = ADC_UNIT_1;
  pat.bit_width = ADC_BITWIDTH_12;
  adc_continuous_config_t dcfg = {};
  dcfg.sample_freq_hz = rate;
  dcfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
  dcfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE1;
  dcfg.pattern_num = 1;
  dcfg.adc_pattern = &pat;
  if (adc_continuous_config(s_cont, &dcfg) != ESP_OK) {
    adc_continuous_deinit(s_cont);
    s_cont = nullptr;
    return false;
  }
  if (adc_continuous_start(s_cont) != ESP_OK) {
    adc_continuous_deinit(s_cont);
    s_cont = nullptr;
    return false;
  }
  return true;
}

inline int rawFromFrame(const uint8_t *p) {
  uint32_t w = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
               ((uint32_t)p[3] << 24);
  return (int)(w & 0xFFF);
}

// Oproznienie DMA (przed nagraniem, zeby nie nagrywac zaleglych probek).
void drainContinuous() {
  if (!s_cont) return;
  uint8_t buf[512];
  uint32_t got = 0;
  while (adc_continuous_read(s_cont, buf, sizeof(buf), &got, 0) == ESP_OK && got >= 4) {
    s_lastRaw = rawFromFrame(buf + got - 4);
  }
}
}  // namespace

void MicCapture::begin(int pin) {
  pin_ = pin;
  noiseFloor_ = 60;
  lastRms_ = 0;
  ready_ = false;

  adc_unit_t unit_id = ADC_UNIT_1;
  if (adc_oneshot_io_to_channel(pin, &unit_id, &s_channel) != ESP_OK) {
    Serial.printf("MIC: pin %d nie jest kanalem ADC\n", pin);
    return;
  }

  if (s_cali == nullptr) {
    adc_cali_line_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id = unit_id;
    cali_cfg.atten = ADC_ATTEN_DB_12;
    cali_cfg.bitwidth = ADC_BITWIDTH_12;
    cali_cfg.default_vref = 1100;
    if (adc_cali_create_scheme_line_fitting(&cali_cfg, &s_cali) != ESP_OK) {
      s_cali = nullptr;
    }
  }

  if (!s_cont && !startContinuous(REC_RATE * 2)) {
    Serial.println("MIC: nie udalo sie uruchomic ADC continuous");
    return;
  }

  ready_ = true;
  if (!s_ring) {
    s_ring = (int16_t *)malloc(WAV_RING * sizeof(int16_t));
    if (!s_ring) Serial.println("MIC: brak pamieci na bufor zapisu");
  }
  Serial.printf("MIC: ADC1 kanal %d (pin %d) gotowy%s, DMA %lu Hz\n", (int)s_channel, pin,
                s_cali ? ", kalibracja OK" : "", (unsigned long)(REC_RATE * 2));
}

void MicCapture::end() {
  ready_ = false;
  if (s_cont) {
    adc_continuous_stop(s_cont);
    adc_continuous_deinit(s_cont);
    s_cont = nullptr;
  }
}

void MicCapture::pump() {
  if (!s_cont) return;
  uint8_t buf[512];
  uint32_t got = 0;
  int32_t sum = 0;
  size_t n = 0;
  while (adc_continuous_read(s_cont, buf, sizeof(buf), &got, 0) == ESP_OK && got >= 4) {
    for (uint32_t i = 0; i + 4 <= got; i += 4) {
      int raw = rawFromFrame(buf + i);
      s_lastRaw = raw;
      int32_t d = raw - s_lastDc;
      s_lastDc += d / 256;
      sum += d * d;
      n++;
    }
  }
  if (n > 0) lastRms_ = (int)sqrt((double)(sum / (int32_t)n));
}

uint32_t MicCapture::measureRate(uint32_t samples) {
  (void)samples;
  return REC_RATE;  // probkowanie sprzetowe (DMA)
}

int MicCapture::readRaw() {
  if (!s_cont) return -1;
  drainContinuous();
  return s_lastRaw;
}

int MicCapture::readMilliVolts() {
  int raw = readRaw();
  if (raw < 0 || s_cali == nullptr) return -1;
  int mv = 0;
  if (adc_cali_raw_to_voltage(s_cali, raw, &mv) != ESP_OK) return -1;
  return mv;
}

size_t MicCapture::record(uint8_t *wav, size_t capacity, uint32_t *outRate, uint32_t *outMs, bool force) {
  if (!ready_ || wav == nullptr || capacity < 64) return 0;
  return recordCore(false, nullptr, wav, capacity, outRate, outMs, force);
}

bool MicCapture::recordToFile(const char *path, uint32_t *outRate, uint32_t *outMs, bool force) {
  if (!ready_ || path == nullptr) return false;
  return recordCore(true, path, nullptr, 0, outRate, outMs, force) > 0;
}

size_t MicCapture::recordCore(bool toFile, const char *path, uint8_t *wav, size_t capacity,
                               uint32_t *outRate, uint32_t *outMs, bool force) {
  if (!ready_ || !s_cont) return 0;
  const uint32_t rate = REC_RATE;
  const size_t maxSamples = toFile ? (size_t)rate * REC_MAX_SECONDS : (capacity - 44) / 2;
  size_t samples = 0;

  drainContinuous();

  // --- szum (kilka blokow) - odchylenie od sredniej
  int64_t acc = 0;
  int64_t meanAcc = 0;
  int64_t nSamples = 0;
  int blocks = 0;
  for (int b = 0; b < 12; b++) {
    int32_t sum = 0;
    int32_t meanSum = 0;
    for (int i = 0; i < REC_BLOCK; i++) {
      int raw = readRaw();
      if (raw < 0) raw = ADC_MID;
      meanSum += raw;
      int32_t d = raw - ADC_MID;
      sum += d * d;
    }
    meanAcc += meanSum;
    nSamples += REC_BLOCK;
    acc += sum / REC_BLOCK;
    blocks++;
    delay(5);
  }
  int32_t meanRaw = (int32_t)(meanAcc / (nSamples ? nSamples : 1));
  int32_t meanOff = meanRaw - ADC_MID;
  double var = (double)(acc / (blocks ? blocks : 1)) - (double)meanOff * meanOff;
  if (var < 0) var = 0;
  noiseFloor_ = (int)sqrt(var);
  if (noiseFloor_ < 20) noiseFloor_ = 20;
  int threshold = noiseFloor_ * VAD_NOISE_RATIO;
  if (threshold < VAD_MIN_RMS) threshold = VAD_MIN_RMS;
  Serial.printf("MIC: rate=%lu Hz szum=%d prog=%d\n", (unsigned long)rate, noiseFloor_, threshold);

  // --- plik + zadanie zapisujace
  File f;
  bool asyncWrite = false;
  if (toFile) {
    f = LittleFS.open(path, FILE_WRITE);
    if (!f) {
      Serial.println("MIC: nie mozna otworzyc pliku nagrania");
      return 0;
    }
    uint8_t hdr[44] = {0};
    writeWavHeader(hdr, 0, rate);
    f.write(hdr, 44);
    if (s_ring) {
      s_file = f;
      s_head = s_tail = 0;
      s_stop = false;
      s_done = false;
      s_dropped = 0;
      asyncWrite = true;
      // zadanie zapisujace startuje po wykryciu glosu (pre-roll czeka w ring)
    }
  }

  int32_t dc = s_lastDc;
  uint32_t clipped = 0;
  uint32_t triggerSamples = 0;
  uint32_t silenceSamples = 0;
  bool started = false;
  uint32_t recStartUs = esp_timer_get_time();
  uint32_t blockSamples = 0;
  int32_t blockSum = 0;
  uint8_t buf[1024];
  // ADC probkuje 2x szybciej (min. 20 kHz) - decymacja srednia do REC_RATE
  const uint32_t decim = 2;
  uint32_t decCnt = 0;
  int32_t decAcc = 0;
  bool decClip = false;

  while (true) {
    uint32_t got = 0;
    esp_err_t err = adc_continuous_read(s_cont, buf, sizeof(buf), &got, 200);
    if (err != ESP_OK || got < 4) {
      if (!started && esp_timer_get_time() - recStartUs > 15000000ULL) break;  // 15 s czekania
      continue;
    }

    for (uint32_t i = 0; i + 4 <= got; i += 4) {
      int rawHw = rawFromFrame(buf + i);
      s_lastRaw = rawHw;
      decAcc += rawHw;
      if (rawHw <= 2 || rawHw >= 4093) decClip = true;
      if (++decCnt < decim) continue;
      int raw = decAcc / (int32_t)decim;
      if (decClip) clipped++;
      decAcc = 0;
      decCnt = 0;
      decClip = false;

      dc += (raw - dc) / 256;
      int32_t v = (raw - dc) * ADC_SCALE;
      if (v > 32000) v = 32000;
      if (v < -32000) v = -32000;
      if (samples < maxSamples || !started) {
        int16_t s = (int16_t)v;
        if (toFile) {
          if (asyncWrite) {
            if (!started) {
              // pre-roll: trzymamy tylko ostatnie WAV_RING probek, bez zapisu
              if (s_head - s_tail >= WAV_RING) s_tail++;
              s_ring[s_head % WAV_RING] = s;
              s_head++;
            } else if (s_head - s_tail < WAV_RING) {
              s_ring[s_head % WAV_RING] = s;
              s_head++;
            } else {
              s_dropped++;
            }
          } else {
            f.write((const uint8_t *)&s, 2);
          }
        } else {
          if (started) memcpy(wav + 44 + samples * 2, &s, 2);
        }
        if (started) samples++;
      }
      blockSum += v * v;
      blockSamples++;

      if (blockSamples >= REC_BLOCK) {
        int blockRms = (int)sqrt((double)(blockSum / (int32_t)blockSamples));
        lastRms_ = blockRms;
        blockSum = 0;
        blockSamples = 0;

        if (!started) {
          if (force) {
            started = true;
            Serial.printf("MIC: nagranie wymuszone (%d rms)\n", blockRms);
          } else if (blockRms >= threshold) {
            triggerSamples += REC_BLOCK;
            if (triggerSamples >= (uint32_t)rate * VAD_TRIGGER_MS / 1000) {
              started = true;
              silenceSamples = 0;
              Serial.printf("MIC: glos wykryty (%d rms)\n", blockRms);
            }
          } else {
            triggerSamples = 0;
          }
          if (started) {
            recStartUs = esp_timer_get_time();
            samples = 0;
            if (toFile && asyncWrite) {
              xTaskCreatePinnedToCore(writerTask, "wavwrite", 4096, nullptr, 2, nullptr, 0);
            }
          }
        } else {
          if (blockRms >= threshold / 2) {
            silenceSamples = 0;
          } else {
            silenceSamples += REC_BLOCK;
            if (silenceSamples >= (uint32_t)rate * VAD_SILENCE_MS / 1000) break;
          }
          if (samples >= maxSamples) break;
        }
      }
    }
    if (started && samples >= maxSamples) break;
  }

  if (toFile && asyncWrite) {
    s_stop = true;
    uint32_t t0 = millis();
    while (!s_done && millis() - t0 < 15000) delay(5);
    f.close();
  }

  if (!started || samples == 0) {
    if (toFile) {
      f.close();
      LittleFS.remove(path);
    }
    Serial.println("MIC: nie wykryto glosu");
    return 0;
  }

  uint32_t ms = (uint32_t)((uint64_t)samples * 1000ULL / rate);
  if (toFile) {
    f.close();
    File ck = LittleFS.open(path, FILE_READ);
    size_t fsize = ck ? ck.size() : 0;
    if (ck) ck.close();
    if (fsize <= 44) {
      Serial.println("MIC: pusty plik nagrania");
      LittleFS.remove(path);
      return 0;
    }
    File rf = LittleFS.open(path, "r+");
    if (!rf) {
      Serial.println("MIC: nie mozna otworzyc pliku do poprawki naglowka");
      return 0;
    }
    uint8_t hdr[44] = {0};
    writeWavHeader(hdr, (uint32_t)(fsize - 44), rate);
    rf.seek(0);
    size_t hw = rf.write(hdr, 44);
    rf.close();
    Serial.printf("MIC: plik %s -> %lu bajtow (naglowek %lu)\n", path, (unsigned long)fsize,
                  (unsigned long)hw);
  } else {
    writeWavHeader(wav, (uint32_t)(samples * 2), rate);
  }

  if (outRate) *outRate = rate;
  if (outMs) *outMs = ms;
  uint32_t realMs = (uint32_t)((esp_timer_get_time() - recStartUs) / 1000ULL);
  Serial.printf("MIC: nagrano %lu ms (%lu probek), czas rzeczywisty %lu ms, dc=%ld\n",
                (unsigned long)ms, (unsigned long)samples, (unsigned long)realMs, (long)dc);
  if (clipped * 200 > samples) {
    Serial.printf("MIC: UWAGA przesterowanie! %lu probek na granicy ADC (%.1f%%) - "
                  "zmniejsz gain MAX9814 lub odsun mikrofon\n",
                  (unsigned long)clipped, 100.0 * clipped / samples);
  }
  if (s_dropped) Serial.printf("MIC: drop %lu probek (ring pelny)\n", (unsigned long)s_dropped);
  return 44 + samples * 2;
}

void MicCapture::writeWavHeader(uint8_t *wav, uint32_t dataBytes, uint32_t rate) {
  uint32_t byteRate = rate * 2;         // mono, 16 bit
  uint32_t riffSize = 36 + dataBytes;
  memcpy(wav + 0, "RIFF", 4);
  memcpy(wav + 4, &riffSize, 4);
  memcpy(wav + 8, "WAVE", 4);
  memcpy(wav + 12, "fmt ", 4);
  uint32_t fmtSize = 16;
  memcpy(wav + 16, &fmtSize, 4);
  uint16_t audioFmt = 1;    // PCM
  uint16_t channels = 1;
  uint16_t bits = 16;
  memcpy(wav + 20, &audioFmt, 2);
  memcpy(wav + 22, &channels, 2);
  memcpy(wav + 24, &rate, 4);
  memcpy(wav + 28, &byteRate, 4);
  uint16_t blockAlign = 2;
  memcpy(wav + 32, &blockAlign, 2);
  memcpy(wav + 34, &bits, 2);
  memcpy(wav + 36, "data", 4);
  memcpy(wav + 40, &dataBytes, 4);
}

size_t MicCapture::saveWav(const char *path, const uint8_t *wav, size_t len) {
  File f = LittleFS.open(path, FILE_WRITE);
  if (!f) return 0;
  size_t w = f.write(wav, len);
  f.close();
  return w;
}
