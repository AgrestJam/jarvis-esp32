/*
  Nagrywanie z mikrofonu analogowego (MAX9814 -> ADC1) z detekcja glosu (VAD).
  Wynik: gotowy plik WAV (mono, 16 bit) w buforze RAM, gotowy do wyslania
  do modelu transkrypcyjnego Gemini.
*/

#pragma once

#include <Arduino.h>
#include <math.h>
#include <stdint.h>

class MicCapture {
 public:
  void begin(int pin);
  void end();

  // Osiagnalny rate odczytow ADC (pomiar w petli) - do kalibracji nagrywania.
  uint32_t measureRate(uint32_t samples = 2000);

  // Pojedynczy odczyt (driver_ng) - wartosc surowa i napięcie [mV].
  int readRaw();
  int readMilliVolts();

  // Nagrywa do bufora wav (z naglowkiem WAV).
  // Zwraca liczbe bajtow zapisanych do bufora (0 = brak glosu / blad).
  // outRate - faktyczny rate probek, outMs - czas nagrania [ms].
  // force=true - start natychmiast (przycisk "push to talk"), koniec po ciszy.
  size_t record(uint8_t *wav, size_t capacity, uint32_t *outRate, uint32_t *outMs, bool force = false);

  // Nagrywa do pliku WAV w SPIFFS (nie zjada RAM). Zwraca true/false.
  bool recordToFile(const char *path, uint32_t *outRate, uint32_t *outMs, bool force = false);

  // Aktualny poziom (RMS) - do diagnostyki i progu VAD.
  int level() const { return lastRms_; }
  int noiseFloor() const { return noiseFloor_; }

  // Oproznienie bufora DMA (wywolywane z petli glownej gdy nie nagrywamy).
  void pump();

  // Ostatni zapisany WAV do pliku (do debugu) - zwraca liczbe bajtow.
  size_t saveWav(const char *path, const uint8_t *wav, size_t len);

 private:
  void writeWavHeader(uint8_t *wav, uint32_t dataBytes, uint32_t rate);
  size_t recordCore(bool toFile, const char *path, uint8_t *wav, size_t capacity,
                     uint32_t *outRate, uint32_t *outMs, bool force);

  int pin_ = -1;
  int noiseFloor_ = 60;
  int lastRms_ = 0;
  bool ready_ = false;
};
