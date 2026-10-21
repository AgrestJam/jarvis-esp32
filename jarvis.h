/*
  Jarvis - asystent glosowy na ESP32.

  Pipeline (w pelni na free tier Gemini API, jeden klucz):
    mikrofon -> WAV -> gemini-3.5-transcribe      (STT, auto PL/EN)
              -> gemini-3.5-flash-lite            (LLM + function calling)
              -> gemini-3.8-flash-lite-tts        (TTS, WAV 24 kHz)
              -> I2S -> PCM5102 -> PAM8403

  Wyjscie TTS jest przesyłane strumieniowo (base64 -> dekodowanie "w locie"),
  wiec nie trzymamy calego audio w RAM.
*/

#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <WiFiClientSecure.h>
#include <WiFi.h>

#include "i2s_audio.h"
#include "mic_capture.h"

// wynik jednego rozpoznania + odpowiedzi
struct JarvisResult {
  String utterance;    // co zrozumial
  String reply;        // co odpowiedzial (tekst do wypowiedzenia)
  String funcName;     // wywolana funkcja (pusta = brak)
  String funcArgs;     // argumenty funkcji (JSON)
};

class Jarvis {
 public:
  void begin(PCM5102Output *out, MicCapture *mic);

  void setCredentials(const String &ssid, const String &pass, const String &key);
  const String &apiKey() const { return apiKey_; }

  bool connectWifi(uint32_t timeoutMs = WIFI_CONNECT_TIMEOUT_MS);
  bool wifiReady() const;
  String ip() const;

  // Pelna petla: czeka na glos, nagrywa, transkrybuje, pyta LLM, wykonuje
  // funkcje lokalne, mowi odpowiedz. Zwraca false gdy brak glosu.
  bool listenAndRespond(JarvisResult &out);

  // Pojedyncze kroki (debug/testy z konsoli)
  bool transcribeWav(const uint8_t *wav, size_t len, String &text);
  bool askLlm(const String &text, String &reply, String &funcName, String &funcArgs);
  bool speak(const String &text);
  bool dumpRecording();  // zrzut ostatniego nagrania (REC_PATH) na serial w base64

  void setGain(float g);
  float gain() const { return gain_; }
  int micLevel() const;
  void stopSpeaking() { speaking_ = false; }

  // timery (odliczane w tick())
  void tick();
  bool timerActive() const { return timerEnd_ > 0; }

  // JSON z deklaracjami funkcji lokalnych (dla LLM)
  void buildToolDeclarations(JsonDocument &doc);

 private:
  // --- transport HTTPS
  bool tlsConnect();
  void tlsClose();
  bool tlsWrite(const void *data, size_t len);
  bool httpBegin(const char *path, const char *contentType, size_t contentLength);
  bool httpEnd();
  int httpStatus();
  bool readHeaders();
  bool bodyChunked();
  int bodyRead(uint8_t *buf, size_t n);  // zwraca bajty odczytane, -1 = blad
  bool readBodyToString(String &out, size_t maxBytes);

  // --- API
  bool apiStt(const uint8_t *wav, size_t len, String &text);
  bool apiSttFile(const char *path, String &text);
  bool sttParse(const String &body, String &text);
  bool apiLlm(const String &text, String &reply, String &funcName, String &funcArgs, JsonDocument *rawParts);
  bool apiTts(const String &text, const char *voice);

  bool dispatchLocal(const String &name, JsonVariantConst args, JsonObject &result);
  bool llmRoundtrip(JsonDocument &req, String &reply, String &funcName, String &funcArgs);
  void playTone(float hz, int ms);

  PCM5102Output *out_ = nullptr;
  MicCapture *mic_ = nullptr;
  WiFiClientSecure tls_;
  bool tlsOpen_ = false;
  bool chunked_ = false;
  size_t remaining_ = 0;

  String ssid_, pass_, apiKey_;
  float gain_ = DEFAULT_GAIN;
  volatile bool speaking_ = false;

  // bufor nagrywania (malloc w trybie Jarvis, zwalniany po uzyciu)
  uint8_t *wavBuf_ = nullptr;
  size_t wavCap_ = 0;
  // naglowki HTTP
  int status_ = 0;
  size_t contentLength_ = 0;
  bool needCrlf_ = false;

  // timer
  uint32_t timerEnd_ = 0;
  String timerLabel_;

  friend class WavDecoder;
};
