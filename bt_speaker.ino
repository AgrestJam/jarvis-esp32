/*
  Glosnik Bluetooth ESP32 (PCM5102 + PAM8403) + asystent glosowy "Jarvis".

  Tryby (przelaczane komenda w Monitorze portu, 115200 baud, tryb zapisywany
  w NVS i wymaga restartu):
    b - tryb Bluetooth (glośnik A2DP)
    j - tryb Jarvis (asystent glosowy: mikrofon -> STT -> LLM -> TTS)

  Polecenia:
    b/j  - przelacz tryb (zapis w NVS + restart)
    l    - nasluch jednego polecenia (w trybie Jarvis)
    p    - pytanie tekstowe do LLM (wpisz tekst po komendzie)
    w    - ustaw SSID/haslo WiFi
    g    - ustaw klucz Gemini API
    x    - zapomnij dane logowania
    t    - ton 1 kHz (test DAC -> wzmacniacz -> glosniki)
    m    - petla zwrotna mikrofonu (mikrofon -> glosniki)
    v    - odczyt ADC mikrofonu
    a    - test szybkosci odczytow ADC + poziom szumu
    s    - statystyki strumienia
    h    - pomoc

  API (wszystkie darmowe w free tier AI Studio, jeden klucz):
    STT  -> gemini-3.5-transcribe     (auto-detekcja jezyka PL/EN)
    LLM  -> gemini-3.5-flash-lite     (function calling)
    TTS  -> gemini-3.8-flash-lite-tts (mono 24 kHz WAV)
*/

#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>

#include "BluetoothA2DPSink.h"
#include "config.h"
#include "i2s_audio.h"
#include "jarvis.h"
#include "mic_capture.h"

static const char *BT_NAME = "Jarvis_Glosnik";
static const uint32_t TONE_RATE = 44100;
static const uint32_t MIC_RATE = 8000;
static const uint32_t TONE_HZ = 1000;

enum class Mode { BT, TONE, MIC, JARVIS };

static PCM5102Output pcm5102;
static BluetoothA2DPSink a2dp_sink;
static MicCapture mic;
static Jarvis jarvis;
static Preferences prefs;

static Mode mode = Mode::BT;
static bool btRunning = false;
static bool jarvisReady = false;

// ---------------------------------------------------------------- BT
static void onConnectionState(esp_a2d_connection_state_t state, void *obj) {
  Serial.printf("BT: %s\n", a2dp_sink.to_str(state));
}

static void onSampleRate(uint16_t rate) {
  Serial.printf("BT: sample rate = %u Hz\n", (unsigned)rate);
}

static void onVolume(int volume) {
  Serial.printf("BT: glosnosc = %d\n", volume);
}

static void startBt() {
  a2dp_sink.set_output(pcm5102);
  a2dp_sink.set_on_connection_state_changed(onConnectionState);
  a2dp_sink.set_sample_rate_callback(onSampleRate);
  a2dp_sink.set_on_volumechange(onVolume);
  a2dp_sink.start(BT_NAME, true);  // true = auto-reconnect
  btRunning = true;
  mode = Mode::BT;
  Serial.printf("Tryb BT: urzadzenie '%s' czeka na sparowanie\n", BT_NAME);
}

static void stopBt() {
  if (!btRunning) return;
  a2dp_sink.end();  // release_memory=false
  btRunning = false;
}

static void loadJarvisCreds() {
  String ssid = prefs.getString("ssid", WIFI_SSID_DEFAULT);
  String pass = prefs.getString("pass", WIFI_PASSWORD_DEFAULT);
  String key = prefs.getString("key", GEMINI_API_KEY_DEFAULT);
  jarvis.setCredentials(ssid, pass, key);
}

// ---------------------------------------------------------------- Jarvis
static void startJarvis() {
  mode = Mode::JARVIS;
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  loadJarvisCreds();

  Serial.printf("JARVIS: klucz API %s, SSID '%s'\n",
                jarvis.apiKey().length() ? "OK" : "BRAK", prefs.getString("ssid", WIFI_SSID_DEFAULT).c_str());

  if (jarvis.connectWifi()) {
    jarvisReady = true;
    pcm5102.openI2s(OUT_RATE);  // wyjscie dla TTS (APLL 44.1 kHz)
    Serial.printf("JARVIS: gotowy, ip=%s. Nacisnij przycisk BOOT i powiedz komende.\n",
                  jarvis.ip().c_str());
  } else {
    jarvisReady = false;
    Serial.println("JARVIS: brak WiFi - ustaw dane komenda 'w'");
  }
}

static void jarvisListen(bool force) {
  if (!jarvisReady) {
    Serial.println("JARVIS: najpierw ustaw WiFi (komenda 'w')");
    return;
  }
  digitalWrite(PIN_LED, HIGH);
  JarvisResult res;
  bool ok = jarvis.listenAndRespond(res);
  digitalWrite(PIN_LED, LOW);
  if (!ok) return;
  if (res.reply.length() > 0) {
    jarvis.speak(res.reply);
  }
}

// ---------------------------------------------------------------- pomoc
static void printHelp() {
  Serial.println("Komendy:");
  Serial.println("  b - tryb Bluetooth (restart)");
  Serial.println("  j - tryb Jarvis (asystent glosowy, restart)");
  Serial.println("  l - nasluch jednego polecenia glosowego");
  Serial.println("  p - pytanie tekstowe do LLM");
  Serial.println("  w - ustaw SSID/haslo WiFi");
  Serial.println("  g - ustaw klucz Gemini API");
  Serial.println("  x - zapomnij dane logowania");
  Serial.println("  t - ton 1kHz (test DAC/wzmacniacza)");
  Serial.println("  m - petla zwrotna mikrofonu");
  Serial.println("  v - odczyt ADC mikrofonu");
  Serial.println("  a - test ADC (szybkosc odczytow, poziom szumu)");
  Serial.println("  s - statystyki strumienia");
  Serial.println("  d - zrzucie ostatniego nagrania na serial (base64 -> WAV na PC)");
  Serial.println("  h - pomoc");
}

static void readLineSerial(String &out, uint32_t timeoutMs = 30000) {
  out = "";
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r') continue;
      if (c == '\n') return;
      out += c;
    }
    delay(2);
  }
}

static void setWifi() {
  Serial.print("SSID> ");
  String ssid;
  readLineSerial(ssid);
  Serial.print("Haslo> ");
  String pass;
  readLineSerial(pass);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  loadJarvisCreds();
  Serial.printf("Zapisano WiFi '%s'. Restart komenda 'j'.\n", ssid.c_str());
}

static void setApiKey() {
  Serial.print("Klucz API> ");
  String key;
  readLineSerial(key);
  key.trim();
  prefs.putString("key", key);
  loadJarvisCreds();
  Serial.printf("Zapisano klucz (%d znakow).\n", (int)key.length());
}

static void clearCreds() {
  prefs.remove("ssid");
  prefs.remove("pass");
  prefs.remove("key");
  Serial.println("Usunieto dane logowania.");
}

static void setMode(char m) {
  prefs.putString("mode", String(m));
  Serial.println("Tryb zapisany, restart...");
  delay(300);
  ESP.restart();
}

static bool handleCommand(char c) {
  switch (c) {
    case 'b':
    case 'B':
      setMode('b');
      return true;
    case 'j':
    case 'J':
      setMode('j');
      return true;
    case 'l':
    case 'L':
      jarvisListen(false);
      return false;
    case 'p':
    case 'P': {
      Serial.print("Pytanie> ");
      String q;
      readLineSerial(q);
      if (q.length() == 0) return false;
      String reply, fn, fa;
      if (jarvis.askLlm(q, reply, fn, fa)) {
        Serial.printf("LLM: %s\n", reply.c_str());
        if (fn.length()) Serial.printf("  [funkcja: %s %s]\n", fn.c_str(), fa.c_str());
      }
      return false;
    }
    case 'y':
    case 'Y': {
      Serial.println("TTS: test syntezy mowy...");
      if (!jarvis.wifiReady() && !jarvis.connectWifi()) {
        Serial.println("TTS: brak WiFi");
        return false;
      }
      uint32_t t0 = millis();
      bool ok = jarvis.speak("Czesc, tu Jarvis. Testuje syntezator mowy.");
      Serial.printf("TTS: %s (%lu ms)\n", ok ? "OK" : "blad", (unsigned long)(millis() - t0));
      return false;
    }
    case 'w':
    case 'W':
      setWifi();
      return false;
    case 'g':
    case 'G':
      setApiKey();
      return false;
    case 'x':
    case 'X':
      clearCreds();
      return false;
    case 't':
    case 'T':
      stopBt();
      mode = Mode::TONE;
      pcm5102.openI2s(TONE_RATE);
      Serial.println("Tryb TONE: ton 1kHz na wyjsciu DAC");
      return true;
    case 'm':
    case 'M':
      stopBt();
      mode = Mode::MIC;
      pcm5102.openI2s(MIC_RATE);
      Serial.println("Tryb MIC: mikrofon -> glosniki");
      return true;
    case 'v':
    case 'V': {
      int raw = mic.readRaw();
      int mv = mic.readMilliVolts();
      Serial.printf("MIC: raw=%d mV=%d rms=%d\n", raw, mv, mic.level());
      return false;
    }
    case 'a':
    case 'A': {
      uint32_t r = mic.measureRate(3000);
      Serial.printf("ADC: %lu odczytow/s (%.1f kHz), heap=%d\n", (unsigned long)r, r / 1000.0,
                    (int)ESP.getFreeHeap());
      return false;
    }
    case 's':
    case 'S':
      pcm5102.printStats();
      Serial.printf("HEAP: wolne=%d, najmniejsze=%d\n", (int)ESP.getFreeHeap(),
                    (int)ESP.getMinFreeHeap());
      return false;
    case 'd':
    case 'D':
      jarvis.dumpRecording();
      return false;
    case 'h':
    case 'H':
      printHelp();
      return false;
    default:
      return false;
  }
}

static bool pollSerial() {
  bool changed = false;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') continue;
    if (handleCommand(c)) changed = true;
  }
  return changed;
}

// ---------------------------------------------------------------- tryby
static void runTone() {
  static const int FRAMES = 256;
  int16_t buf[FRAMES * 2];
  double phase = 0;
  const double step = 2.0 * M_PI * TONE_HZ / TONE_RATE;

  while (mode == Mode::TONE) {
    for (int i = 0; i < FRAMES; i++) {
      int16_t sample = (int16_t)(sin(phase) * 10000);
      phase += step;
      if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
      buf[2 * i] = sample;
      buf[2 * i + 1] = sample;
    }
    pcm5102.writeDirect((const uint8_t *)buf, sizeof(buf));
    pollSerial();
  }
}

static void runMic() {
  static const int FRAMES = 128;
  int16_t buf[FRAMES * 2];
  const uint32_t period_us = 1000000UL / MIC_RATE;

  while (mode == Mode::MIC) {
    uint32_t next = micros();
    for (int i = 0; i < FRAMES; i++) {
      int32_t raw = mic.readRaw();
      if (raw < 0) raw = 2048;
      int32_t sample = (raw - 2048) * 6;
      if (sample > 30000) sample = 30000;
      if (sample < -30000) sample = -30000;
      buf[2 * i] = (int16_t)sample;
      buf[2 * i + 1] = (int16_t)sample;

      next += period_us;
      int32_t wait = (int32_t)(next - micros());
      if (wait > 0) delayMicroseconds(wait);
    }
    pcm5102.writeDirect((const uint8_t *)buf, sizeof(buf));
    pollSerial();
  }
}

// ---------------------------------------------------------------- setup/loop
void setup() {
  Serial.begin(115200);
  delay(300);

  prefs.begin("jarvis", false);
  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS: nie udalo sie zamontowac (nagrania nie beda dzialac)");
  } else {
    Serial.printf("LittleFS: %lu bajtow, w uzyciu %lu\n", (unsigned long)LittleFS.totalBytes(),
                  (unsigned long)LittleFS.usedBytes());
  }
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  mic.begin(PIN_MIC_ADC);
  jarvis.begin(&pcm5102, &mic);
  loadJarvisCreds();

  Serial.println();
  Serial.println("=== Glosnik Bluetooth ESP32 / Jarvis v3 ===");
  Serial.printf("heap na starcie: %d bajtow\n", (int)ESP.getFreeHeap());

  String m = prefs.getString("mode", "b");
  if (m == "j") {
    startJarvis();
  } else {
    printHelp();
    startBt();
  }
}

void loop() {
  if (mode == Mode::TONE) {
    runTone();
    return;
  }
  if (mode == Mode::MIC) {
    runMic();
    return;
  }
  if (mode == Mode::JARVIS) {
    mic.pump();
    jarvis.tick();
    // przycisk BOOT = "push to talk"
    if (digitalRead(PIN_BUTTON) == LOW) {
      delay(50);
      while (digitalRead(PIN_BUTTON) == LOW) {
        pollSerial();
        delay(10);
      }
      delay(150);
      jarvisListen(true);
    }
    pollSerial();
    if (!jarvisReady) {
      static uint32_t lastRetry = 0;
      if (millis() - lastRetry > 15000) {
        lastRetry = millis();
        jarvis.connectWifi();
      }
    }
    delay(5);
    return;
  }

  mic.pump();
  pollSerial();
  static uint32_t lastStat = 0;
  if (millis() - lastStat > 10000) {
    lastStat = millis();
    pcm5102.printStats();
  }
  delay(10);
}
