#include "jarvis.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <FS.h>
#include <LittleFS.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"

namespace {

const char *SYSTEM_PROMPT =
    "Jestes Jarvisem - asystentem glosowym wbudowanym w glosnik Bluetooth ESP32. "
    "Odpowiadasz ZAWSZE bardzo krotko (maksymalnie 1-2 zdania), w jezyku uzytkownika "
    "(polski lub angielski - odpowiedz w tym samym jezyku, w jakim do ciebie mowiono). "
    "Masz dostep do funkcji sterujacych urzadzeniem (glosnosc, dioda, odczyt mikrofonu, "
    "status, timery, tryb pracy) - uzyj ich, gdy uzytkownik o to poprosi, i potwierdz "
    "wykonanie jednym krotkim zdaniem. Nie cytuj parametrow technicznych i nie tlumacz "
    "jak dzialasz, po prostu odpowiedz jak normalny asystent.";

const char B64C[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

inline bool isB64(char c) {
  return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
         c == '+' || c == '/';
}

inline int b64val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

size_t b64Len(size_t n) { return 4 * ((n + 2) / 3); }

// Kodowanie base64 z buforem - jeden zapis TLS na ~1 kB zamiast 4 bajtow.
// (4-bajtowe zapisy zamrazily przy wiekszych nagraniach: 50k+ wywolan TLS)
template <typename W>
bool writeBase64(W &&w, const uint8_t *data, size_t len) {
  char buf[1024];
  size_t bl = 0;
  auto flush = [&]() -> bool {
    if (bl == 0) return true;
    bool ok = w(buf, bl);
    bl = 0;
    return ok;
  };
  auto put4 = [&](const char *q) -> bool {
    memcpy(buf + bl, q, 4);
    bl += 4;
    if (bl + 4 > sizeof(buf)) return flush();
    return true;
  };

  char q[4];
  size_t i = 0;
  while (i + 3 <= len) {
    uint32_t v = ((uint32_t)data[i] << 16) | ((uint32_t)data[i + 1] << 8) | data[i + 2];
    q[0] = B64C[(v >> 18) & 63];
    q[1] = B64C[(v >> 12) & 63];
    q[2] = B64C[(v >> 6) & 63];
    q[3] = B64C[v & 63];
    if (!put4(q)) return false;
    i += 3;
  }
  if (i < len) {
    uint32_t v = (uint32_t)data[i] << 16;
    int rem = (int)(len - i);
    if (rem == 2) v |= (uint32_t)data[i + 1] << 8;
    q[0] = B64C[(v >> 18) & 63];
    q[1] = B64C[(v >> 12) & 63];
    q[2] = (rem == 2) ? B64C[(v >> 6) & 63] : '=';
    q[3] = '=';
    if (!put4(q)) return false;
  }
  return flush();
}

void putU32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
void putU16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
uint32_t getU32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
uint16_t getU16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }

// ---------------------------------------------------------------- WAV decoder
// Dekoder strumienia WAV (mono/stereo, 16 bit) -> int16 mono.
class WavDecoder {
 public:
  void begin() {
    hdrLen_ = 0;
    parsed_ = false;
    dataOff_ = 0;
    dataRemaining_ = 0;
    rate_ = 24000;
    channels_ = 1;
    bits_ = 16;
    pendLen_ = 0;
  }

  uint32_t rate() const { return rate_; }
  uint16_t channels() const { return channels_; }
  bool parsed() const { return parsed_; }

  size_t feed(const uint8_t *data, size_t n, int16_t *out, size_t outCap) {
    size_t outN = 0;
    size_t i = 0;
    if (!parsed_) {
      while (i < n && hdrLen_ < sizeof(hdr_)) {
        hdr_[hdrLen_++] = data[i++];
        if (hdrLen_ >= 12) parseHeader();
      }
      if (!parsed_) return 0;
      size_t pcmInHdr = hdrLen_ - dataOff_;
      if (pcmInHdr > 0) {
        outN += emit(&hdr_[dataOff_], pcmInHdr, out + outN, outCap - outN);
      }
    }
    if (i < n) outN += emit(data + i, n - i, out + outN, outCap - outN);
    return outN;
  }

 private:
  void parseHeader() {
    if (hdrLen_ < 12) return;
    if (memcmp(hdr_, "RIFF", 4) != 0) return;
    size_t off = 12;
    while (off + 8 <= hdrLen_) {
      if (memcmp(&hdr_[off], "fmt ", 4) == 0 && off + 8 + 16 <= hdrLen_) {
        channels_ = getU16(&hdr_[off + 10]);
        rate_ = getU32(&hdr_[off + 12]);
        bits_ = getU16(&hdr_[off + 22]);
      } else if (memcmp(&hdr_[off], "data", 4) == 0) {
        dataOff_ = off + 8;
        dataRemaining_ = getU32(&hdr_[off + 4]);
        parsed_ = true;
        return;
      }
      uint32_t sz = getU32(&hdr_[off + 4]);
      off += 8 + sz + (sz & 1);
    }
  }

  size_t emit(const uint8_t *d, size_t n, int16_t *out, size_t cap) {
    size_t outN = 0;
    size_t i = 0;
    while (i < n) {
      if (pendLen_ == 0 && i + 2 <= n) {
        int16_t v = (int16_t)(d[i] | (d[i + 1] << 8));
        i += 2;
        if (channels_ >= 2) {
          // prawy kanal pomijamy - mono
          if (i + 2 <= n) {
            i += 2;
          } else {
            pend_[0] = d[i];
            pendLen_ = 1;
          }
        }
        if (outN < cap) out[outN++] = v;
      } else {
        uint8_t tmp[2];
        size_t need = 2 - pendLen_;
        size_t take = (n - i) < need ? (n - i) : need;
        memcpy(tmp + pendLen_, d + i, take);
        pendLen_ += take;
        i += take;
        if (pendLen_ == 2) {
          int16_t v = (int16_t)(tmp[0] | (tmp[1] << 8));
          pendLen_ = 0;
          if (outN < cap) out[outN++] = v;
        }
      }
    }
    return outN;
  }

  uint8_t hdr_[128];
  size_t hdrLen_ = 0;
  bool parsed_ = false;
  size_t dataOff_ = 0;
  uint32_t dataRemaining_ = 0;
  uint32_t rate_ = 24000;
  uint16_t channels_ = 1;
  uint16_t bits_ = 16;
  uint8_t pend_[2];
  size_t pendLen_ = 0;
};

// ---------------------------------------------------------------- resampler
// mono -> stereo z interpolacja liniowa (np. 24 kHz -> 44.1 kHz) + gain
class MonoToStereo {
 public:
  void setRates(uint32_t inRate, uint32_t outRate) {
    step_ = (double)inRate / (double)outRate;
  }
  void reset() {
    total_ = 0;
    nextPos_ = 0;
  }

  size_t process(const int16_t *in, size_t n, int16_t *out, size_t outCap, float gain) {
    for (size_t i = 0; i < n; i++) {
      ring_[ringPos_ % kRing] = in[i];
      ringPos_++;
      total_++;
    }
    size_t outN = 0;
    while (nextPos_ + 1.0 < (double)total_ && outN + 2 <= outCap) {
      size_t i0 = (size_t)nextPos_;
      double frac = nextPos_ - (double)i0;
      float v0 = ring_[i0 % kRing];
      float v1 = ring_[(i0 + 1) % kRing];
      float v = v0 + (v1 - v0) * (float)frac;
      v *= gain;
      int32_t s = (int32_t)v;
      if (s > 32000) s = 32000;
      if (s < -32000) s = -32000;
      out[outN++] = (int16_t)s;
      out[outN++] = (int16_t)s;
      nextPos_ += step_;
    }
    return outN;
  }

 private:
  static const size_t kRing = 1024;
  int16_t ring_[kRing];
  size_t ringPos_ = 0;
  size_t total_ = 0;
  double nextPos_ = 0;
  double step_ = 24000.0 / 44100.0;
};

}  // namespace

// ================================================================ transport

void Jarvis::begin(PCM5102Output *out, MicCapture *mic) {
  out_ = out;
  mic_ = mic;
  gain_ = DEFAULT_GAIN;
  tls_.setInsecure();
  tls_.setTimeout(20);
}

void Jarvis::setCredentials(const String &ssid, const String &pass, const String &key) {
  ssid_ = ssid;
  pass_ = pass;
  apiKey_ = key;
}

bool Jarvis::connectWifi(uint32_t timeoutMs) {
  if (ssid_.length() == 0) {
    Serial.println("WiFi: brak SSID (ustaw komenda 'w')");
    return false;
  }
  if (WiFi.status() == WL_CONNECTED) return true;
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(ssid_.c_str(), pass_.c_str());
  Serial.printf("WiFi: lacze z '%s' ...\n", ssid_.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < timeoutMs) {
    delay(100);
    Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi: nie udalo sie polaczyc");
    return false;
  }
  Serial.printf("WiFi: OK ip=%s rssi=%d\n", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
  return true;
}

bool Jarvis::wifiReady() const { return WiFi.status() == WL_CONNECTED; }

String Jarvis::ip() const { return WiFi.localIP().toString(); }

void Jarvis::setGain(float g) {
  if (g < 0.0f) g = 0.0f;
  if (g > 2.0f) g = 2.0f;
  gain_ = g;
}

int Jarvis::micLevel() const { return mic_ ? mic_->level() : 0; }

// ================================================================ HTTP

bool Jarvis::tlsConnect() {
  if (tlsOpen_ && tls_.connected()) return true;
  tls_.stop();
  tls_.setInsecure();
  tls_.setTimeout(5000);          // timeout gniazda (przy 20 ms handshake potrafi wisc)
  tls_.setHandshakeTimeout(15000); // maks. 15 s na handshake TLS
  if (!tls_.connect(GEMINI_HOST, 443)) {
    tlsOpen_ = false;
    Serial.println("TLS: nie udalo sie polaczyc z API");
    return false;
  }
  tlsOpen_ = true;
  return true;
}

void Jarvis::tlsClose() {
  tls_.stop();
  tlsOpen_ = false;
}

bool Jarvis::tlsWrite(const void *data, size_t len) {
  if (!tlsOpen_) return false;
  size_t w = tls_.write((const uint8_t *)data, len);
  return w == len;
}

bool Jarvis::httpBegin(const char *path, const char *contentType, size_t contentLength) {
  tlsClose();  // zawsze nowe polaczenie - unikamy martwych sesji keep-alive
  if (!tlsConnect()) return false;
  String req;
  req.reserve(320);
  req = "POST ";
  req += path;
  req += " HTTP/1.1\r\nHost: ";
  req += GEMINI_HOST;
  req += "\r\nContent-Type: ";
  req += contentType;
  req += "\r\nContent-Length: ";
  req += String((unsigned long)contentLength);
  req += "\r\nx-goog-api-key: ";
  req += apiKey_;
  req += "\r\nConnection: close\r\n\r\n";
  return tlsWrite(req.c_str(), req.length());
}

bool Jarvis::httpEnd() { return true; }

static bool readLineFrom(Client &c, String &out, uint32_t timeoutMs) {
  out = "";
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    int v = c.read();
    if (v < 0) {
      delay(2);
      continue;
    }
    if (v == 0) return false;  // zamkniete
    if (v == '\n') return true;
    if (v == '\r') continue;
    out += (char)v;
    if (out.length() > 2048) return false;
  }
  return false;
}

bool Jarvis::readHeaders() {
  String line;
  status_ = 0;
  contentLength_ = 0;
  chunked_ = false;
  remaining_ = 0;
  needCrlf_ = false;

  if (!readLineFrom(tls_, line, HTTP_TIMEOUT_MS)) return false;
  int sp = line.indexOf(' ');
  if (sp < 0) return false;
  int sp2 = line.indexOf(' ', sp + 1);
  String code = (sp2 > 0) ? line.substring(sp + 1, sp2) : line.substring(sp + 1);
  status_ = code.toInt();

  while (true) {
    if (!readLineFrom(tls_, line, HTTP_TIMEOUT_MS)) return false;
    if (line.length() == 0) break;
    int c = line.indexOf(':');
    if (c <= 0) continue;
    String k = line.substring(0, c);
    k.toLowerCase();
    String v = line.substring(c + 1);
    v.trim();
    if (k == "transfer-encoding" && v.indexOf("chunked") >= 0) {
      chunked_ = true;
    } else if (k == "content-length") {
      contentLength_ = (size_t)v.toInt();
    }
  }
  remaining_ = contentLength_;
  return true;
}

int Jarvis::bodyRead(uint8_t *buf, size_t n) {
  if (!chunked_) {
    if (contentLength_ > 0) {
      size_t want = (n < remaining_) ? n : remaining_;
      if (want == 0) return 0;
      int got = tls_.read(buf, want);
      if (got > 0) remaining_ -= got;
      return got;
    }
    // odczyt do zamkniecia polaczenia
    return tls_.read(buf, n);
  }

  // chunked transfer-encoding
  if (remaining_ == 0) {
    if (needCrlf_) {
      uint8_t crlf[2];
      int g = tls_.read(crlf, 2);
      if (g != 2) return -1;
      needCrlf_ = false;
    }
    String line;
    if (!readLineFrom(tls_, line, 5000)) return -1;
    uint32_t sz = (uint32_t)strtoul(line.c_str(), nullptr, 16);
    if (sz == 0) return 0;
    remaining_ = sz;
  }
  size_t want = (n < remaining_) ? n : remaining_;
  int got = tls_.read(buf, want);
  if (got > 0) {
    remaining_ -= got;
    if (remaining_ == 0) needCrlf_ = true;
  }
  return got;
}

bool Jarvis::readBodyToString(String &out, size_t maxBytes) {
  out = "";
  uint8_t buf[1024];
  uint32_t t0 = millis();
  while (millis() - t0 < HTTP_TIMEOUT_MS + 5000) {
    int got = bodyRead(buf, sizeof(buf));
    if (got < 0) {
      delay(5);
      continue;
    }
    if (got == 0) break;
    if (out.length() + got > maxBytes) {
      out.concat((const uint8_t *)buf, (unsigned int)(maxBytes - out.length()));
      break;
    }
    out.concat((const uint8_t *)buf, (unsigned int)got);
  }
  return true;
}

// ================================================================ STT

bool Jarvis::apiStt(const uint8_t *wav, size_t len, String &text) {
  if (len == 0) return false;
  const char *prefix = "{\"contents\":[{\"parts\":[{\"inlineData\":{\"mimeType\":\"audio/wav\",\"data\":\"";
  const char *suffix = "\"}},{\"text\":\"" GEMINI_STT_PROMPT "\"}]}]}";

  String path = "/v1beta/models/";
  path += GEMINI_MODEL_STT;
  path += ":generateContent";

  size_t bodyLen = strlen(prefix) + b64Len(len) + strlen(suffix);
  if (!httpBegin(path.c_str(), "application/json", bodyLen)) return false;
  if (!tlsWrite(prefix, strlen(prefix))) return false;

  auto writer = [this](const void *d, size_t n) -> bool {
    return this->tlsWrite(d, n);
  };
  if (!writeBase64(writer, wav, len)) return false;
  if (!tlsWrite(suffix, strlen(suffix))) return false;
  httpEnd();

  if (!readHeaders()) return false;
  if (status_ != 200) {
    String err;
    readBodyToString(err, 2048);
    Serial.printf("STT: HTTP %d %s\n", status_, err.c_str());
    return false;
  }

  String body;
  readBodyToString(body, 8192);
  return sttParse(body, text);
}

// Wersja plikowa - nagranie lezy w SPIFFS, wiec nie zjada RAM.
// Base64 jest kodowany strumieniowo (chunki 1.5 kB = wielokrotnosc 3).
bool Jarvis::apiSttFile(const char *filePath, String &text) {
  File f = LittleFS.open(filePath, FILE_READ);
  if (!f) {
    Serial.println("STT: brak pliku nagrania");
    return false;
  }
  size_t total = f.size();
  f.close();
  Serial.printf("STT: wysylam %lu bajtow z %s\n", (unsigned long)total, filePath);
  if (total == 0) return false;

  const char *prefix = "{\"contents\":[{\"parts\":[{\"inlineData\":{\"mimeType\":\"audio/wav\",\"data\":\"";
  const char *suffix = "\"}},{\"text\":\"" GEMINI_STT_PROMPT "\"}]}]}";

  String path = "/v1beta/models/";
  path += GEMINI_MODEL_STT;
  path += ":generateContent";

  size_t bodyLen = strlen(prefix) + b64Len(total) + strlen(suffix);
  uint32_t tStart = millis();
  if (!httpBegin(path.c_str(), "application/json", bodyLen)) return false;
  if (!tlsWrite(prefix, strlen(prefix))) return false;
  Serial.printf("STT: polaczenie TLS OK w %lu ms\n", (unsigned long)(millis() - tStart));

  f = LittleFS.open(filePath, FILE_READ);
  if (!f) return false;

  auto writer = [this](const void *d, size_t n) -> bool {
    return this->tlsWrite(d, n);
  };

  uint8_t chunk[1536];
  size_t carryLen = 0;
  size_t left = total;
  size_t sent = 0;
  bool ok = true;
  while (left > 0) {
    size_t want = sizeof(chunk) - carryLen;
    size_t n = left < want ? left : want;
    size_t got = 0;
    while (got < n) {
      int r = f.read(chunk + carryLen + got, n - got);
      if (r <= 0) {
        Serial.printf("STT: blad odczytu pliku (%d) po %lu bajtow\n", r,
                      (unsigned long)(total - left + got));
        ok = false;
        break;
      }
      got += (size_t)r;
    }
    if (!ok) break;
    if (got == 0) {
      Serial.println("STT: plik konczony wczesniej niz spodziewano");
      ok = false;
      break;
    }
    left -= got;
    sent += got;
    size_t have = carryLen + got;
    size_t use = (have / 3) * 3;
    if (use > 0 && !writeBase64(writer, chunk, use)) { ok = false; break; }
    carryLen = have - use;
    if (carryLen) memmove(chunk, chunk + use, carryLen);
  }
  f.close();
  if (!ok) return false;
  if (carryLen > 0 && !writeBase64(writer, chunk, carryLen)) return false;  // z paddingiem '='
  if (!tlsWrite(suffix, strlen(suffix))) return false;
  httpEnd();
  Serial.printf("STT: wyslano %lu bajtow (b64 %lu) w %lu ms\n", (unsigned long)sent,
                (unsigned long)b64Len(sent), (unsigned long)(millis() - tStart));

  if (!readHeaders()) return false;
  if (status_ != 200) {
    String err;
    readBodyToString(err, 2048);
    Serial.printf("STT: HTTP %d %s\n", status_, err.c_str());
    return false;
  }

  String body;
  readBodyToString(body, 8192);
  return sttParse(body, text);
}

bool Jarvis::sttParse(const String &body, String &text) {
  JsonDocument resp;
  if (deserializeJson(resp, body)) {
    Serial.println("STT: nie udalo sie sparsowac odpowiedzi");
    return false;
  }
  if (resp["error"].is<JsonObject>()) {
    Serial.printf("STT: blad API %s\n", resp["error"]["message"] | "?");
    return false;
  }
  const char *t = nullptr;
  JsonArray parts = resp["candidates"][0]["content"]["parts"];
  for (JsonVariant pv : parts) {
    if (pv["thought"].is<bool>() && pv["thought"].as<bool>()) continue;
    if (pv["audioTranscription"]["text"].is<const char *>()) {
      t = pv["audioTranscription"]["text"];
      break;
    }
    if (pv["text"].is<const char *>()) {
      t = pv["text"];
      break;
    }
  }
  if (!t) {
    Serial.println("STT: brak transkrypcji w odpowiedzi");
    Serial.printf("STT: odpowiedz (%.300s)\n", body.c_str());
    return false;
  }
  text = t;
  text.trim();
  if (text.length() == 0) {
    Serial.println("STT: pusta transkrypcja");
    return false;
  }
  return true;
}

// ================================================================ LLM

void Jarvis::buildToolDeclarations(JsonDocument &doc) {
  JsonArray arr = doc["tools"][0]["functionDeclarations"].to<JsonArray>();

  struct Def {
    const char *name;
    const char *desc;
  };

  // set_volume
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "set_volume";
    f["description"] = "Ustawia glosnosc odtwarzacza (0-100).";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
    JsonObject pr = p["properties"].to<JsonObject>();
    pr["level"]["type"] = "integer";
    pr["level"]["description"] = "Poziom glosnosci 0-100";
    p["required"].to<JsonArray>().add("level");
  }
  // play_tone
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "play_tone";
    f["description"] = "Odtwarza krotki dzwiek (beep) na glosniku.";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
    JsonObject pr = p["properties"].to<JsonObject>();
    pr["frequency_hz"]["type"] = "number";
    pr["frequency_hz"]["description"] = "Czestotliwosc w hercach (np. 880)";
    pr["duration_ms"]["type"] = "integer";
    pr["duration_ms"]["description"] = "Czas trwania w milisekundach";
  }
  // read_microphone
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "read_microphone";
    f["description"] = "Odczytuje aktualny poziom dzwieku z mikrofonu.";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
  }
  // set_led
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "set_led";
    f["description"] = "Steruje wbudowana dioda LED.";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
    JsonObject pr = p["properties"].to<JsonObject>();
    pr["state"]["type"] = "string";
    pr["state"]["description"] = "on, off albo blink";
    pr["times"]["type"] = "integer";
    pr["times"]["description"] = "Ile razy mrugac (gdy state=blink)";
  }
  // get_status
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "get_status";
    f["description"] = "Zwraca status urzadzenia: wolna pamiec, WiFi, czas pracy.";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
  }
  // stop_speech
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "stop_speech";
    f["description"] = "Zatrzymuje biezace odtwarzanie glosu.";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
  }
  // set_timer
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "set_timer";
    f["description"] = "Ustawia minutnik/timer. Po uplynieciu czasu urzadzenie zasygnalizuje dzwiekiem.";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
    JsonObject pr = p["properties"].to<JsonObject>();
    pr["seconds"]["type"] = "integer";
    pr["seconds"]["description"] = "Czas timera w sekundach";
    pr["label"]["type"] = "string";
    pr["label"]["description"] = "Opis timera (np. herbata)";
  }
  // list_functions
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "list_functions";
    f["description"] = "Zwraca liste wszystkich dostepnych funkcji urzadzenia.";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
  }
  // switch_mode
  {
    JsonObject f = arr.add<JsonObject>();
    f["name"] = "switch_mode";
    f["description"] = "Przelacza urzadzenie w tryb 'bt' (Bluetooth) lub 'jarvis' (asystent glosowy). Wymaga restartu.";
    JsonObject p = f["parameters"].to<JsonObject>();
    p["type"] = "object";
    JsonObject pr = p["properties"].to<JsonObject>();
    pr["mode"]["type"] = "string";
    pr["mode"]["description"] = "bt albo jarvis";
  }
}

bool Jarvis::dispatchLocal(const String &name, JsonVariantConst args, JsonObject &result) {
  result["ok"] = true;

  if (name == "set_volume") {
    int level = args["level"] | 0;
    if (level < 0) level = 0;
    if (level > 100) level = 100;
    setGain((float)level / 100.0f * 2.0f);
    result["volume"] = level;
    Serial.printf("FUNKCJA set_volume -> %d\n", level);
    return true;
  }
  if (name == "play_tone") {
    float hz = (float)(args["frequency_hz"] | 440.0);
    int ms = args["duration_ms"] | 200;
    if (hz < 100) hz = 100;
    if (hz > 8000) hz = 8000;
    if (ms < 20) ms = 20;
    if (ms > 3000) ms = 3000;
    playTone(hz, ms);
    result["frequency_hz"] = (int)hz;
    result["duration_ms"] = ms;
    return true;
  }
  if (name == "read_microphone") {
    int lvl = micLevel();
    result["level"] = lvl;
    Serial.printf("FUNKCJA read_microphone -> %d\n", lvl);
    return true;
  }
  if (name == "set_led") {
    String st = args["state"] | "on";
    int times = args["times"] | 3;
    if (st == "off") {
      digitalWrite(PIN_LED, LOW);
    } else if (st == "blink") {
      for (int i = 0; i < times; i++) {
        digitalWrite(PIN_LED, HIGH);
        delay(120);
        digitalWrite(PIN_LED, LOW);
        delay(120);
      }
    } else {
      digitalWrite(PIN_LED, HIGH);
    }
    result["state"] = st;
    return true;
  }
  if (name == "get_status") {
    result["free_heap"] = (int)ESP.getFreeHeap();
    result["wifi_ip"] = ip();
    result["wifi_rssi"] = (int)WiFi.RSSI();
    result["uptime_s"] = (int)(millis() / 1000);
    result["gain"] = (int)(gain_ * 50);
    Serial.printf("FUNKCJA get_status -> heap=%d rssi=%d\n", (int)ESP.getFreeHeap(), (int)WiFi.RSSI());
    return true;
  }
  if (name == "stop_speech") {
    stopSpeaking();
    result["stopped"] = true;
    return true;
  }
  if (name == "set_timer") {
    int sec = args["seconds"] | 0;
    if (sec < 1) sec = 1;
    if (sec > 3600) sec = 3600;
    timerEnd_ = millis() + (uint32_t)sec * 1000UL;
    timerLabel_ = args["label"] | "";
    result["seconds"] = sec;
    Serial.printf("FUNKCJA set_timer -> %d s (%s)\n", sec, timerLabel_.c_str());
    return true;
  }
  if (name == "list_functions") {
    result["functions"] = "set_volume, play_tone, read_microphone, set_led, get_status, "
                          "stop_speech, set_timer, list_functions, switch_mode";
    return true;
  }
  if (name == "switch_mode") {
    String m = args["mode"] | "";
    m.toLowerCase();
    result["mode"] = m;
    result["note"] = "Wymaga restartu urzadzenia";
    Serial.printf("FUNKCJA switch_mode -> %s\n", m.c_str());
    return true;
  }

  result["ok"] = false;
  result["error"] = "unknown function";
  return false;
}

bool Jarvis::llmRoundtrip(JsonDocument &req, String &reply, String &funcName, String &funcArgs) {
  String path = "/v1beta/models/";
  path += GEMINI_MODEL_LLM;
  path += ":generateContent";

  for (int round = 0; round < 4; round++) {
    String body;
    serializeJson(req, body);

    if (!httpBegin(path.c_str(), "application/json", body.length())) {
      Serial.printf("LLM: httpBegin nieudany (heap=%d)\n", (int)ESP.getFreeHeap());
      return false;
    }
    if (!tlsWrite(body.c_str(), body.length())) {
      Serial.println("LLM: tlsWrite nieudany");
      return false;
    }
    httpEnd();

    if (!readHeaders()) {
      Serial.println("LLM: brak naglowkow odpowiedzi (timeout)");
      return false;
    }
    if (status_ != 200) {
      String err;
      readBodyToString(err, 4096);
      Serial.printf("LLM: HTTP %d %s\n", status_, err.c_str());
      return false;
    }

    String resp;
    readBodyToString(resp, 32768);
    JsonDocument r;
    if (deserializeJson(r, resp)) {
      Serial.println("LLM: nie udalo sie sparsowac odpowiedzi");
      return false;
    }
    if (r["error"].is<JsonObject>()) {
      Serial.printf("LLM: blad API %s\n", r["error"]["message"] | "?");
      return false;
    }

    JsonArray srcParts = r["candidates"][0]["content"]["parts"];
    bool hasFunc = false;
    String fname, txt;
    JsonDocument argsDoc;
    for (JsonVariant pv : srcParts) {
      if (pv["functionCall"].is<JsonObject>()) {
        fname = pv["functionCall"]["name"] | "";
        argsDoc["a"] = pv["functionCall"]["args"];
        hasFunc = true;
      } else if (pv["text"].is<const char *>()) {
        txt += pv["text"] | "";
      }
    }

    if (!hasFunc) {
      reply = txt;
      return true;
    }

    // --- wykonanie funkcji lokalnej
    JsonDocument resDoc;
    JsonObject res = resDoc.to<JsonObject>();
    dispatchLocal(fname, argsDoc["a"].as<JsonVariantConst>(), res);

    funcName = fname;
    funcArgs = "";
    serializeJson(argsDoc["a"], funcArgs);

    // --- dobudowa historii: ture modelu (z thoughtSignature) + odpowiedz funkcji
    size_t idx = req["contents"].size();
    JsonObject modelTurn = req["contents"][idx].to<JsonObject>();
    modelTurn["role"] = "model";
    JsonArray mta = modelTurn["parts"].to<JsonArray>();
    mta.set(srcParts);  // kopia surowych partow (z thoughtSignature)

    size_t idx2 = req["contents"].size();
    JsonObject fnTurn = req["contents"][idx2].to<JsonObject>();
    fnTurn["role"] = "user";
    JsonArray fpa = fnTurn["parts"].to<JsonArray>();
    JsonObject fp = fpa.add<JsonObject>();
    JsonObject fr = fp["functionResponse"].to<JsonObject>();
    fr["name"] = fname;
    fr["response"].set(res);
  }
  return false;
}

bool Jarvis::askLlm(const String &text, String &reply, String &funcName, String &funcArgs) {
  JsonDocument req;
  req["systemInstruction"]["parts"][0]["text"] = SYSTEM_PROMPT;
  req["generationConfig"]["maxOutputTokens"] = 200;
  req["generationConfig"]["temperature"] = 0.6;
  req["contents"][0]["role"] = "user";
  req["contents"][0]["parts"][0]["text"] = text;
  buildToolDeclarations(req);
  req["toolConfig"]["functionCallingConfig"]["mode"] = "AUTO";
  return llmRoundtrip(req, reply, funcName, funcArgs);
}

// ================================================================ TTS

bool Jarvis::apiTts(const String &text, const char *voice) {
  if (text.length() == 0) return true;

  JsonDocument req;
  req["contents"][0]["parts"][0]["text"] = text;
  req["generationConfig"]["responseModalities"][0] = "AUDIO";
  req["generationConfig"]["speechConfig"]["voiceConfig"]["prebuiltVoiceConfig"]["voiceName"] = voice;

  String body;
  serializeJson(req, body);

  String path = "/v1beta/models/";
  path += GEMINI_MODEL_TTS;
  path += ":generateContent";

  if (!httpBegin(path.c_str(), "application/json", body.length())) return false;
  if (!tlsWrite(body.c_str(), body.length())) return false;
  httpEnd();

  if (!readHeaders()) return false;
  Serial.printf("TTS: HTTP %d chunked=%d len=%lu\n", status_, (int)chunked_,
                (unsigned long)contentLength_);
  if (status_ != 200) {
    String err;
    readBodyToString(err, 4096);
    Serial.printf("TTS: HTTP %d %s\n", status_, err.c_str());
    return false;
  }
  String prefix;

  // --- strumieniowe dekodowanie odpowiedzi: szukamy "data": "..." i dekodujemy base64
  const char key[] = "\"data\"";
  size_t matchLen = 0;
  int stage = 0;  // 0=szukam "data", 1=czekam ':', 2=czekam '"'
  bool inData = false;
  bool finished = false;

  WavDecoder wav;
  wav.begin();
  MonoToStereo resamp;
  resamp.setRates(24000, OUT_RATE);
  resamp.reset();

  static int16_t pcm[1024];
  static int16_t stereo[4096];
  size_t pcmFill = 0;
  size_t decodedSamples = 0;
  size_t writtenBytes = 0;

  uint8_t b64[4];
  size_t b64Len_ = 0;
  uint8_t dec[3];

  static uint8_t buf[1024];
  uint32_t t0 = millis();
  speaking_ = true;

  while (!finished) {
    if (!speaking_) break;
    int got = bodyRead(buf, sizeof(buf));
    if (got < 0) {
      delay(5);
      if (millis() - t0 > 120000) break;
      continue;
    }
    if (got == 0) break;
    t0 = millis();
    if (prefix.length() < 200) {
      size_t take = (size_t)got;
      if (take > 200 - prefix.length()) take = 200 - prefix.length();
      prefix.concat((const char *)buf, (unsigned int)take);
    }

    for (int i = 0; i < got && !finished; i++) {
      char c = (char)buf[i];
      if (!inData) {
        // szukamy klucza "data", potem ':' (dowolne biale znaki), potem '"'
        if (stage == 0) {
          if (c == key[matchLen]) {
            matchLen++;
            if (matchLen == sizeof(key) - 1) {
              stage = 1;
              matchLen = 0;
            }
          } else {
            matchLen = (c == '"') ? 1 : 0;
          }
        } else if (stage == 1) {
          if (c == ':') {
            stage = 2;
          } else if (c != ' ' && c != '\r' && c != '\n' && c != '\t') {
            stage = 0;
            matchLen = (c == '"') ? 1 : 0;
          }
        } else {
          if (c == '"') {
            inData = true;
            stage = 0;
          } else if (c != ' ' && c != '\r' && c != '\n' && c != '\t') {
            stage = 0;
            matchLen = (c == '"') ? 1 : 0;
          }
        }
        continue;
      }

      if (c == '"') {  // koniec danych audio
        inData = false;
        finished = true;
        break;
      }
      if (!isB64(c)) {
        if (c == '=') continue;
        continue;
      }
      b64[b64Len_++] = (uint8_t)c;
      if (b64Len_ < 4) continue;

      // 4 znaki base64 -> 3 bajty
      uint32_t v = 0;
      for (int k = 0; k < 4; k++) {
        int d = b64val((char)b64[k]);
        if (d < 0) d = 0;
        v = (v << 6) | (uint32_t)d;
      }
      dec[0] = (uint8_t)(v >> 16);
      dec[1] = (uint8_t)(v >> 8);
      dec[2] = (uint8_t)v;
      b64Len_ = 0;

      size_t produced = wav.feed(dec, 3, pcm + pcmFill, 1024 - pcmFill);
      decodedSamples += produced;
      pcmFill += produced;
      if (pcmFill >= 1024) {
        size_t n = resamp.process(pcm, pcmFill, stereo, 4096, gain_);
        if (n > 0) {
          out_->writeDirect((const uint8_t *)stereo, n * 2);
          writtenBytes += n * 2;
        }
        pcmFill = 0;
      }
    }
  }
  speaking_ = false;

  // koniec strumienia - wypchnij resztke
  if (pcmFill > 0) {
    size_t n = resamp.process(pcm, pcmFill, stereo, 4096, gain_);
    if (n > 0) {
      out_->writeDirect((const uint8_t *)stereo, n * 2);
      writtenBytes += n * 2;
    }
  }
  Serial.printf("TTS: prefiks: %.200s\n", prefix.c_str());
  Serial.printf("TTS: dekoder rate=%lu kan=%u parsed=%d, pcm=%lu, zapisano=%lu B, i2s_err=%lu\n",
                (unsigned long)wav.rate(), (unsigned)wav.channels(), (int)wav.parsed(),
                (unsigned long)decodedSamples, (unsigned long)writtenBytes,
                (unsigned long)0);
  return true;
}

bool Jarvis::speak(const String &text) {
  if (text.length() == 0) return true;
  // wybor glosu na podstawie znakow diakrytycznych (polskie znaki)
  const char *voice = TTS_VOICE_PL;
  for (unsigned int i = 0; i < text.length(); i++) {
    if ((unsigned char)text[i] >= 0xC0) {
      voice = TTS_VOICE_EN;
      break;
    }
  }
  Serial.printf("TTS: mowie (%d znakow, glos=%s)\n", (int)text.length(), voice);
  return apiTts(text, voice);
}

// ================================================================ petla

bool Jarvis::dumpRecording() {
  File f = LittleFS.open(REC_PATH, FILE_READ);
  if (!f) {
    Serial.println("DUMP: brak pliku /rec.wav");
    return false;
  }
  size_t total = f.size();
  Serial.printf("WAVB64 %lu\n", (unsigned long)total);

  static const char *B64C =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  uint8_t buf[768];   // wielokrotnosc 3
  size_t carry = 0;
  size_t left = total;
  char line[256];
  size_t ll = 0;
  while (left > 0) {
    size_t n = left > (sizeof(buf) - carry) ? (sizeof(buf) - carry) : left;
    int r = f.read(buf + carry, n);
    if (r <= 0) break;
    size_t have = carry + (size_t)r;
    left -= (size_t)r;
    size_t use = (have / 3) * 3;
    for (size_t i = 0; i + 3 <= use; i += 3) {
      uint32_t v = ((uint32_t)buf[i] << 16) | ((uint32_t)buf[i + 1] << 8) | buf[i + 2];
      line[ll++] = B64C[(v >> 18) & 63];
      line[ll++] = B64C[(v >> 12) & 63];
      line[ll++] = B64C[(v >> 6) & 63];
      line[ll++] = B64C[v & 63];
      if (ll >= sizeof(line) - 4) {
        line[ll] = 0;
        Serial.println(line);
        ll = 0;
      }
    }
    carry = have - use;
    if (carry) memmove(buf, buf + use, carry);
  }
  f.close();
  if (carry > 0) {
    uint32_t v = (uint32_t)buf[0] << 16;
    if (carry == 2) v |= (uint32_t)buf[1] << 8;
    line[ll++] = B64C[(v >> 18) & 63];
    line[ll++] = B64C[(v >> 12) & 63];
    line[ll++] = (carry == 2) ? B64C[(v >> 6) & 63] : '=';
    line[ll++] = '=';
  }
  if (ll > 0) {
    line[ll] = 0;
    Serial.println(line);
  }
  Serial.println("WAVEND");
  return true;
}

bool Jarvis::transcribeWav(const uint8_t *wav, size_t len, String &text) {
  return apiStt(wav, len, text);
}

bool Jarvis::listenAndRespond(JarvisResult &out) {
  if (!wifiReady()) return false;
  if (apiKey_.length() == 0) {
    Serial.println("JARVIS: brak klucza API (komenda 'g')");
    return false;
  }

  // nagranie lezy w SPIFFS (nie zjada RAM) - potem strumieniowo do API
  uint32_t rate = 0, ms = 0;
  if (!mic_->recordToFile(REC_PATH, &rate, &ms)) return false;

  out.utterance = "";
  bool okStt = apiSttFile(REC_PATH, out.utterance);
  if (!okStt) {
    Serial.println("JARVIS: transkrypcja nieudana");
    return false;
  }
  out.utterance.trim();
  Serial.printf("JARVIS: uslyszalem -> '%s'\n", out.utterance.c_str());
  if (out.utterance.length() == 0) return false;

  if (!askLlm(out.utterance, out.reply, out.funcName, out.funcArgs)) {
    Serial.println("JARVIS: LLM nieudany");
    return false;
  }
  out.reply.trim();
  Serial.printf("JARVIS: odpowiedz -> '%s'%s\n", out.reply.c_str(),
                out.funcName.length() ? (" [funkcja: " + out.funcName + "]").c_str() : "");
  return true;
}

void Jarvis::playTone(float hz, int ms) {
  if (!out_) return;
  const uint32_t rate = OUT_RATE;
  const int frames = 128;
  int16_t buf[frames * 2];
  double phase = 0;
  double step = 2.0 * M_PI * hz / rate;
  uint32_t total = (uint32_t)((double)ms * rate / 1000.0);
  uint32_t done = 0;
  while (done < total) {
    for (int i = 0; i < frames; i++) {
      int16_t s = (int16_t)(sin(phase) * 8000 * gain_);
      phase += step;
      if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
      buf[2 * i] = s;
      buf[2 * i + 1] = s;
    }
    out_->writeDirect((const uint8_t *)buf, sizeof(buf));
    done += frames;
  }
}

void Jarvis::tick() {
  if (timerEnd_ > 0 && (int32_t)(millis() - timerEnd_) >= 0) {
    timerEnd_ = 0;
    Serial.println("TIMER: uplynul czas");
    playTone(1760, 180);
    delay(250);
    playTone(1760, 180);
    if (timerLabel_.length() > 0) {
      String msg = "Czas na " + timerLabel_ + " minel";
      speak(msg);
    }
    timerLabel_ = "";
  }
}
