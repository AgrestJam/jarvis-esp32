/*
  Konfiguracja projektu Glosnik/Jarvis.

  Wszystkie wartosci mozna nadpisac z monitora portu szeregowego
  (komendy: 'w' - WiFi, 'g' - klucz API, 'j' - tryb pracy).
  Wartosci zapisane w NVS maja priorytet nad tymi ponizej.
*/

#pragma once

// ---------------------------------------------------------------- WiFi
#define WIFI_SSID_DEFAULT     "TUTAJ_NAZWA_SSID"
#define WIFI_PASSWORD_DEFAULT "TUTAJ_HASLO_WIFI"

// ---------------------------------------------------------------- Gemini API
// UWAGA: klucz jest zapisany w pliku - po zapisaniu danych w NVS mozna go
// tutaj usunac (obowiazuje wtedy wartosc z NVS).
#define GEMINI_API_KEY_DEFAULT "TUTAJ_KLUCZ_API"

#define GEMINI_HOST "generativelanguage.googleapis.com"

// Modele - wszystkie darmowe w free tier AI Studio:
//   gemini-3.5-flash-lite     - tekst + function calling  (najtansszy LLM)
//   gemini-3.5-transcribe     - rozpoznawanie mowy, auto-detekcja PL/EN
//   gemini-3.8-flash-lite-tts - synteza mowy (najtansszy TTS)
#define GEMINI_MODEL_LLM "gemini-3.5-flash-lite"
#define GEMINI_MODEL_STT "gemini-3.5-flash-lite"
// transcribe (gemini-3.5-transcribe) wymusza angielski - flash-lite radzi sobie z polskim
#define GEMINI_STT_PROMPT "Transkrybuj dokladnie wypowiedziane slowa po polsku. Zwroc TYLKO transkrypcje. Jesli w nagraniu nie ma wyraznej mowy, zwroc pusty tekst - nie wymyslaj."
#define GEMINI_MODEL_TTS "gemini-3.8-flash-lite-tts"

// Glosy TTS (prebuilt voices modeli Gemini TTS)
#define TTS_VOICE_PL "Kore"
#define TTS_VOICE_EN "Puck"

// ---------------------------------------------------------------- nagrywanie
#define REC_RATE         16000  // docelowy rate probek [Hz]
#define REC_MAX_SECONDS  5      // maksymalny czas nagrania [s] (nagranie w LittleFS)
#define REC_PATH         "/rec.wav"
#define REC_BLOCK        32     // probek na blok (obliczanie RMS)
#define VAD_MIN_RMS      150    // minimalny RMS traktowany jako glos
#define VAD_NOISE_RATIO  3      // prog = max(szum * ratio, VAD_MIN_RMS)
#define VAD_SILENCE_MS   900    // cisza konczaca nagranie [ms]
#define VAD_TRIGGER_MS   150    // ile ms glosu musi trwac, zeby odpalic nagrywanie

// ---------------------------------------------------------------- wyjscie audio
#define OUT_RATE         44100  // rate I2S (APLL, czysty zegar)
#define DEFAULT_GAIN     1.0f   // 0.0 - 2.0

// parametry I2S (DMA + jitter buffer strumienia BT)
#define I2S_DMA_DESC   8      // liczba deskryptorow DMA
#define I2S_DMA_FRAMES 256    // klatki (2 x 16 bit) w deskryptorze
#define RING_BYTES     16384  // jitter buffer: 16 kB ~= 93 ms @44.1 kHz

// ---------------------------------------------------------------- system
#define WIFI_CONNECT_TIMEOUT_MS 25000
#define HTTP_TIMEOUT_MS         20000
