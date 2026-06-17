#include <SPI.h>
#include <RF24.h>
#include <DHT.h>
#include <hardware/watchdog.h>
#include "pico/mutex.h"   // çekirdekler arası mutex

#define DHTPIN  22
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);
unsigned long lastDHTTime = 0;

#define MQ5PIN       26   // GP26 / ADC0 (CRITICAL: MQ5 output is 5V. Use a 10k/20k voltage divider to scale down to 3.3V max for RP2040!)
unsigned long lastMQ5Time = 0;

// ─── RUNTIME-ADJUSTABLE TELEMETRY REFRESH RATE (set via WPF cmd 0x05) ───
volatile unsigned long statsRefreshInterval = 1000; // ms, default 1s — Core0 yazar, Core1 okur

#define BUZZER_PIN 15 // GP15 (Physical Pin 20)

#define FRAME_SIZE   32
#define TEXT_BUF     600

#define NX_TX        0
#define NX_RX        1
#define RF_CE        20
#define RF_CSN       17
#define RF_SCK       18
#define RF_MOSI      19
#define RF_MISO      16

RF24 radio(RF_CE, RF_CSN);

const uint64_t pipeAddress = 0xE8E8F0F0E1LL;

uint8_t  frame[FRAME_SIZE];

char     textBuf[TEXT_BUF];
uint16_t textLen = 0;

char printQueue[TEXT_BUF] = "";
unsigned long lastScrollTime = 0;

unsigned long lastPacketTime = 0;
bool          connectionLost = false;
bool          hasFirstConnection = false; // Becomes true only when the first valid RF frame lands

// ─── 4-ROW ROLLING TERMINAL CONSOLE (Nextion t3, 28 chars/row) ───
char displayLines[4][33] = { "", "", "", "" };

// ─── WIRELESS PACKET COUNTER (PDR) STATS ───
unsigned long picoRxCount = 0;
unsigned long csharpTxCount = 0;
static uint8_t lastIncomingTxByte = 0;

// ─── GAS ALARM / NON-BLOCKING SIREN STATE ───
bool gasAlarmActive = false;
unsigned long lastSirenTime = 0;
bool sirenState = false;

// ─── INTER-CORE PAYLAŞIMLI DURUM ──────────────────────────────────────────────
// Core0 = RF + paket işleme + MQ5/alarm/siren.  Core1 = Serial1(Nextion) + DHT11.
// radio/SPI'ye SADECE Core0, Serial1/dht'ye SADECE Core1 dokunur.

// Core0 -> Core1 ekran komut posta kutusu (tek yazan/tek okuyan, 32-bit hizalı = atomik)
volatile bool    nxClearReq    = false;  // 0x03: temizle + sleep=0 + dim=100 (normale dön)
volatile bool    nxSleepReq    = false;  // 0xFF: temizle + sleep=1
volatile int8_t  nxDimReq      = -1;     // 0x04: -1 yok / 0 kapat / 100 aç
volatile int16_t nxPicReq      = -1;     // 0x02: -1 yok / 7..20 resim ID
volatile bool    nxConnLostMsg = false;  // bağlantı koptu satırını bas
volatile bool    nxReconnMsg   = false;  // yeniden bağlandı satırını bas

// Core0 hesaplar, Core1 ekrana basar
volatile int           sharedGasValue = 0;
volatile unsigned long sharedCsharpTx = 0;
volatile unsigned long sharedPicoRx   = 0;

// DHT sağlığı: Core1 üretir, Core0 (0x09 self-test) okur
volatile bool sharedDhtOk = false;

// Core0 -> Core1 metin teslimi (çok-byte => mutex korumalı)
mutex_t       textMutex;
char          inboundText[TEXT_BUF];
volatile bool inboundTextReady = false;

uint8_t calcChecksum(const uint8_t* f) {
  uint8_t c = 0;
  for (uint8_t i = 1; i <= 29; i++) c ^= f[i];
  return c;
}

// ─── RF GÖNDERİM YARDIMCILARI (SADECE CORE 0 — radio/SPI'ye tek çekirdek dokunur) ───
void rfSendReliable(uint8_t* f) {
  radio.stopListening();
  bool ok = false;
  for (int i = 0; i < 3; i++) { if (radio.write(f, FRAME_SIZE)) { ok = true; break; } delay(1); }
  if (!ok) radio.flush_tx();
  radio.txStandBy(); // Drain TX FIFO over the air before flipping CE for RX
  radio.startListening();
}

void sendEmergencyFrame(uint8_t type) {
  uint8_t t[32]; memset(t, 0, sizeof(t));
  t[0] = '<'; t[1] = 0x07; t[2] = 0; t[3] = type;
  uint8_t cs = 0; for (uint8_t i = 1; i <= 29; i++) cs ^= t[i];
  t[30] = cs; t[31] = '$';
  rfSendReliable(t);
}

void sendGasAlarm(int raw) {
  uint8_t a[32]; memset(a, 0, sizeof(a));
  a[0] = '<'; a[1] = 0x08; a[3] = (raw >> 8) & 0xFF; a[4] = raw & 0xFF;
  uint8_t cs = 0; for (uint8_t i = 1; i <= 29; i++) cs ^= a[i];
  a[30] = cs; a[31] = '$';
  rfSendReliable(a);
}

void nextionEnd() {
  Serial1.write(0xFF);
  Serial1.write(0xFF);
  Serial1.write(0xFF);
}

void appendText() {
  for (uint8_t i = 3; i <= 28; i++) { // i==29 reserved for the rolling TX counter byte
    uint8_t c = frame[i];
    if (c == 0) break;
    if (textLen < TEXT_BUF - 1) textBuf[textLen++] = (char)c;
  }
}

void updateNextionTerminal() {
  Serial1.print("t3.txt=\"");
  Serial1.print(displayLines[0]);
  Serial1.print("\\r");
  Serial1.print(displayLines[1]);
  Serial1.print("\\r");
  Serial1.print(displayLines[2]);
  Serial1.print("\\r");
  Serial1.print(displayLines[3]);
  Serial1.print("\"");
  nextionEnd();
}

void shiftTerminalLine(const char* srcLine) {
  // Cascade-shift older rows upward (0<-1<-2<-3) — buffer only, no Serial1 redraw
  strncpy(displayLines[0], displayLines[1], 32); displayLines[0][32] = '\0';
  strncpy(displayLines[1], displayLines[2], 32); displayLines[1][32] = '\0';
  strncpy(displayLines[2], displayLines[3], 32); displayLines[2][32] = '\0';
  // Write new chunk into row 3, force-capped at 32 chars
  strncpy(displayLines[3], srcLine, 32);
  displayLines[3][32] = '\0';
}

void pushTerminalLine(const char* srcLine) {
  shiftTerminalLine(srcLine);
  updateNextionTerminal();
}

// Görüntü belleğini (4 satır + scroller kuyruğu) sıfırla — SADECE CORE 1 çağırır.
// CLEAR/INTERRUPT/CONNECTION-LOST sonrası eski metnin ekrana geri sızmasını engeller.
// NOT: textBuf/textLen Core0'a aittir; onun sıfırlaması dispatch() içinde yapılır.
void clearDisplay() {
  for (uint8_t i = 0; i < 4; i++) displayLines[i][0] = '\0';
  printQueue[0] = '\0';
}

// ─── PAKET YÖNLENDİRİCİ (SADECE CORE 0) — Serial1'e ASLA DOKUNMAZ ───
// Ekran komutları posta kutusuna yazılır; Core1 (loop1) bunları Nextion'a basar.
void dispatch() {
  switch (frame[1]) {
    case 0x00: {
      // Hardware status request from C# → assemble protocol-compliant reply frame
      uint8_t reply[32];
      memset(reply, 0, sizeof(reply));
      reply[0] = '<';
      reply[1] = 0x00;                              // Status response command
      reply[2] = 0x01;                              // Pico health = OK
      reply[3] = connectionLost ? 0x00 : 0x01;     // RF link status
      reply[4] = radio.getARC();                    // RF auto-retry count (link quality)
      uint8_t cs = 0;
      for (uint8_t i = 1; i <= 29; i++) cs ^= reply[i];
      reply[30] = cs;
      reply[31] = '$';
      rfSendReliable(reply);
      break;
    }

    case 0x09: {
      // Deep self-test: DHT artık Core1'de → sağlığı paylaşılan bayraktan al; MQ5 Core0'da
      uint8_t reply[32];
      memset(reply, 0, sizeof(reply));
      reply[0] = '<';
      reply[1] = 0x09;                              // Self-test response command
      reply[2] = sharedDhtOk ? 0x01 : 0x00;        // DHT durumu (Core1 üretir)

      int gas = analogRead(MQ5PIN);                 // MQ5 Core0'da kalır (ADC)
      reply[3] = (gas >= 50 && gas <= 4080) ? 0x01 : 0x00; // MQ5 durumu (kopuk/kısa devre tespiti)

      uint8_t cs = 0;
      for (uint8_t i = 1; i <= 29; i++) cs ^= reply[i];
      reply[30] = cs;
      reply[31] = '$';
      rfSendReliable(reply);
      break;
    }

    case 0x01:
      if (frame[2] == 0) {
        textLen = 0; // Guard against multi-packet frame drops corrupting buffer index
      }
      appendText();                                 // textBuf/textLen Core0'a ait
      if (frame[31] == '$') {
        textBuf[textLen] = '\0';
        Serial.println(textBuf);                    // USB debug — Core0
        // Tamamlanan mesajı Core1'e teslim et (printQueue/scroller Core1'de)
        mutex_enter_blocking(&textMutex);
        if (!inboundTextReady) {
          strncpy(inboundText, textBuf, TEXT_BUF - 1);
          inboundText[TEXT_BUF - 1] = '\0';
          inboundTextReady = true;
        }
        mutex_exit(&textMutex);
        textLen = 0;
      }
      break;

    case 0x02: {
      uint8_t picId = frame[3];
      if (picId >= 7 && picId <= 20) nxPicReq = picId; // Core1 p7.pic basacak
      break;
    }

    case 0x03:
      textLen = 0;            // Core0'ın metin tamponunu sıfırla
      nxClearReq = true;      // Core1: temizle + sleep=0 + dim=100 (normale dön)
      break;

    case 0x04:
      nxDimReq = frame[3] ? 100 : 0; // Core1 dim uygulayacak
      break;

    case 0x05: {
      // UI refresh-rate downlink. frame[3..4] = 16-bit interval in ms.
      unsigned long newInterval = ((unsigned long)frame[3] << 8) | frame[4];
      if (newInterval < 200)   newInterval = 200;    // floor (protect UART/RF)
      if (newInterval > 10000) newInterval = 10000;  // ceiling
      statsRefreshInterval = newInterval;
      break;
    }

    case 0x06: {
      // Active module mask downlink. frame[3] bit0..bit3 = Module 1..4 enable flags.
      uint8_t moduleMask = frame[3];
      (void)moduleMask; // LED kontrolü RX blink göstergesine devredildi
      break;
    }

    case 0xFF:
      textLen = 0;            // Core0'ın metin tamponunu sıfırla
      nxSleepReq = true;      // Core1: temizle + sleep=1
      break;

    default:
      break;
  }
}

// ══════════════════════════════════════════════════════════════════════════════
// CORE 0 — RF dinleme + paket işleme + MQ5/gaz alarmı/siren + watchdog
// radio/SPI'ye SADECE bu çekirdek dokunur. Serial1/DHT yok.
// ══════════════════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

  mutex_init(&textMutex); // Core0↔Core1 metin teslim kilidi

  SPI.setSCK(RF_SCK);
  SPI.setTX(RF_MOSI);
  SPI.setRX(RF_MISO);
  SPI.begin();

  radio.begin();
  radio.setAutoAck(true);
  radio.setRetries(5, 5); // HW retry bütçesi sınırlı: link kopuğunda loop'u kilitlemesin (~7.5ms)
  radio.enableAckPayload();

  delay(50);
  if (radio.isChipConnected()) {
      Serial.println("PICO - nRF Baglantisi: BASARILI");
  } else {
      Serial.println("PICO - nRF Baglantisi: HATA! (Kablolari veya 3.3V gucunu kontrol et)");
  }

  radio.setPALevel(RF24_PA_LOW);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(76);
  radio.openWritingPipe(pipeAddress);
  radio.openReadingPipe(1, pipeAddress);
  radio.startListening();

  analogReadResolution(12); // MQ5 için 12-bit ADC (0..4095)
  pinMode(MQ5PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // İşlemci kilitlenmelerine karşı 8 saniyelik donanımsal watchdog (Core0 besler)
  watchdog_enable(8000, 1);
}

void loop() {
  static unsigned long lastBeat = 0;
  if(millis() - lastBeat > 2000) {
    lastBeat = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  watchdog_update(); // Donanımsal watchdog'u besle (8s içinde reset olmasını engelle)

  // ─── CORE 1'DEN ACİL BUTON SİNYALİ -> RF GÖNDER (radio yalnızca Core0) ───
  while (rp2040.fifo.available()) {
    uint32_t emergencyType = rp2040.fifo.pop();
    if (emergencyType >= 1 && emergencyType <= 3) sendEmergencyFrame((uint8_t)emergencyType);
  }

  // ─── RF ALIM + PAKET İŞLEME ───
  if (radio.available()) {
    radio.read(frame, FRAME_SIZE);

    bool valid = (frame[0] == '<') &&
                 (frame[31] == '>' || frame[31] == '$') &&
                 (calcChecksum(frame) == frame[30]);
    if (valid) {
      hasFirstConnection = true; // Initialize the watchdog lifetime map

      // Reconstruct C#'s 32-bit TX total from the 8-bit rolling counter in frame[29]
      picoRxCount++;
      uint8_t currentTxByte = frame[29];
      uint8_t prevTxByte = lastIncomingTxByte; // snapshot before overwrite for restart detection
      if (picoRxCount == 1) {
        csharpTxCount = currentTxByte;
      } else {
        uint8_t delta = currentTxByte - prevTxByte;
        csharpTxCount += delta;
      }
      lastIncomingTxByte = currentTxByte;

      dispatch();
      lastPacketTime = millis();
      sharedPicoRx = picoRxCount; sharedCsharpTx = csharpTxCount; // Core1 t1 için yayınla
      if (connectionLost) {
        connectionLost = false;
        // Smart session detector: only reset counters if C#'s counter actually went
        // backwards (app restarted from zero). prevTxByte = value seen before this frame.
        if (currentTxByte < prevTxByte) {
          picoRxCount = 1;
          csharpTxCount = currentTxByte;
          lastIncomingTxByte = currentTxByte;
        }
        // Pure RF range drop: leave counters intact — the tracking logic above already
        // folded this frame's delta in correctly.
        nxReconnMsg = true; // Core1 "[SYSTEM RECONNECTED]" satırını basacak
      }
    }
  }

  if (hasFirstConnection && (millis() - lastPacketTime > 5000)) {
    if (!connectionLost) {
      connectionLost = true;
      nxConnLostMsg = true; // Core1: temizle + "[CONNECTION LOST ERROR]" bas
    }
  }

  // ─── NON-BLOCKING MQ5 GAS SENSOR + ALARM (RF) + SİREN (buzzer) — hepsi Core0 ───
  if (millis() - lastMQ5Time > statsRefreshInterval) {
    lastMQ5Time = millis();

    int rawGasValue = analogRead(MQ5PIN);
    if (rawGasValue > 4080) rawGasValue = 4080; // Üst sınırda kırp
    sharedGasValue = rawGasValue;               // Core1 t5 için yayınla

    // ─── GAS THRESHOLD ALARM (raw > 1000 → siren + 0x08 uplink burst) ───
    if (rawGasValue > 1000) {
      gasAlarmActive = true;
      sendGasAlarm(rawGasValue);
    } else {
      if (gasAlarmActive) {
        gasAlarmActive = false;
        digitalWrite(BUZZER_PIN, LOW); // Force silence instantly when clear
      }
    }
  }

  // ─── NON-BLOCKING 150ms AMBULANCE SIREN OSCILLATOR (GP15) ───
  if (gasAlarmActive && (millis() - lastSirenTime > 150)) {
    lastSirenTime = millis();
    sirenState = !sirenState;
    digitalWrite(BUZZER_PIN, sirenState ? HIGH : LOW);
  }
}

// ══════════════════════════════════════════════════════════════════════════════
// CORE 1 — Serial1 (Nextion) + DHT11.  Serial1/dht'ye SADECE bu çekirdek dokunur.
// Core0'dan posta kutusu (nx* bayrakları + textMutex) ve FIFO ile haberleşir.
// ══════════════════════════════════════════════════════════════════════════════
void setup1() {
  Serial1.setTX(NX_TX);
  Serial1.setRX(NX_RX);
  Serial1.begin(9600);

  dht.begin();

  delay(500); // Nextion'ın tam açılması için kısa bekleme
  Serial1.print("dim=100"); nextionEnd();  // arka ışığı garanti aç
  Serial1.print("sleep=0");  nextionEnd();  // olası uyku modundan çık
  Serial1.print("t3.font=3"); nextionEnd();
  Serial1.print("t3.xcen=0"); nextionEnd();
  Serial1.print("t3.ycen=0"); nextionEnd();
  Serial1.print("t6.xcen=0"); nextionEnd();
  Serial1.print("t5.xcen=2"); nextionEnd();
  Serial1.print("t1.font=2"); nextionEnd();
}

void loop1() {
  // ─── 1) CORE0'DAN EKRAN KOMUTLARI (posta kutusu) ───
  if (nxClearReq) {
    nxClearReq = false;
    clearDisplay();
    Serial1.print("sleep=0"); nextionEnd();  // 0xFF ile uyutulmuşsa uyandır
    Serial1.print("dim=100"); nextionEnd();  // dim=0 karartmasını geri al
    Serial1.print("t3.txt=\"\""); nextionEnd();
  }
  if (nxSleepReq) {
    nxSleepReq = false;
    clearDisplay();
    Serial1.print("t3.txt=\"\""); nextionEnd();
    Serial1.print("sleep=1"); nextionEnd();
  }
  if (nxDimReq >= 0) {
    int8_t d = nxDimReq; nxDimReq = -1;
    Serial1.print(d > 0 ? "dim=100" : "dim=0"); nextionEnd();
  }
  if (nxPicReq >= 0) {
    int16_t id = nxPicReq; nxPicReq = -1;
    Serial1.print("p7.pic="); Serial1.print(id); nextionEnd();
  }
  if (nxConnLostMsg) { nxConnLostMsg = false; clearDisplay(); pushTerminalLine("[CONNECTION LOST ERROR]  "); }
  if (nxReconnMsg)   { nxReconnMsg = false;   pushTerminalLine("[SYSTEM RECONNECTED]     "); }

  // ─── 2) CORE0'DAN METİN TESLİMİ -> scroller kuyruğu ───
  if (inboundTextReady) {
    mutex_enter_blocking(&textMutex);
    if (strlen(printQueue) + strlen(inboundText) + 2 < TEXT_BUF) {
      strcat(printQueue, inboundText);
      strcat(printQueue, " "); // Mesajlar birbirine yapışmasın
    }
    inboundTextReady = false;
    mutex_exit(&textMutex);
  }

  // ─── 3) NON-BLOCKING DHT11 (2s) -> t6 + sharedDhtOk ───
  if (millis() - lastDHTTime > 2000) {
    lastDHTTime = millis();
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    sharedDhtOk = !isnan(t);                  // self-test (Core0 0x09) için
    if (!isnan(h) && !isnan(t)) {
      Serial1.print("t6.txt=\"Isi: ");
      Serial1.print((int)t);
      Serial1.print("C  Nem: %");
      Serial1.print((int)h);
      Serial1.print("\"");
      nextionEnd();
    }
  }

  // ─── 4) GAZ + SİNYAL İSTATİSTİKLERİ (Core0 verisinden) -> t5 / t1 ───
  static unsigned long lastStatsTime = 0;
  if (millis() - lastStatsTime > statsRefreshInterval) {
    lastStatsTime = millis();
    Serial1.print("t5.txt=\"Gaz: ");
    Serial1.print(sharedGasValue);
    Serial1.print(" ppm\"");
    nextionEnd();

    Serial1.print("t1.txt=\"Sinyal: ");
    Serial1.print(sharedCsharpTx);
    Serial1.print(" / ");
    Serial1.print(sharedPicoRx);
    Serial1.print("\"");
    nextionEnd();
  }

  // ─── 5) NON-BLOCKING TEXT SCROLLER (1 SN ARALIKLI) ───
  if (strlen(printQueue) > 0 && millis() - lastScrollTime > 1000) {
    lastScrollTime = millis();
    int chunkLen = 32;
    char chunk[33];
    int len = strlen(printQueue);
    int n = (len > chunkLen) ? chunkLen : len;

    strncpy(chunk, printQueue, n);
    chunk[n] = '\0';
    pushTerminalLine(chunk);

    memmove(printQueue, printQueue + n, len - n + 1);
  }

  // ─── 6) NEXTION DOKUNMATİK (ACİL BUTON) PARSER -> Core0'a FIFO ile bildir ───
  static byte nexBuf[7];
  static byte nexIdx = 0;
  while (Serial1.available() > 0) {
    byte c = Serial1.read();
    if (nexIdx == 0 && c != 0x65) continue; // Sync on touch event header
    nexBuf[nexIdx++] = c;
    if (nexIdx == 7) {
      // Map Nextion CompID -> emergency type payload (Saglik=1, Kurtarma=2, Erzak=3)
      uint8_t emergencyType = 0;
      switch (nexBuf[2]) {
        case 0x11: emergencyType = 1; break; // CompID 17 → Saglik
        case 0x12: emergencyType = 2; break; // CompID 18 → Kurtarma
        case 0x13: emergencyType = 3; break; // CompID 19 → Erzak
        default:   emergencyType = 0; break; // Unknown component → ignore
      }
      // O1: Pico tarafı debounce (C# zaten 2sn debounce'lu). Radio'ya dokunmuyoruz;
      // sadece Core0'a FIFO ile bildiriyoruz, RF gönderimi Core0 yapar.
      static unsigned long lastEmergencySend = 0;
      if (emergencyType != 0 && nexBuf[0] == 0x65 && nexBuf[3] == 0x01 &&
          nexBuf[4] == 0xFF && nexBuf[5] == 0xFF && nexBuf[6] == 0xFF &&
          (millis() - lastEmergencySend > 500)) {
        lastEmergencySend = millis();
        rp2040.fifo.push_nb(emergencyType); // Core0 RF gönderecek
      }
      nexIdx = 0; // Reset Nextion parsing buffer
    }
  }
}