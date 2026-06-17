#include <SPI.h>
#include <RF24.h>
#include <DHT.h>
#include <hardware/watchdog.h>

#define DHTPIN  22
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);
unsigned long lastDHTTime = 0;

#define MQ5PIN       26   // GP26 / ADC0 (CRITICAL: MQ5 output is 5V. Use a 10k/20k voltage divider to scale down to 3.3V max for RP2040!)
unsigned long lastMQ5Time = 0;

// ─── RUNTIME-ADJUSTABLE TELEMETRY REFRESH RATE (set via WPF cmd 0x05) ───
unsigned long statsRefreshInterval = 1000; // ms, default 1s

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

uint8_t calcChecksum(const uint8_t* f) {
  uint8_t c = 0;
  for (uint8_t i = 1; i <= 29; i++) c ^= f[i];
  return c;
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

// Terminal belleğini (4 satır + scroller kuyruğu + paket tamponu) tamamen sıfırla.
// CLEAR/INTERRUPT/CONNECTION-LOST sonrası eski metnin ekrana geri sızmasını engeller.
void clearTerminalBuffers() {
  for (uint8_t i = 0; i < 4; i++) displayLines[i][0] = '\0';
  printQueue[0] = '\0';
  textLen = 0;
}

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

      // ACK tabanlı güvenilir gönderim: en fazla 3 deneme
      radio.stopListening();
      bool success = false;
      for (int i = 0; i < 3; i++) {
        if (radio.write(reply, sizeof(reply))) {
          success = true;
          break;
        }
        delay(1);
      }
      if (!success) radio.flush_tx();
      radio.txStandBy(); // Drain TX FIFO over the air before flipping CE for RX
      radio.startListening();
      break;
    }

    case 0x09: {
      // Deep self-test: gerçek sensör okumaları ile DHT11 ve MQ5 sağlığını doğrula
      uint8_t reply[32];
      memset(reply, 0, sizeof(reply));
      reply[0] = '<';
      reply[1] = 0x09;                              // Self-test response command

      float t = dht.readTemperature();
      reply[2] = isnan(t) ? 0x00 : 0x01;           // DHT durumu

      int gas = analogRead(MQ5PIN);
      reply[3] = (gas >= 50 && gas <= 4080) ? 0x01 : 0x00; // MQ5 durumu (kopuk/kısa devre tespiti)

      uint8_t cs = 0;
      for (uint8_t i = 1; i <= 29; i++) cs ^= reply[i];
      reply[30] = cs;
      reply[31] = '$';

      radio.stopListening();
      bool success = false;
      for (int i = 0; i < 3; i++) {
        if (radio.write(reply, sizeof(reply))) {
          success = true;
          break;
        }
        delay(1);
      }
      if (!success) radio.flush_tx();
      radio.txStandBy();
      radio.startListening();
      break;
    }

    case 0x01:
      if (frame[2] == 0) {
        textLen = 0; // Guard against multi-packet frame drops corrupting buffer index
      }
      appendText();
      if (frame[31] == '$') {
        textBuf[textLen] = '\0';
        Serial.println(textBuf);
        if (strlen(printQueue) + strlen(textBuf) + 2 < TEXT_BUF) {
            strcat(printQueue, textBuf);
            strcat(printQueue, " "); // Mesajlar birbirine yapışmasın
        }
        textLen = 0;
      }
      break;

    case 0x02: {
      uint8_t picId = frame[3];
      if (picId >= 7 && picId <= 20) {
        Serial1.print("p7.pic=");
        Serial1.print(picId);
        nextionEnd();
      }
      break;
    }

    case 0x03:
      clearTerminalBuffers(); // K1: bellek temizlenmezse scroller eski metni geri basar
      Serial1.print("t3.txt=\"\"");
      nextionEnd();
      break;

    case 0x04:
      Serial1.print(frame[3] ? "dim=100" : "dim=0");
      nextionEnd();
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
      clearTerminalBuffers(); // K1: interrupt sonrası kuyrukta kalan metin geri sızmasın
      Serial1.print("t3.txt=\"\"");
      nextionEnd();
      Serial1.print("sleep=1");
      nextionEnd();
      break;

    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial1.setTX(NX_TX);
  Serial1.setRX(NX_RX);
  Serial1.begin(9600);

  SPI.setSCK(RF_SCK);
  SPI.setTX(RF_MOSI);
  SPI.setRX(RF_MISO);
  SPI.begin();

  radio.begin();
  radio.setAutoAck(true);
  radio.setRetries(5, 5); // HW retry bütçesi sınırlı: link kopuğunda loop'u kilitlemesin (~7.5ms)
  radio.enableAckPayload();

  delay(2000); // USB Seri portun ekrana yansıması için 2 saniye bekleme süresi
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

  delay(500); // Short delay to allow Nextion to boot up completely
  Serial1.print("t3.font=3");
  nextionEnd();
  Serial1.print("t3.xcen=0");
  nextionEnd();
  Serial1.print("t3.ycen=0");
  nextionEnd();
  Serial1.print("t6.xcen=0");
  nextionEnd();
  Serial1.print("t5.xcen=2");
  nextionEnd();
  Serial1.print("t1.font=2");
  nextionEnd();

  dht.begin();
  analogReadResolution(12); // MQ5 için 12-bit ADC (0..4095)
  pinMode(MQ5PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // İşlemci kilitlenmelerine karşı 8 saniyelik donanımsal watchdog
  watchdog_enable(8000, 1);
}

void loop() {
  static unsigned long lastBeat = 0;
  if(millis() - lastBeat > 2000) {
    lastBeat = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  watchdog_update(); // Donanımsal watchdog'u besle (8s içinde reset olmasını engelle)

  // ─── NON-BLOCKING NEXTION EMERGENCY BUTTON PARSER (ID 17) ───
  static byte nexBuf[7];
  static byte nexIdx = 0;
  while (Serial1.available() > 0) {
    byte c = Serial1.read();
    if (nexIdx == 0 && c != 0x65) continue; // Sync on touch event header
    nexBuf[nexIdx++] = c;
    if (nexIdx == 7) {
      // Verify: Header=0x65, Pressed=0x01, terminator triple-0xFF.
      // Map Nextion CompID -> emergency type payload (Saglik=0x01, Kurtarma=0x02, Erzak=0x03)
      uint8_t emergencyType = 0;
      switch (nexBuf[2]) {
        case 0x11: emergencyType = 0x01; break; // CompID 17 → Saglik
        case 0x12: emergencyType = 0x02; break; // CompID 18 → Kurtarma
        case 0x13: emergencyType = 0x03; break; // CompID 19 → Erzak
        default:   emergencyType = 0;    break; // Unknown component → ignore
      }
      // O1: Pico tarafı debounce — jüri saniyede 10 kez bassa bile her olay 22ms'lik
      // bloklayan RF yazımı tetiklemesin; loop'u tıkamasın (C# zaten 2sn debounce'lu).
      static unsigned long lastEmergencySend = 0;
      if (emergencyType != 0 && nexBuf[0] == 0x65 && nexBuf[3] == 0x01 &&
          nexBuf[4] == 0xFF && nexBuf[5] == 0xFF && nexBuf[6] == 0xFF &&
          (millis() - lastEmergencySend > 500)) {
        lastEmergencySend = millis();
        // Construct protocol-compliant 32-byte Emergency RF Frame to WPF
        // Command 0x07 (disambiguated from C# downlink 0x06 module-mask)
        uint8_t txFrame[32];
        memset(txFrame, 0, sizeof(txFrame));
        txFrame[0] = '<';            // Protocol header
        txFrame[1] = 0x07;           // Command Code: Emergency Alert (uplink)
        txFrame[2] = 0;              // Sequence
        txFrame[3] = emergencyType;  // Payload: which emergency button was pressed
        uint8_t cs = 0;
        for (uint8_t i = 1; i <= 29; i++) cs ^= txFrame[i];
        txFrame[30] = cs;      // XOR checksum
        txFrame[31] = '$';     // Footer

        // ACK tabanlı güvenilir gönderim: en fazla 3 deneme
        radio.stopListening();
        bool success = false;
        for (int i = 0; i < 3; i++) {
          if (radio.write(txFrame, sizeof(txFrame))) {
            success = true;
            break;
          }
          delay(1);
        }
        if (!success) radio.flush_tx();
        radio.txStandBy(); // Drain TX FIFO over the air before flipping CE for RX
        radio.startListening();
      }
      nexIdx = 0; // Reset Nextion parsing buffer
    }
  }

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
        pushTerminalLine("[SYSTEM RECONNECTED]     ");
      }
    }
  }

  if (hasFirstConnection && (millis() - lastPacketTime > 5000)) {
    if (!connectionLost) {
      connectionLost = true;
      clearTerminalBuffers(); // K1: kopma anında yarım metin/kuyruk temizlensin, mesaj net kalsın
      pushTerminalLine("[CONNECTION LOST ERROR]  ");
    }
  }

  // ─── NON-BLOCKING DHT11 TELEMETRY (2s INTERVAL → NEXTION t6) ───
  if (millis() - lastDHTTime > 2000) {
    lastDHTTime = millis();
    float h = dht.readHumidity();
    float t = dht.readTemperature();

    if (!isnan(h) && !isnan(t)) {
      Serial1.print("t6.txt=\"Isi: ");
      Serial1.print((int)t);
      Serial1.print("C  Nem: %");
      Serial1.print((int)h);
      Serial1.print("\"");
      nextionEnd();
    }
  }

  // ─── NON-BLOCKING MQ5 GAS SENSOR TELEMETRY (1s INTERVAL -> NEXTION t5) ───
  if (millis() - lastMQ5Time > statsRefreshInterval) {
    lastMQ5Time = millis();

    int rawGasValue = analogRead(MQ5PIN);
    if (rawGasValue > 4080) rawGasValue = 4080; // Üst sınırda kırp

    // ─── GAS THRESHOLD ALARM (raw > 1000 → siren + 0x08 uplink burst) ───
    if (rawGasValue > 1000) {
      gasAlarmActive = true;

      uint8_t alarmFrame[32];
      memset(alarmFrame, 0, sizeof(alarmFrame));
      alarmFrame[0] = '<';
      alarmFrame[1] = 0x08; // Gas Alarm Command Code
      alarmFrame[3] = (rawGasValue >> 8) & 0xFF;
      alarmFrame[4] = rawGasValue & 0xFF;

      uint8_t cs = 0;
      for (uint8_t i = 1; i <= 29; i++) cs ^= alarmFrame[i];
      alarmFrame[30] = cs;
      alarmFrame[31] = '$';

      radio.stopListening();
      bool success = false;
      for (int i = 0; i < 3; i++) {
        if (radio.write(alarmFrame, sizeof(alarmFrame))) {
          success = true;
          break;
        }
        delay(1);
      }
      if (!success) radio.flush_tx();
      radio.txStandBy();
      radio.startListening();
    } else {
      if (gasAlarmActive) {
        gasAlarmActive = false;
        digitalWrite(BUZZER_PIN, LOW); // Force silence instantly when clear
      }
    }

    // Format message layout: "Gaz: [Value] ppm"
    Serial1.print("t5.txt=\"Gaz: ");
    Serial1.print(rawGasValue);
    Serial1.print(" ppm\"");
    nextionEnd();

    // ─── PDR / SIGNAL STATS REFRESH (Nextion t1) ───
    Serial1.print("t1.txt=\"Sinyal: ");
    Serial1.print(csharpTxCount);
    Serial1.print(" / ");
    Serial1.print(picoRxCount);
    Serial1.print("\"");
    nextionEnd();
  }

  // ─── NON-BLOCKING 150ms AMBULANCE SIREN OSCILLATOR (GP15) ───
  if (gasAlarmActive && (millis() - lastSirenTime > 150)) {
    lastSirenTime = millis();
    sirenState = !sirenState;
    digitalWrite(BUZZER_PIN, sirenState ? HIGH : LOW);
  }

  // ─── NON-BLOCKING TEXT SCROLLER (1 SN ARALIKLI) ───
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
}