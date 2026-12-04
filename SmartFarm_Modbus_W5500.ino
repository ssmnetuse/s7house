/*
  Smart Farm (Keyestudio ESP32 Plus + W5500-Ethernet-Modul) als Modbus-TCP-Server für Siemens S7-1200
  Bibliotheken (Library Manager):
    - "modbus-esp8266" von emelianov (ModbusEthernet.h)
    - "Ethernet" von Arduino (W5500-Treiber)
    - "DHT sensor library" (Adafruit) + "Adafruit Unified Sensor"
    - "ESP32Servo"
  Board: ESP32 Dev Module

  Holding-Register (Modbus-Adresse 0-basiert  ->  S7 MB_DATA_ADDR = 40001 + Offset)
  --- ESP -> SPS (SPS liest 10 Register ab 40001) ---
   0  Temperatur   (°C x10)
   1  Luftfeuchte  (% x10)
   2  Bodenfeuchte (Rohwert 0..4095)
   3  Licht        (Rohwert 0..4095)
   4  Wasserstand  (Rohwert 0..4095)
   5  Steam/Gas    (Rohwert 0..4095)
   6  Abstand      (cm)
   7  PIR          (0/1)
   8  Taster       (0/1)
   9  Heartbeat ESP (zählt hoch)
  --- SPS -> ESP (SPS schreibt 6 Register ab 40011) ---
  10  LED      (0/1)
  11  Lüfter   (0/1)
  12  Pumpe    (0/1)
  13  Buzzer   (0/1)
  14  Servo    (Winkel 0..180)
  15  Heartbeat SPS (SPS zählt hoch; bleibt er >10 s stehen -> Pumpe/Lüfter aus)
*/

#include <SPI.h>
#include <esp_system.h>
#include <Ethernet.h>
#include <ModbusEthernet.h>
#include <DHT.h>
#include <ESP32Servo.h>

// ---------- Netzwerk (Kabel, W5500) ----------
byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x50 };   // beliebig, nur im Netz eindeutig
IPAddress local_ip(192, 168, 200, 200);   // feste IP im Lab-Netz 192.168.200.x
IPAddress dns_ip(192, 168, 200, 1);
IPAddress gateway(192, 168, 200, 1);
IPAddress subnet(255, 255, 255, 0);

// ---------- SPI-Pins des W5500-Moduls: HIER EINTRAGEN (ESP-Pin-Nummer) ----------
// Nicht doppelt belegen! Im Kit schon benutzt: 5,12,13,16,17,18,19,23,25,26,27,32,33,34,35
#define ETH_SCK   18
#define ETH_MISO  19
#define ETH_MOSI  23
#define ETH_CS     5
#define ETH_RST   -1   // RST des Moduls hängt am Reset des ESP32, hier nicht noetig
// INT des Moduls liegt an IO4 (wird nicht benutzt)

// ---------- Pins laut Verdrahtungsliste im PDF ----------
#define PIN_FAN_NEG 12   // IN-  (Luefter jetzt an IO12/IO13)
#define PIN_FAN_POS 13   // IN+
#define PIN_PIR     -1   // war IO23 -> jetzt vom W5500 belegt
#define PIN_BTN     -1   // war IO5 -> jetzt vom W5500 belegt
#define PIN_TRIG    -1   // war IO12 -> jetzt Luefter, Ultraschall abgeschaltet
#define PIN_ECHO    -1   // war IO13 -> jetzt Luefter
#define PIN_DHT     17
#define PIN_STEAM   35
#define PIN_LIGHT   34
#define PIN_SERVO   26
#define PIN_BUZZER  16
#define PIN_LED     27
#define PIN_WATER   33
#define PIN_SOIL    32
#define PIN_PUMP    25

// ---------- Register ----------
enum {
  R_TEMP = 0, R_HUM, R_SOIL, R_LIGHT, R_WATER, R_STEAM, R_DIST, R_PIR, R_BTN, R_BEAT,
  R_LED = 10, R_FAN, R_PUMP, R_BUZ, R_SERVO, R_PLC_BEAT,
  R_COUNT
};


// Wrapper: Pins mit -1 werden ignoriert (abgeschaltete Bauteile)
inline void pm(int pin, uint8_t mode) { if (pin >= 0) ::pinMode(pin, mode); }
inline void dw(int pin, uint8_t val)  { if (pin >= 0) ::digitalWrite(pin, val); }
inline int  dr(int pin)               { return pin >= 0 ? ::digitalRead(pin) : 0; }


// ---------- Buzzer ----------
// Ruhezustand: normaler Ausgang auf LOW (wie in der Version ohne Dauerton).
// Nur solange Register 13 = 1 ist, wird fuer den Ton kurz die PWM auf den Pin gelegt.
#define BUZZER_FREQ 2000
#define BUZZER_CH   12   // eigener PWM-Kanal, damit der Servo nicht stoert
static void buzzerPinIdle() {
  pm(PIN_BUZZER, OUTPUT);
  dw(PIN_BUZZER, LOW);
}
void buzzerInit() {
  if (PIN_BUZZER < 0) return;
  buzzerPinIdle();
}
void buzzerSet(bool on) {
  if (PIN_BUZZER < 0) return;
  static int last = -1;
  if ((int)on == last) return;
  last = on;
  if (on) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_BUZZER, BUZZER_FREQ, 8);
    ledcWriteTone(PIN_BUZZER, BUZZER_FREQ);
#else
    ledcSetup(BUZZER_CH, BUZZER_FREQ, 8);
    ledcAttachPin(PIN_BUZZER, BUZZER_CH);
    ledcWriteTone(BUZZER_CH, BUZZER_FREQ);
#endif
  } else {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWriteTone(PIN_BUZZER, 0);
    ledcDetach(PIN_BUZZER);
#else
    ledcWriteTone(BUZZER_CH, 0);
    ledcDetachPin(PIN_BUZZER);
#endif
    buzzerPinIdle();
  }
}

ModbusEthernet mb;
DHT dht(PIN_DHT, DHT11);
Servo servo;

uint16_t lastPlcBeat = 0;
unsigned long lastPlcChange = 0;
unsigned long tSensor = 0, tDht = 0;
float temp = 0, hum = 0;

long readDistanceCm() {
  if (PIN_TRIG < 0 || PIN_ECHO < 0) return 0;   // Ultraschall abgeschaltet
  dw(PIN_TRIG, LOW);  delayMicroseconds(2);
  dw(PIN_TRIG, HIGH); delayMicroseconds(10);
  dw(PIN_TRIG, LOW);
  long us = pulseIn(PIN_ECHO, HIGH, 25000);   // Timeout 25 ms
  return us == 0 ? 0 : us / 58;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.printf("\nReset-Grund: %d (1=Einschalten, 3=Software, 4=Absturz, 5/6/7=Watchdog, 9=Unterspannung/Brownout)\n",
                (int)esp_reset_reason());

  pm(PIN_FAN_NEG, OUTPUT); pm(PIN_FAN_POS, OUTPUT);
  pm(PIN_PUMP, OUTPUT);    pm(PIN_LED, OUTPUT);
  pm(PIN_TRIG, OUTPUT);
  pm(PIN_ECHO, INPUT);     pm(PIN_PIR, INPUT);
  pm(PIN_BTN, INPUT);
  dw(PIN_FAN_NEG, LOW); dw(PIN_FAN_POS, LOW);
  dw(PIN_PUMP, LOW);

  buzzerInit();
  dht.begin();
  servo.attach(PIN_SERVO);
  servo.write(180);                 // Tür zu (laut Anleitung 180° = Ausgangsstellung)

  if (ETH_SCK < 0 || ETH_MISO < 0 || ETH_MOSI < 0 || ETH_CS < 0) {
    Serial.println("FEHLER: SPI-Pins des W5500 oben im Code eintragen!");
    while (true) delay(1000);
  }
  if (ETH_RST >= 0) {                       // Hardware-Reset des Moduls
    pm(ETH_RST, OUTPUT);
    dw(ETH_RST, LOW);  delay(50);
    dw(ETH_RST, HIGH); delay(200);
  }
  SPI.begin(ETH_SCK, ETH_MISO, ETH_MOSI, ETH_CS);
  Ethernet.init(ETH_CS);
  Ethernet.begin(mac, local_ip, dns_ip, gateway, subnet);
  delay(500);
  if (Ethernet.hardwareStatus() == EthernetNoHardware) Serial.println("W5500 nicht gefunden - Verdrahtung/Pins pruefen");
  if (Ethernet.linkStatus() == LinkOFF)                Serial.println("Kein Link - Kabel/Switch pruefen");
  Serial.print("IP: "); Serial.println(Ethernet.localIP());

  mb.server();                      // Modbus TCP, Port 502
  for (int i = 0; i < R_COUNT; i++) mb.addHreg(i, 0);
  mb.Hreg(R_SERVO, 180);
  lastPlcChange = millis();
}

void loop() {
  mb.task();

  // --- Ethernet ueberwachen, bei Ausfall neu starten ---
  static unsigned long tLink = 0, linkDownSince = 0;
  if (millis() - tLink > 2000) {
    tLink = millis();
    bool hwOk   = Ethernet.hardwareStatus() != EthernetNoHardware;
    bool linkUp = Ethernet.linkStatus() != LinkOFF;
    Serial.printf("t=%lus link=%d hb=%u | LED=%u FAN=%u PUMP=%u BUZ=%u SERVO=%u PLC_HB=%u\n", millis() / 1000, linkUp, (unsigned)mb.Hreg(R_BEAT), (unsigned)mb.Hreg(R_LED), (unsigned)mb.Hreg(R_FAN), (unsigned)mb.Hreg(R_PUMP), (unsigned)mb.Hreg(R_BUZ), (unsigned)mb.Hreg(R_SERVO), (unsigned)mb.Hreg(R_PLC_BEAT));    if (!hwOk) {
      Serial.println("W5500 antwortet nicht mehr -> Neustart");
      delay(100); ESP.restart();
    }
    if (!linkUp) {
      if (!linkDownSince) linkDownSince = millis();
      else if (millis() - linkDownSince > 30000) {
        Serial.println("Link seit 30 s weg -> Neustart");
        delay(100); ESP.restart();
      }
    } else linkDownSince = 0;
  }

  // --- Sensoren lesen und in Register schreiben ---
  if (millis() - tDht > 2000) {            // DHT11 max. alle 2 s
    tDht = millis();
    float t = dht.readTemperature(), h = dht.readHumidity();
    if (!isnan(t)) temp = t;
    if (!isnan(h)) hum = h;
  }
  if (millis() - tSensor > 200) {
    tSensor = millis();
    mb.Hreg(R_TEMP,  (uint16_t)(temp * 10));
    mb.Hreg(R_HUM,   (uint16_t)(hum * 10));
    mb.Hreg(R_SOIL,  analogRead(PIN_SOIL));
    mb.Hreg(R_LIGHT, analogRead(PIN_LIGHT));
    mb.Hreg(R_WATER, analogRead(PIN_WATER));
    mb.Hreg(R_STEAM, analogRead(PIN_STEAM));
    mb.Hreg(R_DIST,  (uint16_t)readDistanceCm());
    mb.Hreg(R_PIR,   dr(PIN_PIR));
    mb.Hreg(R_BTN,   dr(PIN_BTN));
    mb.Hreg(R_BEAT,  mb.Hreg(R_BEAT) + 1);
  }

  // --- SPS-Heartbeat überwachen (Fail-Safe) ---
  uint16_t beat = mb.Hreg(R_PLC_BEAT);
  if (beat != lastPlcBeat) { lastPlcBeat = beat; lastPlcChange = millis(); }
  bool plcAlive = (millis() - lastPlcChange) < 10000;
  
 // --- Modbus-Haenger beheben: 20 s kein SPS-Heartbeat -> Neustart ---
  if (millis() - lastPlcChange > 60000) {
    Serial.println("20 s kein SPS-Heartbeat -> Neustart");
    delay(100); ESP.restart();
  }
  // --- Befehle der SPS ausführen ---
  dw(PIN_LED,    mb.Hreg(R_LED) ? HIGH : LOW);
  buzzerSet(mb.Hreg(R_BUZ) != 0);                 // Ton an/aus

  bool fanOn  = plcAlive && mb.Hreg(R_FAN);
  bool pumpOn = plcAlive && mb.Hreg(R_PUMP);
  dw(PIN_FAN_POS, fanOn ? HIGH : LOW);           // Polarität ggf. tauschen (Kap. 7.3 im PDF)
  dw(PIN_FAN_NEG, LOW);
  dw(PIN_PUMP, pumpOn ? HIGH : LOW);             // Relais-Logik ggf. invertieren

  static uint16_t lastServo = 999;
  uint16_t ang = constrain(mb.Hreg(R_SERVO), 0, 180);
  if (ang != lastServo) { servo.write(ang); lastServo = ang; }
}
