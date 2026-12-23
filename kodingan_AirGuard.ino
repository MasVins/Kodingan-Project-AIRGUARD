// Monitor DHT11 + MQ-2 + Sharp GP2Y1010AU0F dengan OLED I2C (SSD1306 128x64)
// + Indikator kualitas udara (LED hijau/kuning/merah) + Buzzer
//          Sekarang ada di akun kedua 
// Wiring:
//   DHT11  : DATA -> D3, VCC -> 5V, GND -> GND
//   MQ-2   : AOUT -> A0, DOUT -> D2, VCC -> 5V, GND -> GND

//   Sharp GP2Y1010AU0F:
//            Pin 1 (V-LED)  -> 5V lewat resistor 150 ohm, + kapasitor 220uF ke GND
//            Pin 2 (LED-GND)-> GND
//            Pin 3 (LED)    -> D4   (BARU, sebelumnya D7 bentrok dengan LED kuning)
//            Pin 4 (S-GND)  -> GND
//            Pin 5 (Vo)     -> A1   (BARU, sebelumnya A0 bentrok dengan MQ-2)
//            Pin 6 (Vcc)    -> 5V

//   LED H  : hijau  -> D6 (+ resistor 220 ohm) -> GND
//   LED K  : kuning -> D7 (+ resistor 220 ohm) -> GND
//   LED M  : merah  -> D8 (+ resistor 220 ohm) -> GND
//   Buzzer : (+) -> D9, (-) -> GND
//   OLED   : SDA -> A4, SCL -> A5, VCC -> 5V/3.3V, GND -> GND
//
// Kondisi MQ-2 (nilai analog):
//   0   - 299 : BAIK
//   300 - 599 : WASPADA
//   600 ke atas: BAHAYA
//
// Kondisi debu Sharp GP2Y (nilai hasil perhitungan):
//   0    - 2000 : BAIK
//   2001 - 5000 : WASPADA
//   5001 - 9000 : BAHAYA (di atas 9000 juga dianggap BAHAYA)
//
// LED & buzzer mengikuti kondisi TERBURUK dari MQ-2 dan sensor debu:
//   BAIK -> LED hijau | WASPADA -> LED kuning | BAHAYA -> LED merah + buzzer

#include <DHT.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---- Konfigurasi DHT ----
#define DHTPIN  3
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

// ---- Konfigurasi MQ-2 ----
const int PIN_AOUT = A0;
const int PIN_DOUT = 2;

// ---- Konfigurasi Sharp GP2Y ----
const int PIN_DEBU_LED = 4;      // LED infrared sensor debu
const int PIN_DEBU_VO  = A1;     // output analog sensor debu

// ---- Konfigurasi LED & Buzzer ----
const int PIN_LED_HIJAU  = 6;
const int PIN_LED_KUNING = 7;
const int PIN_LED_MERAH  = 8;
const int PIN_BUZZER     = 9;

// ---- Ambang batas MQ-2 ----
const int BATAS_KUNING = 390;    // >= 300 -> waspada
const int BATAS_MERAH  = 450;    // >= 600 -> bahaya

// ---- Ambang batas debu Sharp GP2Y ----
const float BATAS_DEBU_KUNING = 2000.0;   // > 2000 -> waspada (2001 - 5000)
const float BATAS_DEBU_MERAH  = 5000.0;   // > 5000 -> bahaya  (5001 - 9000)

// ---- Konfigurasi bunyi buzzer ----
const int FREKUENSI_BUZZER = 2000;                // Hz
const unsigned long INTERVAL_BEEP = 100;          // ms, makin kecil makin cepat
unsigned long waktuBeep = 0;
bool buzzerNyala = false;

// ---- Konfigurasi OLED ----
#define LEBAR_OLED  128
#define TINGGI_OLED 64
#define ALAMAT_OLED 0x3C         // jika layar kosong, coba 0x3D
Adafruit_SSD1306 oled(LEBAR_OLED, TINGGI_OLED, &Wire, -1);

// ---- Pewaktuan (tanpa delay agar semua sensor tetap responsif) ----
const unsigned long INTERVAL_DHT  = 2000;  // DHT maksimal dibaca tiap 2 detik
const unsigned long INTERVAL_MQ   = 500;
const unsigned long INTERVAL_DEBU = 500;
unsigned long waktuDHT  = 0;
unsigned long waktuMQ   = 0;
unsigned long waktuDebu = 0;

// ---- Status kualitas udara ----
// Urutan penting: BAIK < WASPADA < BAHAYA (dipakai untuk mencari yang terburuk)
enum KondisiUdara { BAIK, WASPADA, BAHAYA };
KondisiUdara kondisiGas  = BAIK;
KondisiUdara kondisiDebu = BAIK;
KondisiUdara kondisi     = BAIK;   // kondisi gabungan (terburuk)

// ---- Data terakhir ----
float suhu = NAN;
float kelembaban = NAN;
bool dhtError = false;
int nilaiAnalog = 0;
int statusDigital = 0;
int rawDebu = 0;
float teganganDebu = 0;
float kadarDebu = 0;

// Menentukan kondisi udara dari nilai analog MQ-2
KondisiUdara tentukanKondisiGas(int nilai) {
  if (nilai >= BATAS_MERAH)  return BAHAYA;
  if (nilai >= BATAS_KUNING) return WASPADA;
  return BAIK;
}

// Menentukan kondisi udara dari kadar debu
KondisiUdara tentukanKondisiDebu(float nilai) {
  if (nilai > BATAS_DEBU_MERAH)  return BAHAYA;
  if (nilai > BATAS_DEBU_KUNING) return WASPADA;
  return BAIK;
}

// Menggabungkan kondisi MQ-2 dan debu -> ambil yang terburuk, lalu atur LED
void perbaruiKondisi() {
  kondisi = (kondisiGas > kondisiDebu) ? kondisiGas : kondisiDebu;
  aturLED(kondisi);
}

// Mengatur LED sesuai kondisi (hanya satu LED menyala)
void aturLED(KondisiUdara k) {
  digitalWrite(PIN_LED_HIJAU,  k == BAIK    ? HIGH : LOW);
  digitalWrite(PIN_LED_KUNING, k == WASPADA ? HIGH : LOW);
  digitalWrite(PIN_LED_MERAH,  k == BAHAYA  ? HIGH : LOW);
}

// Buzzer berbunyi cepat (on/off bergantian) saat BAHAYA, tanpa delay()
void aturBuzzer(unsigned long sekarang) {
  if (kondisi == BAHAYA) {
    if (sekarang - waktuBeep >= INTERVAL_BEEP) {
      waktuBeep = sekarang;
      buzzerNyala = !buzzerNyala;
      if (buzzerNyala) {
        tone(PIN_BUZZER, FREKUENSI_BUZZER);
      } else {
        noTone(PIN_BUZZER);
      }
    }
  } else if (buzzerNyala) {
    buzzerNyala = false;
    noTone(PIN_BUZZER);
  }
}

// Membaca sensor debu Sharp GP2Y (satu kali pulsa pengukuran)
void bacaSensorDebu() {
  digitalWrite(PIN_DEBU_LED, LOW);     // LED infrared ON
  delayMicroseconds(280);

  rawDebu = analogRead(PIN_DEBU_VO);

  delayMicroseconds(40);
  digitalWrite(PIN_DEBU_LED, HIGH);    // LED infrared OFF

  teganganDebu = rawDebu * (5.0 / 1024.0);
  kadarDebu = (teganganDebu - 0.9) * 1000.0 / 0.5;

  if (kadarDebu < 0) {
    kadarDebu = 0;
  }
}

void tampilkanOLED() {
  oled.clearDisplay();
  oled.setTextSize(1);

  // Judul
  oled.setCursor(0, 0);
  oled.print(F("MONITOR SENSOR"));
  oled.drawLine(0, 9, LEBAR_OLED - 1, 9, SSD1306_WHITE);

  // --- DHT ---
  oled.setCursor(0, 12);
  oled.print(F("Suhu: "));
  if (isnan(suhu)) {
    oled.print(dhtError ? F("Error") : F("--"));
  } else {
    oled.print(suhu, 1);
    oled.write(248);             // simbol derajat
    oled.print(F("C"));
  }

  oled.setCursor(0, 21);
  oled.print(F("Lembab: "));
  if (isnan(kelembaban)) {
    oled.print(dhtError ? F("Error") : F("--"));
  } else {
    oled.print(kelembaban, 0);
    oled.print(F("%"));
  }

  // --- MQ-2 ---
  oled.setCursor(0, 30);
  oled.print(F("Kadar Gas :"));
  oled.print(nilaiAnalog);
  

  // --- Sharp GP2Y ---
  oled.setCursor(0, 39);
  oled.print(F("Debu: "));
  oled.print(kadarDebu, 0);
  oled.print(F(" ug/m3"));

  oled.drawLine(0, 49, LEBAR_OLED - 1, 49, SSD1306_WHITE);

  // --- Status gabungan ---
  oled.setCursor(0, 54);
  switch (kondisi) {
    case BAIK:
      oled.print(F("Udara: BAIK"));
      break;
    case WASPADA:
      oled.print(F("Udara: WASPADA"));
      break;
    case BAHAYA:
      if (kondisiGas == BAHAYA && kondisiDebu == BAHAYA) {
        oled.print(F("! BAHAYA GAS+DEBU !"));
      } else if (kondisiGas == BAHAYA) {
        oled.print(F("! BAHAYA GAS !"));
      } else {
        oled.print(F("! BAHAYA DEBU !"));
      }
      break;
  }

  oled.display();
}

void setup() {
  Serial.begin(9600);
  pinMode(PIN_DOUT, INPUT);
  pinMode(PIN_DEBU_LED, OUTPUT);
  pinMode(PIN_DEBU_VO, INPUT);
  pinMode(PIN_LED_HIJAU, OUTPUT);
  pinMode(PIN_LED_KUNING, OUTPUT);
  pinMode(PIN_LED_MERAH, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  digitalWrite(PIN_DEBU_LED, HIGH);   // LED infrared sensor debu OFF

  // Tes singkat: semua LED menyala sebentar saat start
  digitalWrite(PIN_LED_HIJAU, HIGH);
  digitalWrite(PIN_LED_KUNING, HIGH);
  digitalWrite(PIN_LED_MERAH, HIGH);

  dht.begin();

  if (!oled.begin(SSD1306_SWITCHCAPVCC, ALAMAT_OLED)) {
    Serial.println(F("OLED tidak ditemukan! Cek kabel/alamat I2C."));
    while (true);
  }

  oled.cp437(true);              // agar simbol derajat tampil benar
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(10, 15);
  oled.println(F("DHT + MQ-2 + DEBU"));
  oled.setCursor(10, 35);
  oled.println(F("Memulai..."));
  oled.display();
  delay(1500);

  aturLED(BAIK);                 // matikan tes LED, mulai dari kondisi baik

  Serial.println(F("=== Monitor DHT + MQ-2 + Debu ==="));
}

void loop() {
  unsigned long sekarang = millis();
  bool perluUpdate = false;

  // ---- Baca DHT tiap 2 detik ----
  if (sekarang - waktuDHT >= INTERVAL_DHT) {
    waktuDHT = sekarang;

    float h = dht.readHumidity();
    float t = dht.readTemperature();

    if (isnan(h) || isnan(t)) {
      dhtError = true;
      suhu = NAN;
      kelembaban = NAN;
      Serial.println(F("Gagal membaca sensor DHT!"));
    } else {
      dhtError = false;
      suhu = t;
      kelembaban = h;
      Serial.print(F("Suhu: "));
      Serial.print(suhu);
      Serial.print(F(" C | Kelembaban: "));
      Serial.print(kelembaban);
      Serial.println(F(" %"));
    }
    perluUpdate = true;
  }

  // ---- Baca MQ-2 tiap 0,5 detik ----
  if (sekarang - waktuMQ >= INTERVAL_MQ) {
    waktuMQ = sekarang;

    nilaiAnalog   = analogRead(PIN_AOUT);
    statusDigital = digitalRead(PIN_DOUT);

    kondisiGas = tentukanKondisiGas(nilaiAnalog);
    perbaruiKondisi();

    Serial.print(F("Gas Analog: "));
    Serial.print(nilaiAnalog);
    //Serial.print(F(" | Digital: "));
    //Serial.print(statusDigital);
    switch (kondisiGas) {
      case BAIK:    Serial.println(F(" | GAS: BAIK"));    break;
      case WASPADA: Serial.println(F(" | GAS: WASPADA")); break;
      case BAHAYA:  Serial.println(F(" | GAS: BAHAYA!")); break;
    }

    perluUpdate = true;
  }

  // ---- Baca sensor debu tiap 0,5 detik ----
  if (sekarang - waktuDebu >= INTERVAL_DEBU) {
    waktuDebu = sekarang;

    bacaSensorDebu();

    kondisiDebu = tentukanKondisiDebu(kadarDebu);
    perbaruiKondisi();

    // Serial.print(F("ADC Debu: "));
    // Serial.print(rawDebu);
    // Serial.print(F(" | Voltage: "));
    // Serial.print(teganganDebu, 3);
    Serial.print(F("Kadar Debu: "));
    Serial.print(kadarDebu, 1);
    switch (kondisiDebu) {
      case BAIK:    Serial.println(F(" | DEBU: BAIK"));    break;
      case WASPADA: Serial.println(F(" | DEBU: WASPADA")); break;
      case BAHAYA:  Serial.println(F(" | DEBU: BAHAYA!")); break;
    }

    perluUpdate = true;
  }

  // ---- Buzzer dijalankan tiap loop agar bunyinya cepat & tepat waktu ----
  aturBuzzer(sekarang);

  // ---- Perbarui OLED hanya jika ada data baru ----
  if (perluUpdate) {
    tampilkanOLED();
  }
}
