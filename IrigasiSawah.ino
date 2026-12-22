#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <time.h>
#include <math.h>

// ===================== WIFI & TELEGRAM =====================
const char* WIFI_SSID     = "Ok";
const char* WIFI_PASSWORD = "11112222";

// GANTI token ini: buat token baru lewat @BotFather (/revoke)
const char* BOT_TOKEN = "9239166217:AAE9KTXLHzmKo0IAgSEPDus1WqR__-0HmJo";
const char* CHAT_ID   = "5596181249";

// ===================== PIN =====================
const int PIN_SERVO_MASUK  = 26;
const int PIN_SERVO_KELUAR = 25;
const int PIN_TRIG         = 27;
const int PIN_ECHO         = 34;
const int PIN_HUJAN        = 35;
const int PIN_TANAH        = 32;

// ===================== HC-SR04 =====================
// Jarak ujung sensor ke dasar petak tanpa air (= tinggi air 0 cm)
const float JARAK_DASAR_CM = 11.5;
const float JARAK_MIN_CM   = 2.0;    // zona buta HC-SR04
const float TOLERANSI_DASAR_CM = 1.5; // pantulan lebih jauh dari ini dibuang

// Kecepatan suara pada suhu sekitar 30 C (cm per mikrodetik)
const float KECEPATAN_SUARA = 0.0349;

const int JUMLAH_SAMPEL      = 7;
const int MIN_SAMPEL_VALID   = 4;
const float ALPHA_FILTER     = 0.5;  // 1.0 = tanpa penghalusan
const int BATAS_GAGAL_SENSOR = 5;    // gagal beruntun -> pintu ditutup

// ===================== PID =====================
const float SETPOINT_CM = 5.00;
const float DEADBAND_CM = 0.25;      // rentang 4,75 - 5,25 cm

const float KP = 3.00;
const float KI = 0.15;
const float KD = 0.80;
const float BATAS_INTEGRAL = 75.0;

const float BATAS_PENUH    = 11.25;  // setengah -> penuh
const float BATAS_SETENGAH = 9.75;   // penuh -> setengah (histeresis)

// Keputusan harus sama sekian kali berturut-turut sebelum servo bergerak
const int KONFIRMASI = 3;

// ===================== SENSOR TANAH =====================
const int ADC_TANAH_KERING = 3200;
const int ADC_TANAH_BASAH  = 1400;

// ===================== SENSOR HUJAN =====================
// Kering mendekati 4095, makin basah makin kecil
const int ADC_HUJAN_LEBAT  = 3200;   // <= ini: lebat
const int ADC_HUJAN_RINGAN = 3700;   // <= ini: ringan, di atasnya: tidak hujan

// ===================== SERVO =====================
const int SERVO_MIN_US = 500;        // 0 derajat
const int SERVO_MAX_US = 2400;       // 180 derajat

const int SUDUT_TUTUP    = 0;
const int SUDUT_SETENGAH = 90;
const int SUDUT_PENUH    = 180;

// ===================== WAKTU =====================
const long GMT_OFFSET_DETIK = 8 * 3600;             // WITA
const unsigned long INTERVAL_KONTROL   = 1000;
const unsigned long JEDA_MIN_NOTIF     = 30000;     // antar notifikasi
const unsigned long INTERVAL_LAPORAN   = 1800000;   // 30 menit
const unsigned long INTERVAL_CEK_PESAN = 3000;      // cek /status

// ===================== TIPE DATA =====================
enum PosisiPintu { TERTUTUP, SETENGAH, PENUH };
enum KondisiHujan { TIDAK_HUJAN, HUJAN_RINGAN, HUJAN_LEBAT };

struct DataSistem {
  float tinggiAir;
  float error;
  float outputPID;
  int kelembaban;
  KondisiHujan hujan;
  PosisiPintu masuk;
  PosisiPintu keluar;
  bool sensorOk;
  bool siap;
  uint32_t nomorPerubahan;
};

// ===================== OBJEK & VARIABEL =====================
Servo servoMasuk;
Servo servoKeluar;

WiFiClientSecure telegramClient;
UniversalTelegramBot bot(BOT_TOKEN, telegramClient);

DataSistem dataBersama = {};
portMUX_TYPE kunciData = portMUX_INITIALIZER_UNLOCKED;

PosisiPintu posisiMasuk  = TERTUTUP;
PosisiPintu posisiKeluar = TERTUTUP;

float integralPID = 0;
float errorSebelumnya = 0;
bool adaErrorSebelumnya = false;

// ===================== TEKS =====================
const char* teksPosisi(PosisiPintu p) {
  if (p == TERTUTUP) return "Tertutup";
  if (p == SETENGAH) return "Setengah";
  return "Terbuka";
}

const char* teksHujan(KondisiHujan h) {
  if (h == HUJAN_LEBAT) return "Hujan Lebat";
  if (h == HUJAN_RINGAN) return "Hujan Ringan";
  return "Tidak Hujan";
}

// ===================== SENSOR =====================
// Satu kali ukur jarak. NAN jika tidak valid.
float ukurJarakSekali() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(4);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long durasi = pulseIn(PIN_ECHO, HIGH, 25000);
  if (durasi == 0) return NAN;

  float jarak = durasi * KECEPATAN_SUARA / 2.0;

  if (jarak > JARAK_DASAR_CM + TOLERANSI_DASAR_CM) return NAN;

  // Air masuk zona buta: anggap penuh supaya pintu keluar tetap bekerja
  if (jarak < JARAK_MIN_CM) jarak = JARAK_MIN_CM;

  return jarak;
}

// Median beberapa sampel: nilai yang melonjak tidak ikut terpakai
float bacaJarak() {
  float sampel[JUMLAH_SAMPEL];
  int n = 0;

  for (int i = 0; i < JUMLAH_SAMPEL; i++) {
    float jarak = ukurJarakSekali();

    if (!isnan(jarak)) {
      int j = n - 1;
      while (j >= 0 && sampel[j] > jarak) {
        sampel[j + 1] = sampel[j];
        j--;
      }
      sampel[j + 1] = jarak;
      n++;
    }
    delay(60);  // tunggu gema sebelumnya hilang
  }

  if (n < MIN_SAMPEL_VALID) return NAN;

  if (n % 2 == 1) return sampel[n / 2];
  return (sampel[n / 2 - 1] + sampel[n / 2]) / 2.0;
}

int bacaADC(int pin) {
  long total = 0;
  for (int i = 0; i < 10; i++) {
    total += analogRead(pin);
    delay(2);
  }
  return total / 10;
}

int persenKelembaban(int adc) {
  float persen = (float)(ADC_TANAH_KERING - adc) * 100.0 /
                 (ADC_TANAH_KERING - ADC_TANAH_BASAH);
  return (int)round(constrain(persen, 0.0f, 100.0f));
}

KondisiHujan kondisiHujan(int adc) {
  if (adc <= ADC_HUJAN_LEBAT) return HUJAN_LEBAT;
  if (adc <= ADC_HUJAN_RINGAN) return HUJAN_RINGAN;
  return TIDAK_HUJAN;
}

// ===================== PID =====================
void resetPID() {
  integralPID = 0;
  errorSebelumnya = 0;
  adaErrorSebelumnya = false;
}

float hitungPID(float error, float dt) {
  if (fabs(error) <= DEADBAND_CM) {
    resetPID();
    return 0;
  }

  // Error berganti arah: buang akumulasi lama
  if (adaErrorSebelumnya && error * errorSebelumnya < 0) {
    resetPID();
  }

  integralPID = constrain(integralPID + error * dt,
                          -BATAS_INTEGRAL, BATAS_INTEGRAL);

  float turunan = 0;
  if (adaErrorSebelumnya) turunan = (error - errorSebelumnya) / dt;

  errorSebelumnya = error;
  adaErrorSebelumnya = true;

  return KP * error + KI * integralPID + KD * turunan;
}

PosisiPintu tentukanBukaan(float output, PosisiPintu sekarang) {
  float batas = (sekarang == PENUH) ? BATAS_SETENGAH : BATAS_PENUH;
  return (fabs(output) >= batas) ? PENUH : SETENGAH;
}

// ===================== PINTU =====================
int sudutPintu(PosisiPintu p) {
  if (p == TERTUTUP) return SUDUT_TUTUP;
  if (p == SETENGAH) return SUDUT_SETENGAH;
  return SUDUT_PENUH;
}

// Terapkan posisi baru. Pintu yang harus menutup digerakkan lebih dulu.
bool aturPintu(PosisiPintu masuk, PosisiPintu keluar) {
  if (masuk == posisiMasuk && keluar == posisiKeluar) return false;

  posisiMasuk = masuk;
  posisiKeluar = keluar;

  if (masuk == TERTUTUP) {
    servoMasuk.write(sudutPintu(masuk));
    delay(300);
    servoKeluar.write(sudutPintu(keluar));
  } else {
    servoKeluar.write(sudutPintu(keluar));
    delay(300);
    servoMasuk.write(sudutPintu(masuk));
  }
  return true;
}

// Arah dan besar bukaan mengikuti output PID
bool kontrolPintu(float error, float output) {
  static PosisiPintu calonMasuk = TERTUTUP;
  static PosisiPintu calonKeluar = TERTUTUP;
  static int hitungan = 0;

  PosisiPintu masuk = TERTUTUP;
  PosisiPintu keluar = TERTUTUP;

  if (error > DEADBAND_CM && output > 0) {
    masuk = tentukanBukaan(output, posisiMasuk);
  } else if (error < -DEADBAND_CM && output < 0) {
    keluar = tentukanBukaan(output, posisiKeluar);
  }

  if (masuk == calonMasuk && keluar == calonKeluar) {
    if (hitungan < KONFIRMASI) hitungan++;
  } else {
    calonMasuk = masuk;
    calonKeluar = keluar;
    hitungan = 1;
  }

  if (hitungan < KONFIRMASI) return false;
  return aturPintu(masuk, keluar);
}

// ===================== TELEGRAM (task terpisah) =====================
DataSistem salinData() {
  portENTER_CRITICAL(&kunciData);
  DataSistem salinan = dataBersama;
  portEXIT_CRITICAL(&kunciData);
  return salinan;
}

String ambilWaktu() {
  struct tm waktu;
  if (!getLocalTime(&waktu, 10)) return "Waktu belum tersedia";

  char buffer[30];
  strftime(buffer, sizeof(buffer), "%d %b %Y %H:%M:%S", &waktu);
  return String(buffer);
}

// Menyusun pesan Telegram
String susunPesan(const DataSistem &d) {
  String pesan = "🌾 Data Irigasi Persawahan\n\n";

  if (d.sensorOk) {
    pesan += "Ketinggian Air : " + String(d.tinggiAir, 2) + " cm\n";
  } else {
    pesan += "Ketinggian Air : Sensor Error\n";
  }

  pesan += "Kelembaban Tanah : " + String(d.kelembaban) + " %\n";
  pesan += "Status Hujan : " + String(teksHujan(d.hujan)) + "\n";
  pesan += "Pintu Masuk : " + String(teksPosisi(d.masuk)) + "\n";
  pesan += "Pintu Keluar : " + String(teksPosisi(d.keluar)) + "\n\n";
  pesan += "Waktu : " + ambilWaktu();

  return pesan;
}

void tugasJaringan(void *param) {
  unsigned long cobaWiFi = 0;
  unsigned long kirimTerakhir = 0;
  unsigned long cekTerakhir = 0;
  uint32_t perubahanTerkirim = 0;
  bool pernahKirim = false;
  bool pernahCoba = false;
  bool waktuDiatur = false;

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      if (millis() - cobaWiFi >= 15000) {
        cobaWiFi = millis();
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    if (!waktuDiatur) {
      configTime(GMT_OFFSET_DETIK, 0, "pool.ntp.org", "time.google.com");
      waktuDiatur = true;
      vTaskDelay(pdMS_TO_TICKS(2000));
    }

    // Balas perintah /status (hanya dari CHAT_ID Anda)
    if (millis() - cekTerakhir >= INTERVAL_CEK_PESAN) {
      cekTerakhir = millis();
      int jumlah = bot.getUpdates(bot.last_message_received + 1);

      for (int i = 0; i < jumlah; i++) {
        if (bot.messages[i].chat_id == CHAT_ID &&
            bot.messages[i].text == "/status") {
          DataSistem d = salinData();
          if (d.siap) bot.sendMessage(CHAT_ID, susunPesan(d), "");
        }
      }
    }

    // Notifikasi: saat pintu berubah, atau laporan berkala
    DataSistem d = salinData();
    bool berubah = d.nomorPerubahan != perubahanTerkirim;
    bool berkala = millis() - kirimTerakhir >= INTERVAL_LAPORAN;
    bool bolehKirim = !pernahCoba || millis() - kirimTerakhir >= JEDA_MIN_NOTIF;

    if (d.siap && bolehKirim && (!pernahKirim || berubah || berkala)) {
      pernahCoba = true;
      kirimTerakhir = millis();

      if (bot.sendMessage(CHAT_ID, susunPesan(d), "")) {
        pernahKirim = true;
        perubahanTerkirim = d.nomorPerubahan;
        Serial.println("Telegram terkirim");
      } else {
        Serial.println("Telegram gagal, dicoba lagi nanti");
      }
    }

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
  analogReadResolution(12);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoMasuk.setPeriodHertz(50);
  servoKeluar.setPeriodHertz(50);
  servoMasuk.attach(PIN_SERVO_MASUK, SERVO_MIN_US, SERVO_MAX_US);
  servoKeluar.attach(PIN_SERVO_KELUAR, SERVO_MIN_US, SERVO_MAX_US);
  servoMasuk.write(SUDUT_TUTUP);
  servoKeluar.write(SUDUT_TUTUP);

  telegramClient.setCACert(TELEGRAM_CERTIFICATE_ROOT);

  xTaskCreatePinnedToCore(tugasJaringan, "jaringan", 12288,
                          nullptr, 1, nullptr, 0);

  Serial.println("Sistem irigasi aktif");
}

// ===================== LOOP =====================
void loop() {
  static unsigned long waktuKontrol = 0;
  static unsigned long waktuPID = 0;
  static float tinggiHalus = NAN;
  static int gagalBeruntun = 0;

  if (millis() - waktuKontrol < INTERVAL_KONTROL) return;
  waktuKontrol = millis();

  float jarak = bacaJarak();
  int adcTanah = bacaADC(PIN_TANAH);
  int adcHujan = bacaADC(PIN_HUJAN);
  int kelembaban = persenKelembaban(adcTanah);
  KondisiHujan hujan = kondisiHujan(adcHujan);

  if (isnan(jarak)) {
    if (gagalBeruntun < BATAS_GAGAL_SENSOR) gagalBeruntun++;
    Serial.println("HC-SR04 gagal membaca");

    if (gagalBeruntun >= BATAS_GAGAL_SENSOR) {
      bool baruGagal = !isnan(tinggiHalus) || !dataBersama.siap;
      aturPintu(TERTUTUP, TERTUTUP);
      resetPID();
      tinggiHalus = NAN;
      waktuPID = 0;

      portENTER_CRITICAL(&kunciData);
      dataBersama.sensorOk = false;
      dataBersama.siap = true;
      dataBersama.masuk = posisiMasuk;
      dataBersama.keluar = posisiKeluar;
      dataBersama.kelembaban = kelembaban;
      dataBersama.hujan = hujan;
      if (baruGagal) dataBersama.nomorPerubahan++;
      portEXIT_CRITICAL(&kunciData);
    }
    return;
  }

  bool baruPulih = gagalBeruntun >= BATAS_GAGAL_SENSOR;
  gagalBeruntun = 0;

  float tinggiAir = constrain(JARAK_DASAR_CM - jarak,
                              0.0f, JARAK_DASAR_CM - JARAK_MIN_CM);

  if (isnan(tinggiHalus)) tinggiHalus = tinggiAir;
  else tinggiHalus += ALPHA_FILTER * (tinggiAir - tinggiHalus);

  unsigned long sekarang = millis();
  float dt = (waktuPID == 0) ? INTERVAL_KONTROL / 1000.0
                             : (sekarang - waktuPID) / 1000.0;
  dt = constrain(dt, 0.1f, 5.0f);
  waktuPID = sekarang;

  float error = SETPOINT_CM - tinggiHalus;
  float output = hitungPID(error, dt);
  bool berubah = kontrolPintu(error, output);

  portENTER_CRITICAL(&kunciData);
  dataBersama.tinggiAir = tinggiHalus;
  dataBersama.error = error;
  dataBersama.outputPID = output;
  dataBersama.kelembaban = kelembaban;
  dataBersama.hujan = hujan;
  dataBersama.masuk = posisiMasuk;
  dataBersama.keluar = posisiKeluar;
  dataBersama.sensorOk = true;
  dataBersama.siap = true;
  if (berubah || baruPulih) dataBersama.nomorPerubahan++;
  portEXIT_CRITICAL(&kunciData);

  // Nilai mentah ditampilkan untuk kalibrasi
  Serial.printf("Jarak %.2f cm | Air %.2f cm | PID %.2f\n",
                jarak, tinggiHalus, output);
  Serial.printf("Tanah %d %% (ADC %d) | %s (ADC %d)\n",
                kelembaban, adcTanah, teksHujan(hujan), adcHujan);
  Serial.printf("Masuk: %s | Keluar: %s\n\n",
                teksPosisi(posisiMasuk), teksPosisi(posisiKeluar));
}
