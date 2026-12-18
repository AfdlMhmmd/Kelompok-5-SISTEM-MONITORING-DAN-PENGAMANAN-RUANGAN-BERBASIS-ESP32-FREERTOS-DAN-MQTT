#include <Arduino.h>
#include <Wire.h>
#include <DHT.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <WiFi.h>
#include <PubSubClient.h>

// KONFIGURASI
const int PIN_SDA = 21, PIN_SCL = 22;
const int PIN_DHT = 16, PIN_PIR = 17, PIN_TRIG = 18, PIN_ECHO = 19;
const int PIN_LDR = 34, PIN_POT = 35;
const int PIN_NEXT = 32, PIN_PREV = 33;
const int PIN_BUZZER = 13;
const int LED_HIJAU = 25, LED_KUNING = 26, LED_MERAH = 27, LED_BIRU = 14;

const float    JARAK_WASPADA_CM = 30.0f;
const float    GETARAN_ALARM    = 3.0f;    // m/s^2 di atas gravitasi
const uint32_t TAHAN_ALARM_MS   = 3000;    // alarm getaran bertahan 3 detik
const uint32_t JEDA_LAPORAN_MS  = 2000;
const char*    WIFI_SSID   = "Wokwi-GUEST";   // sandi kosong di Wokwi
const char*    WIFI_SANDI  = "";
const char*    MQTT_BROKER = "broker.emqx.io";
const uint16_t MQTT_PORT   = 1883;
const char*    NIM         = "53";            // dipakai pada nama topik
const uint32_t JEDA_WIFI_MS      = 10000;     // coba ulang Wi-Fi tiap 10 detik
const uint32_t JEDA_MQTT_MS      = 5000;      // coba ulang broker tiap 5 detik
const uint32_t JEDA_TELEMETRI_MS = 5000;      // kirim telemetri tiap 5 detik

// TIPE DATA BERSAMA
enum Status : uint8_t { S_NORMAL, S_WASPADA, S_ALARM };
const char* NAMA_STATUS[] = {"NORMAL", "WASPADA", "ALARM"};

enum EventTombol : uint8_t { BTN_NEXT, BTN_PREV };
enum Perintah    : uint8_t { CMD_MUTE, CMD_UNMUTE };

struct Data {
  float  suhu = 0, lembap = 0, ambang = 30, jarak = 0, getaran = 0;
  int    ldr = 0, pot = 0;
  bool   gerak = false;
  bool   dhtOk = false, mpuOk = false, jarakOk = false;
  Status status = S_NORMAL;
  bool   mute = false;
};

Data g;                          // data bersama, dijaga mtxData
SemaphoreHandle_t mtxData, mtxI2C;
QueueHandle_t qTombol, qPerintah;
TaskHandle_t hSensor, hLogika, hTombol, hLayar, hLaporan;

DHT dht(PIN_DHT, DHT22);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_MPU6050 mpu;

// [TAMBAHAN MQTT] objek dan variabel MQTT
TaskHandle_t hMqtt;
WiFiClient espClient;
PubSubClient mqtt(espClient);
String topikTelemetri, topikStatus, topikPerintah, idKlien;

Data ambil() {
  Data d;
  xSemaphoreTake(mtxData, portMAX_DELAY);
  d = g;
  xSemaphoreGive(mtxData);
  return d;
}

// UJI PERAKITAN (dijalankan sekali di setup, sebelum task dibuat)
void ujiPerakitan() {
  Serial.println("\n--- UJI PERAKITAN ---");

  // 1. Pindai I2C: harus muncul 0x3C (OLED) dan 0x68 (MPU6050)
  bool oledAda = false, mpuAda = false;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("[I2C] perangkat di 0x%02X\n", a);
      if (a == 0x3C) oledAda = true;
      if (a == 0x68) mpuAda = true;
    }
  }
  Serial.printf("[I2C] OLED 0x3C : %s\n", oledAda ? "ADA" : "TIDAK ADA -> cek SDA/SCL/VCC/GND");
  Serial.printf("[I2C] MPU6050 0x68: %s\n", mpuAda ? "ADA" : "TIDAK ADA -> cek SDA/SCL/VCC/GND");

  // 2. LED menyala satu per satu + buzzer
  const int led[4] = {LED_HIJAU, LED_KUNING, LED_MERAH, LED_BIRU};
  const char* nama[4] = {"hijau (GPIO25)", "kuning (GPIO26)", "merah (GPIO27)", "biru (GPIO14)"};
  for (int i = 0; i < 4; i++) {
    Serial.printf("[LED] %s menyala\n", nama[i]);
    digitalWrite(led[i], HIGH);
    delay(400);
    digitalWrite(led[i], LOW);
  }
  Serial.println("[BUZZER] bunyi pendek (GPIO13)");
  digitalWrite(PIN_BUZZER, HIGH); delay(150); digitalWrite(PIN_BUZZER, LOW);

  Serial.println("--- selesai. Tekan tombol hijau/merah untuk uji tombol ---\n");
}

// TASK 1: SENSOR (prioritas 2, periode 200 ms)
void taskSensor(void*) {
  uint32_t tDht = 0;
  bool pertama = true, mpuInit = false;
  uint8_t dhtGagal = 0;
  TickType_t t0 = xTaskGetTickCount();

  for (;;) {
    // DHT22 maksimal 1 kali per 2 detik
    float t = NAN, h = NAN;
    bool bacaDht = false;
    if (pertama || millis() - tDht >= 2000) {
      pertama = false; tDht = millis(); bacaDht = true;
      t = dht.readTemperature();
      h = dht.readHumidity();
    }

    int ldr = analogRead(PIN_LDR);      // ADC1
    int pot = analogRead(PIN_POT);      // ADC1
    bool gerak = digitalRead(PIN_PIR);

    // HC-SR04 (timeout 25 ms ~ 4 m)
    digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    unsigned long us = pulseIn(PIN_ECHO, HIGH, 25000);
    bool jarakOk = (us > 0);
    float jarak = jarakOk ? us * 0.0343f / 2.0f : 0;

    // MPU6050 satu jalur I2C dengan OLED -> wajib mutex I2C
    float getar = 0; bool mpuOk = false;
    xSemaphoreTake(mtxI2C, portMAX_DELAY);
    Wire.beginTransmission(0x68);
    if (Wire.endTransmission() == 0) {          // sensor terdeteksi
      if (!mpuInit) mpuInit = mpu.begin(0x68, &Wire);
      if (mpuInit) {
        sensors_event_t a, gy, tp;
        mpu.getEvent(&a, &gy, &tp);
        float mag = sqrtf(a.acceleration.x * a.acceleration.x +
                          a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z);
        getar = fabsf(mag - 9.81f);
        mpuOk = true;
      }
    } else {
      mpuInit = false;                          // kabel lepas -> init ulang nanti
    }
    xSemaphoreGive(mtxI2C);

    xSemaphoreTake(mtxData, portMAX_DELAY);
    if (bacaDht) {
      if (isnan(t) || isnan(h)) {
        if (dhtGagal < 255) dhtGagal++;
        if (dhtGagal >= 3) g.dhtOk = false;     // 3x gagal berturut-turut
      } else {
        dhtGagal = 0; g.dhtOk = true; g.suhu = t; g.lembap = h;
      }
    }
    g.ldr = ldr; g.pot = pot;
    g.ambang = 20.0f + pot * 20.0f / 4095.0f;   // 20 - 40 C
    g.gerak = gerak;
    g.jarak = jarak; g.jarakOk = jarakOk;
    g.getaran = getar; g.mpuOk = mpuOk;
    xSemaphoreGive(mtxData);

    vTaskDelayUntil(&t0, pdMS_TO_TICKS(200));
  }
}

// TASK 2: LOGIKA FSM + LED + BUZZER (prioritas 3, periode 100 ms)
void taskLogika(void*) {
  Status status = S_NORMAL;
  uint32_t tGetaran = 0, tik = 0;
  bool mute = false;
  TickType_t t0 = xTaskGetTickCount();

  for (;;) {
    Perintah c;
    while (xQueueReceive(qPerintah, &c, 0) == pdTRUE) {
      mute = (c == CMD_MUTE);
      Serial.printf("[CMD] buzzer %s\n", mute ? "MUTE" : "UNMUTE");
    }

    Data d = ambil();
    if (d.mpuOk && d.getaran > GETARAN_ALARM) tGetaran = millis();
    bool getaranAktif = (tGetaran != 0) && (millis() - tGetaran < TAHAN_ALARM_MS);

    float margin = (status == S_ALARM) ? 0.5f : 0.0f;   // histeresis
    bool alarm   = (d.dhtOk && d.suhu >= d.ambang - margin) || getaranAktif;
    bool waspada = (d.dhtOk && d.suhu >= d.ambang - 2.0f) || d.gerak ||
                   (d.jarakOk && d.jarak < JARAK_WASPADA_CM) ||
                   !d.dhtOk || !d.mpuOk;                // sensor error = waspada

    Status baru = alarm ? S_ALARM : (waspada ? S_WASPADA : S_NORMAL);
    if (baru != status) {
      Serial.printf("[FSM] %s -> %s\n", NAMA_STATUS[status], NAMA_STATUS[baru]);
      status = baru;
    }

    digitalWrite(LED_HIJAU,  status == S_NORMAL);
    digitalWrite(LED_KUNING, status == S_WASPADA);
    digitalWrite(LED_MERAH,  status == S_ALARM);
    // pola bip 200 ms nyala / 200 ms mati, non-blocking
    bool bip = (status == S_ALARM) && !mute && ((tik / 2) % 2 == 0);
    digitalWrite(PIN_BUZZER, bip);
    tik++;

    xSemaphoreTake(mtxData, portMAX_DELAY);
    g.status = status; g.mute = mute;
    xSemaphoreGive(mtxData);

    vTaskDelayUntil(&t0, pdMS_TO_TICKS(100));
  }
}

// TASK 3: TOMBOL (prioritas 2, polling 10 ms, debounce 30 ms)
void taskTombol(void*) {
  const int pin[2] = {PIN_NEXT, PIN_PREV};
  bool stabil[2] = {true, true};      // INPUT_PULLUP: HIGH = lepas
  uint8_t hitung[2] = {0, 0};

  for (;;) {
    for (int i = 0; i < 2; i++) {
      bool baca = digitalRead(pin[i]);
      if (baca != stabil[i]) {
        if (++hitung[i] >= 3) {       // 3 x 10 ms stabil
          stabil[i] = baca; hitung[i] = 0;
          if (!baca) {                // ditekan
            EventTombol e = (i == 0) ? BTN_NEXT : BTN_PREV;
            xQueueSend(qTombol, &e, 0);
          }
        }
      } else {
        hitung[i] = 0;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// TASK 4: LAYAR OLED (prioritas 1, bangun saat tombol / tiap 250 ms)
void gambarHalaman(int hal) {
  Data d = ambil();
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);

  switch (hal) {
    case 0:
      oled.printf("SMART ROOM GUARD  1/4\n\n");
      oled.printf("Status: %s\n", NAMA_STATUS[d.status]);
      if (d.dhtOk) oled.printf("Suhu  : %.1f C\n", d.suhu);
      else         oled.printf("Suhu  : SENSOR ERROR\n");
      oled.printf("Cahaya: %d %%\n", d.ldr * 100 / 4095);
      oled.printf("Buzzer: %s\n", d.mute ? "MUTE" : "aktif");
      break;
    case 1:
      oled.printf("LINGKUNGAN        2/4\n\n");
      if (d.dhtOk) {
        oled.printf("Suhu   : %.1f C\n", d.suhu);
        oled.printf("Lembap : %.1f %%\n", d.lembap);
      } else {
        oled.printf("DHT22  : ERROR\n\n");
      }
      oled.printf("Ambang : %.1f C\n", d.ambang);
      oled.printf("LDR    : %d\n", d.ldr);
      break;
    case 2:
      oled.printf("KEAMANAN          3/4\n\n");
      oled.printf("Gerak  : %s\n", d.gerak ? "TERDETEKSI" : "tidak ada");
      if (d.jarakOk) oled.printf("Jarak  : %.0f cm\n", d.jarak);
      else           oled.printf("Jarak  : tak ada echo\n");
      if (d.mpuOk)   oled.printf("Getaran: %.2f m/s2\n", d.getaran);
      else           oled.printf("MPU6050: ERROR\n");
      break;
    default:
      oled.printf("SISTEM            4/4\n\n");
      oled.printf("Uptime: %lu s\n", (unsigned long)(millis() / 1000));
      oled.printf("Heap  : %u B\n", (unsigned)ESP.getFreeHeap());
      oled.printf("Task  : 5 aktif\n");
      oled.printf("Mode  : tanpa MQTT\n");
      break;
  }
  xSemaphoreTake(mtxI2C, portMAX_DELAY);
  oled.display();
  xSemaphoreGive(mtxI2C);
}

void taskLayar(void*) {
  int hal = 0;
  for (;;) {
    EventTombol e;
    if (xQueueReceive(qTombol, &e, pdMS_TO_TICKS(250)) == pdTRUE) {
      hal = (e == BTN_NEXT) ? (hal + 1) % 4 : (hal + 3) % 4;
      Serial.printf("[TOMBOL] %s -> halaman %d\n", e == BTN_NEXT ? "NEXT" : "PREV", hal + 1);
    }
    gambarHalaman(hal);
  }
}

// TASK 5: LAPORAN SERIAL + DETAK LED BIRU (prioritas 1, core 0)
void taskLaporan(void*) {
  uint32_t tLapor = 0, tKedip = 0, tStack = 0;
  bool biru = false;
  String baris;

  for (;;) {
    // perintah dari Serial Monitor
    while (Serial.available()) {
      char ch = Serial.read();
      if (ch == '\n' || ch == '\r') {
        baris.trim(); baris.toUpperCase();
        Perintah c; bool valid = true;
        if      (baris == "MUTE")   c = CMD_MUTE;
        else if (baris == "UNMUTE") c = CMD_UNMUTE;
        else valid = false;
        if (valid) xQueueSend(qPerintah, &c, 0);
        else if (baris.length()) Serial.println("[CMD] ketik: mute atau unmute");
        baris = "";
      } else {
        baris += ch;
      }
    }

    // laporan data berkala
    if (millis() - tLapor >= JEDA_LAPORAN_MS) {
      tLapor = millis();
      Data d = ambil();
      Serial.printf("[DATA] %-7s suhu=%.1f lembap=%.1f ambang=%.1f ldr=%d gerak=%d jarak=%.0f getaran=%.2f dht=%d mpu=%d\n",
        NAMA_STATUS[d.status], d.suhu, d.lembap, d.ambang, d.ldr, d.gerak,
        d.jarak, d.getaran, d.dhtOk, d.mpuOk);
    }

    // LED biru = detak sistem hidup (1 detik)
    if (millis() - tKedip >= 500) {
      tKedip = millis(); biru = !biru; digitalWrite(LED_BIRU, biru);
    }

    // sisa stack (byte) tiap 30 detik
    if (millis() - tStack >= 30000) {
      tStack = millis();
      Serial.printf("[STACK] sisa min (byte): sensor=%u logika=%u tombol=%u layar=%u laporan=%u\n",
        uxTaskGetStackHighWaterMark(hSensor), uxTaskGetStackHighWaterMark(hLogika),
        uxTaskGetStackHighWaterMark(hTombol), uxTaskGetStackHighWaterMark(hLayar),
        uxTaskGetStackHighWaterMark(NULL));
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// TASK 6: WI-FI + MQTT (prioritas 1, core 0)
void pesanMasuk(char* topik, byte* isi, unsigned int panjang) {
  char buf[32];
  unsigned int n = (panjang < sizeof(buf) - 1) ? panjang : sizeof(buf) - 1;
  memcpy(buf, isi, n);
  buf[n] = '\0';

  String s(buf);
  s.trim();
  s.toUpperCase();

  Serial.printf("[MQTT] pesan masuk %s = %s\n", topik, s.c_str());

  Perintah c;
  if      (s == "MUTE")   c = CMD_MUTE;
  else if (s == "UNMUTE") c = CMD_UNMUTE;
  else { Serial.println("[MQTT] perintah tidak dikenal (pakai MUTE / UNMUTE)"); return; }
  xQueueSend(qPerintah, &c, 0);   // callback hanya mengantre, tidak mengubah keadaan
}

void kirimTelemetri(const Data& d) {
  char p[320];
  snprintf(p, sizeof(p),
    "{\"status\":\"%s\",\"suhu\":%.1f,\"lembap\":%.1f,\"dht_ok\":%d,"
    "\"ambang\":%.1f,\"ldr\":%d,\"gerak\":%d,\"jarak\":%.0f,\"jarak_ok\":%d,"
    "\"getaran\":%.2f,\"mpu_ok\":%d,\"mute\":%d,\"uptime\":%lu}",
    NAMA_STATUS[d.status], d.suhu, d.lembap, d.dhtOk,
    d.ambang, d.ldr, d.gerak, d.jarak, d.jarakOk,
    d.getaran, d.mpuOk, d.mute, (unsigned long)(millis() / 1000));
  bool ok = mqtt.publish(topikTelemetri.c_str(), p);
  Serial.printf("[MQTT] kirim %s (%s)\n", p, ok ? "OK" : "GAGAL");
}

void taskMqtt(void*) {
  uint32_t tWifi = 0, tMqtt = 0, tKirim = 0, tStack = 0;
  bool wifiSebelumnya = false;
  Status statusTerakhir = S_NORMAL;

  String dasar   = String("kuliah-st/") + NIM + "/smartroom";
  topikTelemetri = dasar + "/telemetry";
  topikStatus    = dasar + "/status";
  topikPerintah  = dasar + "/cmd";
  idKlien        = String("sr") + NIM + "-" + String((uint32_t)esp_random() & 0xFFFFFF, HEX);

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(pesanMasuk);
  mqtt.setKeepAlive(15);          // LWT dikirim broker paling lama 1,5 x 15 = 22,5 detik
  mqtt.setBufferSize(512);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_SANDI);
  Serial.printf("[WIFI] menyambung ke %s ...\n", WIFI_SSID);

  for (;;) {
    bool wifiOk = (WiFi.status() == WL_CONNECTED);
    if (wifiOk && !wifiSebelumnya)
      Serial.printf("[WIFI] tersambung, IP %s\n", WiFi.localIP().toString().c_str());
    if (!wifiOk && wifiSebelumnya) {
      Serial.println("[WIFI] terputus!");
      tWifi = millis();
    }
    wifiSebelumnya = wifiOk;

    if (!wifiOk && millis() - tWifi >= JEDA_WIFI_MS) {
      tWifi = millis();
      Serial.println("[WIFI] mencoba menyambung ulang...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_SANDI);
    }

    if (wifiOk && !mqtt.connected() && (tMqtt == 0 || millis() - tMqtt >= JEDA_MQTT_MS)) {
      tMqtt = millis();
      Serial.printf("[MQTT] menyambung ke %s ... ", MQTT_BROKER);
      if (mqtt.connect(idKlien.c_str(), nullptr, nullptr,
                       topikStatus.c_str(), 1, true, "offline")) {   // + LWT
        Serial.println("berhasil!");
        mqtt.publish(topikStatus.c_str(), "online", true);
        mqtt.subscribe(topikPerintah.c_str(), 1);
        Serial.printf("[MQTT] status online, berlangganan %s\n", topikPerintah.c_str());
        tKirim = 0;               // kirim telemetri segera setelah tersambung
      } else {
        Serial.printf("gagal, state=%d\n", mqtt.state());
      }
    }

    mqtt.loop();

    // telemetri: berkala, atau segera saat status FSM berubah
    if (mqtt.connected()) {
      Data d = ambil();
      if (d.status != statusTerakhir || tKirim == 0 || millis() - tKirim >= JEDA_TELEMETRI_MS) {
        statusTerakhir = d.status;
        tKirim = millis();
        kirimTelemetri(d);
      }
    }

    // sisa stack task MQTT (byte) tiap 30 detik
    if (millis() - tStack >= 30000) {
      tStack = millis();
      Serial.printf("[STACK-MQTT] sisa min (byte): mqtt=%u\n", uxTaskGetStackHighWaterMark(NULL));
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Smart Room Guard (FreeRTOS, tanpa MQTT) ===");

  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_NEXT, INPUT_PULLUP);
  pinMode(PIN_PREV, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(LED_HIJAU, OUTPUT); pinMode(LED_KUNING, OUTPUT);
  pinMode(LED_MERAH, OUTPUT); pinMode(LED_BIRU, OUTPUT);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  dht.begin();
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("[ERR] OLED tidak ditemukan");

  ujiPerakitan();   // delay() di sini aman: task belum berjalan

  mtxData   = xSemaphoreCreateMutex();
  mtxI2C    = xSemaphoreCreateMutex();
  qTombol   = xQueueCreate(8, sizeof(EventTombol));
  qPerintah = xQueueCreate(4, sizeof(Perintah));

  //                      fungsi        nama       stack  param prio handle     core
  xTaskCreatePinnedToCore(taskLogika,  "logika",  3072, NULL, 3, &hLogika,  1);
  xTaskCreatePinnedToCore(taskSensor,  "sensor",  4096, NULL, 2, &hSensor,  1);
  xTaskCreatePinnedToCore(taskTombol,  "tombol",  2048, NULL, 2, &hTombol,  1);
  xTaskCreatePinnedToCore(taskLayar,   "layar",   4096, NULL, 1, &hLayar,   1);
  xTaskCreatePinnedToCore(taskLaporan, "laporan", 4096, NULL, 1, &hLaporan, 0);

  // [TAMBAHAN MQTT] task keenam: Wi-Fi + MQTT
  xTaskCreatePinnedToCore(taskMqtt,    "mqtt",    6144, NULL, 1, &hMqtt,    0);
}

void loop() {
  vTaskDelete(NULL);   // semua pekerjaan ada di task
}
