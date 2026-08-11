// ===================== BLYNK =====================
#define BLYNK_TEMPLATE_ID "TMPL6pDvXm6oR"
#define BLYNK_TEMPLATE_NAME "Sistem Otomasi"
#define BLYNK_AUTH_TOKEN "q0SV3l0SGMzMfK6uN9FIKfpBz6By-bTS"

// ===================== Library ===================
#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <math.h>
#include <Adafruit_ADS1X15.h>

BlynkTimer timer;

// ===================== WIFI & CONFIG =====================
char        auth[]          = BLYNK_AUTH_TOKEN;
const char *ssid            = "UNJ Hotspot(Doskar)-Ver2.0";
const char *password        = "";
const char *Google_script   = "https://script.google.com/macros/s/AKfycbxMkJhcj7L824bSOlfe1XtSpNQ6TnxXow2cT4BWpG4yPcbTZYM2r2M3wB-yYXzFOFZaZg/exec";
const int   HTTP_TIMEOUT    = 3500;

// ===================== ADS1115 =====================
Adafruit_ADS1115 ads;

// ===================== LCD =====================
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ===================== DS18B20 =====================
const int ONE_WIRE_BUS      = 4;
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
volatile float tempCelsius = 25.0;

// ===================== Total Dissoved Solids =====================
volatile float tdsC        = 0;
const float TDS_FACTOR     = 0.39;
const float VOLTAGE_TO_EC  = 1000.0;
const int TDS_POWER_PIN    = 13;

// ===================== Turbidity =====================
const float A_TURB        =4849.32;
const float B_TURB        =1.909;
volatile float ntu           = 0.0;

// ===================== pH =====================
const float PH_SLOPE        = -7.7702;
const float PH_INTERCEPT    = 28.0396;
volatile float pH_act       = 7.0;

// ===================== Relay & Kipas =====================
const int relayPompa_1      = 27; // Kuras
const int relayPompa_2      = 26; // Isi
const int relayPompa_3      = 25; // pH Up
const int relayPompa_4      = 23; // pH Down
const int Kipas             = 14;
const int Heater            = 33;

// ===================== Variabel Logika Tambahan =====================
bool sedangJedaPH = false;
bool statusKuras  = false;
bool pHAutomationReady = false;
int  pompaBergilir = 1;

// Flags untuk mencegah spam event Blynk
bool reportedNTUHigh    = false;
bool reportedPHHigh     = false;
bool reportedPHLow      = false;
bool reportedTempHigh   = false;
bool reportedTempLow    = false;

bool relayIsOn(int pin) {
  return digitalRead(pin) == LOW; // Active Low Relay
}

// ========== FILTER / STABILIZATION PARAMETERS ==========
const int ADS_SAMPLES_DEFAULT = 5;     // must be odd (we drop min & max)
const int ADS_SAMPLE_DELAY_MS = 20;    // delay between ADS samples
const float EMA_ALPHA_NTU = 0.10;      // 0..1, higher = more responsive
const float EMA_ALPHA_TDS = 0.10;
const float EMA_ALPHA_PH  = 0.10;

// EMA state
float emaNTU = 0.0;
bool  emaNTU_init = false;
float emaTDS = 0.0;
bool  emaTDS_init = false;
float emaPH  = 0.0;
bool  emaPH_init  = false;

// ===================== Fungsi Sensor =====================
float bacaRataRataADS(uint8_t channel) {
  int16_t adcValue = ads.readADC_SingleEnded(channel);
  return ads.computeVolts(adcValue);
}

// Robust ADS reading: ambil beberapa sampel, buang min & max, rata-rata sisanya
float readAdsFiltered(uint8_t channel, int samples = ADS_SAMPLES_DEFAULT, int delayMs = ADS_SAMPLE_DELAY_MS) {
  if (samples < 3) samples = 3;
  if (samples % 2 == 0) samples++; // make odd for easier trimming
  float vals[11]; // support up to 11 samples (adjust if needed)
  if (samples > 11) samples = 11;

  for (int i = 0; i < samples; i++) {
    int16_t raw = ads.readADC_SingleEnded(channel);
    vals[i] = ads.computeVolts(raw);
    vTaskDelay(pdMS_TO_TICKS(delayMs));
  }

  // simple insertion sort
  for (int i = 1; i < samples; i++) {
    float key = vals[i];
    int j = i - 1;
    while (j >= 0 && vals[j] > key) {
      vals[j + 1] = vals[j];
      j--;
    }
    vals[j + 1] = key;
  }

  // drop min and max (one each) and average the rest
  float sum = 0.0;
  int count = 0;
  for (int i = 1; i < samples - 1; i++) {
    sum += vals[i];
    count++;
  }
  if (count == 0) return vals[0];
  return sum / count;
}

void bacaSemuaSensor(){
  // Suhu
  sensors.requestTemperatures();
  tempCelsius = sensors.getTempCByIndex(0);
  if (tempCelsius == DEVICE_DISCONNECTED_C) tempCelsius = 25.0;

  // pH
  digitalWrite(TDS_POWER_PIN, LOW); 
  vTaskDelay(pdMS_TO_TICKS(100));

  float voltPH = readAdsFiltered(1, 7, 30);
  
  float phSample = PH_SLOPE * voltPH + PH_INTERCEPT;
  phSample = phSample + (0.003 * (tempCelsius - 25.0)); 
  
  phSample = constrain(phSample, 0.0, 14.0);
  if (!emaPH_init) { emaPH = phSample; emaPH_init = true; }
  emaPH = EMA_ALPHA_PH * phSample + (1.0 - EMA_ALPHA_PH) * emaPH;
  pH_act = emaPH;

  // Turbidity 
  float voltTurb = readAdsFiltered(2, 5, 20);
  voltTurb = constrain(voltTurb, 0.0, 5.0);
  float ntuSample = A_TURB * exp(-B_TURB * voltTurb);
  ntuSample = constrain(ntuSample, 0.0, 1000.0);
  if (!emaNTU_init) { emaNTU = ntuSample; emaNTU_init = true; }
  emaNTU = EMA_ALPHA_NTU * ntuSample + (1.0 - EMA_ALPHA_NTU) * emaNTU;
  ntu = emaNTU;

  // TDS
  digitalWrite(TDS_POWER_PIN, HIGH);
  vTaskDelay(pdMS_TO_TICKS(800)); // Waktu stabilisasi modul TDS

  float voltTDS = readAdsFiltered(0, 5, 50);
  voltTDS = constrain(voltTDS, 0.0, 5.0);
  float ec = voltTDS * VOLTAGE_TO_EC;
  float tdsRaw = ec * TDS_FACTOR;
  float tdsSample = tdsRaw / (1.0 + 0.02 * (tempCelsius - 25.0));
  if (!emaTDS_init) { emaTDS = tdsSample; emaTDS_init = true; }
  emaTDS = EMA_ALPHA_TDS * tdsSample + (1.0 - EMA_ALPHA_TDS) * emaTDS;
  tdsC = emaTDS;

  digitalWrite(TDS_POWER_PIN, LOW);
  vTaskDelay(pdMS_TO_TICKS(200)); 

  // Serial Monitor Output
  Serial.print("Suhu: "); Serial.print(tempCelsius, 1); 
  Serial.print(" | TDS: "); Serial.print(tdsC, 1); Serial.print(" | VoltTds : "); Serial.print(voltTDS, 4);
  Serial.print(" | pH: "); Serial.print(pH_act, 2); Serial.print(" | VoltPH : "); Serial.print(voltPH, 4);
  Serial.print(" | NTU: "); Serial.print(ntu, 1); Serial.print(" | VoltTurb : "); Serial.print(voltTurb, 4);
  Serial.println(" ");
}


void sensorTask(void *parameter) {
  (void)parameter;
  for (;;) {
    bacaSemuaSensor();
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

void kirimDataSheet();

// ===================== Logika Kontrol Otomasi =====================
void matikanPompaPH() {
  digitalWrite(relayPompa_3, HIGH); // Matikan pH Up
  digitalWrite(relayPompa_4, HIGH); // Matikan pH Down
}

void selesaikanJedaPH() {
  sedangJedaPH = false;
}

void kendaliOtomasi() {
  // ---------- Otomasi Suhu ----------
  if (tempCelsius > 29.0) {
    digitalWrite(Kipas, LOW);  // Kipas ON
    digitalWrite(Heater, HIGH); // Heater OFF
  } else if (tempCelsius < 28.0 && tempCelsius >= 26.0) {
    digitalWrite(Kipas, HIGH); // Kipas OFF
  }

  if (tempCelsius < 26.0) {
    digitalWrite(Heater, LOW); // Heater ON
    digitalWrite(Kipas, HIGH); // Kipas OFF
  } else if (tempCelsius > 27.0 && tempCelsius <= 29.0) {
    digitalWrite(Heater, HIGH); // Heater OFF
  }

  // Logging suhu (hindari spam dengan flags)
  if (tempCelsius > 29.0) {
    if (!reportedTempHigh) {
      if (WiFi.status() == WL_CONNECTED) {
        String msg = "Suhu tinggi: " + String(tempCelsius, 1) + " - Menghidupkan Kipas";
        Blynk.logEvent("temp_high", msg.c_str());
      }
      reportedTempHigh = true;
      reportedTempLow = false;
      Serial.println("Event: temp_high");
    }
  } else if (tempCelsius < 26.0) {
    if (!reportedTempLow) {
      if (WiFi.status() == WL_CONNECTED) {
        String msg = "Suhu rendah: " + String(tempCelsius, 1)+ " - menghidupkan Heater";
        Blynk.logEvent("temp_low", msg.c_str());
      }
      reportedTempLow = true;
      reportedTempHigh = false;
      Serial.println("Event: temp_low");
    }
  } else {
    // kondisi normal -> reset flag
    reportedTempHigh = false;
    reportedTempLow = false;
  }

  // ---------- Otomasi Kekeruhan / TDS ----------
  bool kondisiKuras = (ntu >= 10.0 || tdsC > 300.0);
  if (!statusKuras && kondisiKuras && tempCelsius >= 26.0 && tempCelsius <= 29.0) {
    statusKuras = true;
    digitalWrite(relayPompa_1, LOW); // Pompa 1 ON
    Serial.println("Pompa 1 ON");

    // Log trigger kuras (hanya sekali saat start proses kuras)
    if (!reportedNTUHigh) {
      if (WiFi.status() == WL_CONNECTED) {
        String msg;
        if (ntu >= 10.0 && tdsC > 300.0) {
          msg = "NTU dan TDS tinggi: NTU=" + String(ntu, 1) + ", TDS=" + String(tdsC, 1) + " - memulai proses kuras isi";
        } else if (ntu >= 10.0) {
          msg = "NTU tinggi: " + String(ntu, 1) + " - memulai proses kuras isi";
        } else {
          msg = "TDS tinggi: " + String(tdsC, 1) + " - memulai proses kuras isi";
        }
        Blynk.logEvent("ntu_high", msg.c_str());
      }
      reportedNTUHigh = true;
      Serial.println("Event: ntu_high");
    }

    timer.setTimeout(90000L, []() {
      digitalWrite(relayPompa_1, HIGH); // Pompa 1 OFF
      digitalWrite(relayPompa_2, LOW);  // Pompa 2 ON
      Serial.println("Pompa 1 OFF");
      Serial.println("Pompa 2 ON");
      timer.setTimeout(90000L, []() {
        digitalWrite(relayPompa_2, HIGH); // Pompa 2 OFF
        Serial.println("Pompa 2 OFF");
        timer.setTimeout(300000L, []() {
          statusKuras = false;
          // Setelah proses selesai, reset flag agar event bisa dikirim lagi bila diperlukan
          reportedNTUHigh = false;
          Serial.println("Kuras selesai, jeda 5 menit aktif");
        });
      });
    });
  } else if (ntu <= 10.0 && tdsC <= 300.0) {
    // jika parameter kembali normal, reset flag supaya event bisa terkirim lagi saat naik
    reportedNTUHigh = false;
  }

  // ---------- Otomasi pH ----------
  if (pHAutomationReady && !sedangJedaPH && !statusKuras && ntu < 10.0 && tempCelsius >= 26.0 && tempCelsius <= 29.0) {
    if (pH_act < 6.5) {
      digitalWrite(relayPompa_3, LOW); // pH Up ON
      digitalWrite(relayPompa_4, HIGH); // pH Down OFF
      sedangJedaPH = true;
      kirimDataBlynk();
      kirimDataSheet();
      Serial.println("menyalakan pH Up");

      // Log pH rendah
      if (!reportedPHLow) {
        if (WiFi.status() == WL_CONNECTED) {
          String msg = "pH rendah: " + String(pH_act, 2) + " - menyalakan pH Up";
          Blynk.logEvent("ph_low", msg.c_str());
        }
        reportedPHLow = true;
        reportedPHHigh = false;
        Serial.println("Event: ph_low");
      }

      timer.setTimeout(2000L, matikanPompaPH);    // Matikan pompa
      timer.setTimeout(1800000L + 300000L, []() {
        selesaikanJedaPH();
        Serial.println("Jeda otomasi selesai");
      });
    } else if (pH_act > 8.0) {
      digitalWrite(relayPompa_4, LOW); // pH Down ON
      digitalWrite(relayPompa_3, HIGH); // pH Up OFF
      sedangJedaPH = true;
      kirimDataBlynk();
      kirimDataSheet();
      Serial.println("menyalakan pH Down");

      // Log pH tinggi
      if (!reportedPHHigh) {
        if (WiFi.status() == WL_CONNECTED) {
          String msg = "pH tinggi: " + String(pH_act, 2) + " - menyalakan pH Down";
          Blynk.logEvent("ph_high", msg.c_str());
        }
        reportedPHHigh = true;
        reportedPHLow = false;
        Serial.println("Event: ph_high");
      }

      timer.setTimeout(2000L, matikanPompaPH);    // Matikan pompa
      timer.setTimeout(1800000L + 300000L, []() {
        selesaikanJedaPH();
        Serial.println("Jeda otomasi selesai");
      });
    }
  }

  // Jika pH kembali ke rentang normal, reset flag
  if (pH_act >= 6.8 && pH_act <= 8.0) {
    reportedPHHigh = false;
    reportedPHLow = false;
  }
}


// ===================== Task: Kirim Google Sheet & Blynk =====================
void kirimDataBlynk() {
  if (WiFi.status() == WL_CONNECTED) {
    Blynk.virtualWrite(V1,  tempCelsius);
    Blynk.virtualWrite(V2,  ntu);
    Blynk.virtualWrite(V3,  pH_act);
    Blynk.virtualWrite(V4,  tdsC);
    Blynk.virtualWrite(V5,  relayIsOn(relayPompa_1));
    Blynk.virtualWrite(V6,  relayIsOn(relayPompa_2));
    Blynk.virtualWrite(V7,  relayIsOn(relayPompa_3));
    Blynk.virtualWrite(V8,  relayIsOn(relayPompa_4));
    Blynk.virtualWrite(V9,  relayIsOn(Kipas));
    Blynk.virtualWrite(V10, relayIsOn(Heater));
  }
}

void kirimDataSheet(){
    String url = String(Google_script)
               + "?suhu="      + String(tempCelsius, 2)
               + "&kekeruhan=" + String(ntu,         2)
               + "&ph="        + String(pH_act,      2)
               + "&TDS="       + String(tdsC,      2)
               + "&Kuras="     + (relayIsOn(relayPompa_1) ? "ON" : "OFF")
               + "&Isi="       + (relayIsOn(relayPompa_2) ? "ON" : "OFF")
               + "&pHUp="      + (relayIsOn(relayPompa_3) ? "ON" : "OFF")
               + "&pHDown="    + (relayIsOn(relayPompa_4) ? "ON" : "OFF")
               + "&kipas="     + (relayIsOn(Kipas)        ? "ON" : "OFF")
               + "&heater="    + (relayIsOn(Heater)       ? "ON" : "OFF");

    String *pUrl = new String(url);
    BaseType_t ok = xTaskCreatePinnedToCore(
      [](void *param) {
        String *u = (String*)param;
        if (WiFi.status() == WL_CONNECTED) {
          HTTPClient http;
          http.begin(*u);
          http.setTimeout(HTTP_TIMEOUT);
          int httpCode = http.GET();
          Serial.println(httpCode > 0 ? "Data terkirim ke Google Sheet" : "Gagal kirim Google Sheet");
          http.end();
        } else {
          Serial.println("WiFi tidak terhubung, batal kirim Google Sheet");
        }
        delete u;
        vTaskDelete(NULL);
      },
      "kirimSheet",
      8192,
      pUrl,
      1,
      NULL,
      1
    );

    if (ok != pdPASS) {
      Serial.println("Gagal buat task kirimSheet");
      delete pUrl;
    }
}

// ===================== Update Tampilan LCD =====================
void updateLCD() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Tem:" + String(tempCelsius, 1) + " pH:" + String(pH_act, 1));  
  lcd.setCursor(0, 1);  
  lcd.print("NTU:" + String(ntu, 1) + " TDS:" + String(tdsC, 1));
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  ads.begin(0x48);
  ads.setGain(GAIN_TWOTHIRDS);
  ads.setDataRate(RATE_ADS1115_128SPS);

  sensors.begin();
  sensors.setResolution(12);

  lcd.init();
  lcd.backlight();
  
  // Konfigurasi pin modul daya TDS
  pinMode(TDS_POWER_PIN, OUTPUT);
  digitalWrite(TDS_POWER_PIN, LOW);
  
  pinMode(relayPompa_1, OUTPUT); digitalWrite(relayPompa_1, HIGH);
  pinMode(relayPompa_2, OUTPUT); digitalWrite(relayPompa_2, HIGH);
  pinMode(relayPompa_3, OUTPUT); digitalWrite(relayPompa_3, HIGH);
  pinMode(relayPompa_4, OUTPUT); digitalWrite(relayPompa_4, HIGH);
  pinMode(Kipas,        OUTPUT); digitalWrite(Kipas,        HIGH);
  pinMode(Heater,       OUTPUT); digitalWrite(Heater,       HIGH);

  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, password);

  xTaskCreatePinnedToCore(
    sensorTask,
    "sensorTask",
    4096,
    NULL,
    1,
    NULL,
    1
  );

  timer.setInterval(1000L, kendaliOtomasi);   // Jalankan logika kontrol
  timer.setInterval(1000L, updateLCD);       // Update LCD
  timer.setInterval(60000L, kirimDataBlynk); // Kirim data Blynk 
  timer.setInterval(2000L, kirimDataSheet); // Kirim data spreadsheet

  timer.setTimeout(300000L, []() {
    pHAutomationReady = true;
    Serial.println("Otomasi pH siap setelah 5 menit");
  });
}

void loop() {
  Blynk.run();
  timer.run();
}
