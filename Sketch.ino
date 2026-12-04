#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <stdarg.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>

/* ========================= USER CONFIGURATION ========================= */
// Wokwi provides a simulated WiFi access point called "Wokwi-GUEST" (no password).
static const char*    WIFI_SSID  = "Wokwi-GUEST";
static const char*    WIFI_PASS  = "";
static const int      WIFI_CHAN  = 6;

// Public test broker: no account needed, so no secret is stored in this file.
// For Adafruit IO or a private broker, fill MQTT_USER / MQTT_PASS locally and
// never commit them (see README, "MQTT configuration").
static const char*    MQTT_HOST  = "broker.hivemq.com";
static const uint16_t MQTT_PORT  = 1883;
static const char*    MQTT_USER  = "";   // placeholder - leave empty for public broker
static const char*    MQTT_PASS  = "";   // placeholder - leave empty for public broker

// !!! CHANGE THIS: public brokers are shared, so make the prefix unique.
// The dashboard (dashboard/config.js) must use the exact same value.
static const char*    TOPIC_BASE = "smartpatient/CHANGE_ME_unique_id";

// ---- Sampling parameters ----
constexpr uint16_t SAMPLE_MIN_S      = 5;       // high-frequency monitoring
constexpr uint16_t SAMPLE_MAX_S      = 60;      // low-frequency monitoring
constexpr uint32_t STABLE_PERIOD_MS  = 15000;   // NORMAL must hold this long before each step up
const uint16_t     STEP_TABLE[]      = {5, 10, 15, 20, 30, 45, 60};

// ---- Simulation thresholds (demo only, not clinical) ----
constexpr float HR_NORM_MIN = 60,  HR_NORM_MAX = 100;   // outside -> WARNING
constexpr float HR_CRIT_LOW = 50,  HR_CRIT_HIGH = 130;  // outside -> CRITICAL
constexpr float SPO2_NORM_MIN = 95, SPO2_CRIT = 90;
constexpr float TEMP_NORM_MAX = 37.5, TEMP_CRIT = 39.0;
constexpr float STRESS_WARN = 70, STRESS_CRIT = 90;     // percent (potentiometer 3)

// ---- Hysteresis margins: how far back inside the normal band a reading must be to LEAVE an alarm ----
constexpr float H_HR = 2, H_HR_C = 3, H_SPO2 = 1, H_SPO2_C = 2, H_TEMP = 0.2, H_TEMP_C = 0.3, H_STRESS = 5;

constexpr uint32_t SENSE_PERIOD_MS = 200;    // local monitoring rate (alarms react in <= 200 ms)
constexpr uint32_t DHT_PERIOD_MS   = 2000;   // DHT22 minimum read period
constexpr uint32_t STATUS_HEARTBEAT_MS = 1000;
/* ====================================================================== */

// ---- Pins ----
constexpr uint8_t PIN_DHT = 4, PIN_SDA = 21, PIN_SCL = 22;
constexpr uint8_t PIN_HR = 34, PIN_SPO2 = 35, PIN_STRESS = 32;
constexpr uint8_t PIN_LED_G = 25, PIN_LED_Y = 26, PIN_LED_R = 27, PIN_BUZZER = 14;
constexpr uint8_t BUZZER_LEDC_CH = 0;        // only used with Arduino-ESP32 core 2.x

// ---- Types ----
enum PatientStatus : uint8_t { ST_NORMAL = 0, ST_WARNING = 1, ST_CRITICAL = 2 };
enum OpMode : uint8_t { MODE_AUTO = 0, MODE_MANUAL = 1 };
enum EvType : uint8_t { EV_STATUS, EV_MODE_AUTO, EV_MODE_MANUAL, EV_MANUAL_INTERVAL };

struct SensorSample {            // sensorTask -> mqttTask
  uint32_t ms; int16_t hr; int16_t spo2; float temp; uint8_t stress;
  uint8_t status; uint16_t intervalS; uint8_t mode;
};
struct CtrlEvent { uint8_t type; int32_t value; };            // sensor/mqtt -> controller
struct IntervalUpdate { uint16_t intervalS; uint8_t mode; };  // controller -> sensor
struct SharedState {             // latest values for display/alert/mqtt (mutex protected)
  int16_t hr; int16_t spo2; float temp; uint8_t stress; uint8_t status;
  uint16_t intervalS; uint8_t mode; bool wifiOk; bool mqttOk;
};

// ---- Globals ----
static SharedState g;
static SemaphoreHandle_t stateMutex, oledMutex;
static QueueHandle_t sensorQueue, ctrlQueue, intervalQueue;

static DHT dht(PIN_DHT, DHT22);
static Adafruit_SSD1306 oled(128, 64, &Wire, -1);
static WiFiClient netClient;
static PubSubClient mqtt(netClient);

static char T_HR[96], T_SPO2[96], T_TEMP[96], T_STATUS[96], T_INTERVAL[96],
            T_MODE[96], T_AUTO[96], T_CMD[96], T_DEVICE[96];

#define LOG(...) Serial.printf(__VA_ARGS__)

struct Lock {                    // tiny RAII wrapper around a FreeRTOS mutex
  SemaphoreHandle_t m;
  explicit Lock(SemaphoreHandle_t mm) : m(mm) { xSemaphoreTake(m, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(m); }
};

static const char* statusName(uint8_t s) { return s == ST_CRITICAL ? "CRITICAL" : (s == ST_WARNING ? "WARNING" : "NORMAL"); }
static const char* modeName(uint8_t m)   { return m == MODE_AUTO ? "AUTO" : "MANUAL"; }

static void sendCtrl(uint8_t type, int32_t value, TickType_t wait = 0) {
  CtrlEvent ev; ev.type = type; ev.value = value;
  xQueueSend(ctrlQueue, &ev, wait);
}

/* ------------------------- Patient classification ------------------------- */
// prev is the previously reported status; it widens the alarm bands slightly
// (hysteresis) so values hovering at a threshold do not flip the status.
static PatientStatus classify(float hr, float spo2, float t, float stress, PatientStatus prev) {
  const bool inAlarm = (prev != ST_NORMAL);
  const bool inCrit  = (prev == ST_CRITICAL);

  const bool crit = spo2   <  SPO2_CRIT   + (inCrit ? H_SPO2_C : 0)
                 || hr     <  HR_CRIT_LOW + (inCrit ? H_HR_C : 0)
                 || hr     >  HR_CRIT_HIGH - (inCrit ? H_HR_C : 0)
                 || t      >  TEMP_CRIT   - (inCrit ? H_TEMP_C : 0)
                 || stress >= STRESS_CRIT - (inCrit ? H_STRESS : 0);
  if (crit) return ST_CRITICAL;

  const bool warn = spo2   <  SPO2_NORM_MIN + (inAlarm ? H_SPO2 : 0)
                 || hr     <  HR_NORM_MIN   + (inAlarm ? H_HR : 0)
                 || hr     >  HR_NORM_MAX   - (inAlarm ? H_HR : 0)
                 || t      >  TEMP_NORM_MAX - (inAlarm ? H_TEMP : 0)
                 || stress >= STRESS_WARN   - (inAlarm ? H_STRESS : 0);
  return warn ? ST_WARNING : ST_NORMAL;
}

/* ---------------------------- Task 1: Sensors ---------------------------- */
static void sensorTask(void*) {
  uint16_t intervalS = SAMPLE_MIN_S;
  uint8_t  mode = MODE_AUTO;
  uint32_t lastSample = millis() - SAMPLE_MIN_S * 1000UL;   // first sample goes out immediately
  uint32_t lastDht = millis() - DHT_PERIOD_MS;
  uint32_t lastSent = 0;
  float temp = 0;
  PatientStatus status = ST_NORMAL;
  int lastReported = -1;

  for (;;) {
    // Wait for an interval update, but never longer than SENSE_PERIOD_MS.
    // A new interval therefore takes effect immediately, with no long vTaskDelay().
    IntervalUpdate upd;
    if (xQueueReceive(intervalQueue, &upd, pdMS_TO_TICKS(SENSE_PERIOD_MS)) == pdTRUE) {
      intervalS = upd.intervalS;
      mode = upd.mode;
    }
    const uint32_t now = millis();

    if (now - lastDht >= DHT_PERIOD_MS) {
      lastDht = now;
      float t = dht.readTemperature();
      if (!isnan(t)) temp = t; else LOG("[SENS] DHT22 read failed, keeping last value\n");
    }

    const int hr     = 40 + (int)((analogRead(PIN_HR)     * 140L) / 4095);   // 40-180 BPM
    const int spo2   = 70 + (int)((analogRead(PIN_SPO2)   *  30L) / 4095);   // 70-100 %
    const int stress =      (int)((analogRead(PIN_STRESS) * 100L) / 4095);   // 0-100 %

    status = classify(hr, spo2, temp, stress, status);

    { Lock l(stateMutex);
      g.hr = hr; g.spo2 = spo2; g.temp = temp; g.stress = stress; g.status = status; }

    // Tell the controller about the status on change and once per second (heartbeat).
    if ((int)status != lastReported || now - lastSent >= STATUS_HEARTBEAT_MS) {
      CtrlEvent ev; ev.type = EV_STATUS; ev.value = status;
      if (xQueueSend(ctrlQueue, &ev, 0) == pdTRUE) { lastReported = status; lastSent = now; }
    }

    // Take a sample when the current interval has elapsed.
    // If the interval was just shortened, this fires at once.
    if (now - lastSample >= intervalS * 1000UL) {
      lastSample = now;
      SensorSample s = { now, (int16_t)hr, (int16_t)spo2, temp, (uint8_t)stress, (uint8_t)status, intervalS, mode };
      if (xQueueSend(sensorQueue, &s, 0) != pdTRUE) LOG("[SENS] sensorQueue full, sample dropped\n");
      else LOG("[SENS] sample HR=%d SpO2=%d T=%.1f stress=%d %s (interval %us)\n", hr, spo2, temp, stress, statusName(status), intervalS);
    }
  }
}

/* ---------------------- Task 2: Adaptive controller ---------------------- */
static void pushState(uint16_t intervalS, uint8_t mode) {
  { Lock l(stateMutex); g.intervalS = intervalS; g.mode = mode; }
  IntervalUpdate u = { intervalS, mode };
  xQueueOverwrite(intervalQueue, &u);            // queue length 1: always holds the latest value
}

static uint16_t nextStep(uint16_t cur) {
  for (uint16_t s : STEP_TABLE) if (s > cur) return s;
  return SAMPLE_MAX_S;
}

static void controllerTask(void*) {
  uint8_t  mode = MODE_AUTO;
  uint16_t interval = SAMPLE_MIN_S;
  PatientStatus st = ST_NORMAL;
  uint32_t stableSince = millis();
  pushState(interval, mode);

  for (;;) {
    // Timeout = time left until the next possible step up (dynamic), else 1 s.
    TickType_t wait = pdMS_TO_TICKS(1000);
    if (mode == MODE_AUTO && st == ST_NORMAL && interval < SAMPLE_MAX_S) {
      int32_t remaining = (int32_t)(stableSince + STABLE_PERIOD_MS - millis());
      wait = remaining > 0 ? pdMS_TO_TICKS(remaining) : 0;
    }

    CtrlEvent ev;
    if (xQueueReceive(ctrlQueue, &ev, wait) == pdTRUE) {
      switch (ev.type) {
        case EV_STATUS: {
          PatientStatus n = (PatientStatus)ev.value;
          if (n != st) {
            LOG("[CTRL] patient status %s -> %s\n", statusName(st), statusName(n));
            st = n;
            stableSince = millis();              // restart the stability timer
          }
          break;
        }
        case EV_MODE_AUTO:
          if (mode != MODE_AUTO) {
            mode = MODE_AUTO; stableSince = millis();
            pushState(interval, mode);
            LOG("[CTRL] mode -> AUTO\n");
          }
          break;
        case EV_MODE_MANUAL:
          if (mode != MODE_MANUAL) {
            mode = MODE_MANUAL;
            pushState(interval, mode);
            LOG("[CTRL] mode -> MANUAL\n");
          }
          break;
        case EV_MANUAL_INTERVAL:
          if (mode == MODE_MANUAL) {
            interval = (uint16_t)constrain(ev.value, (int32_t)SAMPLE_MIN_S, (int32_t)SAMPLE_MAX_S);
            pushState(interval, mode);
            LOG("[CTRL] manual interval -> %us\n", interval);
          } else {
            LOG("[CTRL] manual command ignored (AUTO mode)\n");
          }
          break;
      }
    }

    // Adaptive rule (only in AUTO; MANUAL is never overridden)
    if (mode == MODE_AUTO) {
      if (st != ST_NORMAL) {
        if (interval != SAMPLE_MIN_S) {          // abnormal or critical -> 5 s immediately
          interval = SAMPLE_MIN_S;
          pushState(interval, mode);
          LOG("[CTRL] %s -> interval 5s (immediate)\n", statusName(st));
        }
      } else if (interval < SAMPLE_MAX_S && (int32_t)(millis() - stableSince) >= (int32_t)STABLE_PERIOD_MS) {
        uint16_t n = nextStep(interval);
        LOG("[CTRL] stable %lus -> interval %us -> %us\n", (unsigned long)(STABLE_PERIOD_MS / 1000), interval, n);
        interval = n;
        stableSince = millis();                  // each step needs a fresh stable period
        pushState(interval, mode);
      }
    }
  }
}

/* ------------------------- Task 3: WiFi + MQTT ------------------------- */
static void mkTopic(char* dst, const char* leaf) { snprintf(dst, 96, "%s/%s", TOPIC_BASE, leaf); }

static void mqttCallback(char* topic, byte* payload, unsigned int len) {
  char buf[16];
  len = len > 15 ? 15 : len;
  memcpy(buf, payload, len); buf[len] = 0;

  if (strcmp(topic, T_CMD) == 0) {
    int v = atoi(buf);
    if (v >= SAMPLE_MIN_S && v <= SAMPLE_MAX_S) sendCtrl(EV_MANUAL_INTERVAL, v);
    else LOG("[MQTT] rejected out-of-range command '%s'\n", buf);
  } else if (strcmp(topic, T_AUTO) == 0) {
    bool on = !strcasecmp(buf, "ON") || !strcmp(buf, "1") || !strcasecmp(buf, "true") || !strcasecmp(buf, "AUTO");
    sendCtrl(on ? EV_MODE_AUTO : EV_MODE_MANUAL, 0);
  }
}

static void pubStr(const char* t, const char* v, bool retain = false) { mqtt.publish(t, v, retain); }
static void pubNum(const char* t, long v, bool retain = false) { char b[16]; snprintf(b, sizeof b, "%ld", v); mqtt.publish(t, b, retain); }

static void publishSample(const SensorSample& s) {
  char b[16];
  pubNum(T_SPO2, s.spo2);
  snprintf(b, sizeof b, "%.1f", s.temp); pubStr(T_TEMP, b);
  pubStr(T_STATUS, statusName(s.status), true);
  pubNum(T_INTERVAL, s.intervalS, true);
  pubStr(T_MODE, modeName(s.mode), true);
  pubNum(T_HR, s.hr);
}

static void mqttTask(void*) {
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(4);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHAN);

  uint32_t lastWifi = millis(), lastMqtt = millis() - 5000;
  int pubInterval = -1, pubMode = -1, pubStatus = -1;
  uint32_t dropped = 0;

  for (;;) {
    const bool wifiOk = (WiFi.status() == WL_CONNECTED);
    if (!wifiOk && millis() - lastWifi > 15000) {           // retry WiFi
      lastWifi = millis();
      WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHAN);
    }

    if (wifiOk && !mqtt.connected() && millis() - lastMqtt >= 5000) {   // retry MQTT every 5 s
      lastMqtt = millis();
      char cid[32]; snprintf(cid, sizeof cid, "esp32-patient-%04x", (unsigned)(esp_random() & 0xFFFF));
      const bool ok = (MQTT_USER[0] ? mqtt.connect(cid, MQTT_USER, MQTT_PASS, T_DEVICE, 1, true, "offline")
                                    : mqtt.connect(cid, nullptr, nullptr, T_DEVICE, 1, true, "offline"));
      if (ok) {
        mqtt.subscribe(T_CMD); mqtt.subscribe(T_AUTO);
        pubStr(T_DEVICE, "online", true);
        pubInterval = pubMode = pubStatus = -1;              // force state re-publish
        LOG("[MQTT] connected to %s\n", MQTT_HOST);
      } else {
        LOG("[MQTT] connect failed, rc=%d (retry in 5 s)\n", mqtt.state());
      }
    }

    const bool mqttOk = wifiOk && mqtt.connected();
    { Lock l(stateMutex); g.wifiOk = wifiOk; g.mqttOk = mqttOk; }
    if (mqttOk) mqtt.loop();

    // Wait up to 100 ms for the next sample; this is also this task's loop pacing.
    SensorSample s;
    if (xQueueReceive(sensorQueue, &s, pdMS_TO_TICKS(100)) == pdTRUE) {
      if (mqttOk) publishSample(s);
      else LOG("[MQTT] offline, sample not published (%lu dropped)\n", (unsigned long)++dropped);
    }

    // Event-driven state: alarms and interval changes must not wait for the next sample.
    if (mqtt.connected()) {
      SharedState c; { Lock l(stateMutex); c = g; }
      if (c.status != pubStatus)     { pubStr(T_STATUS, statusName(c.status), true); pubStatus = c.status; }
      if (c.intervalS != pubInterval){ pubNum(T_INTERVAL, c.intervalS, true);        pubInterval = c.intervalS; }
      if (c.mode != pubMode)         { pubStr(T_MODE, modeName(c.mode), true);       pubMode = c.mode; }
    }
  }
}

/* --------------------------- Task 4: OLED display --------------------------- */
static void oledLine(int y, const char* fmt, ...) {
  char b[28]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  oled.setCursor(0, y); oled.print(b);
}

static void drawScreen(const SharedState& s) {
  oled.clearDisplay();
  oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oledLine(0, "SMART PATIENT MONITOR");
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  oledLine(11, "Heart Rate: %3d BPM", s.hr);
  oledLine(20, "SpO2: %d %%", s.spo2);
  oledLine(29, "Temp: %.1f C", s.temp);
  oledLine(38, "Sampling: %u sec", s.intervalS);
  oledLine(47, "Mode: %s %s", modeName(s.mode), !s.wifiOk ? "WIFI:--" : (s.mqttOk ? "MQTT:OK" : "MQTT:--"));
  if (s.status == ST_CRITICAL && ((millis() / 500) % 2)) {      // blinking inverted bar when critical
    oled.fillRect(0, 55, 128, 9, SSD1306_WHITE);
    oled.setTextColor(SSD1306_BLACK);
  }
  oledLine(56, "Status: %s", statusName(s.status));
  oled.display();
}

static void displayTask(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    SharedState c; { Lock l(stateMutex); c = g; }
    { Lock l(oledMutex); drawScreen(c); }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(250));
  }
}

/* ------------------------ Task 5: LEDs and buzzer ------------------------ */
static void buzzerSet(bool on) {
  static bool cur = false;
  if (on == cur) return;
  cur = on;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  if (on) tone(PIN_BUZZER, 2000); else noTone(PIN_BUZZER);
#else
  ledcWriteTone(BUZZER_LEDC_CH, on ? 2000 : 0);
#endif
}

static void alertTask(void*) {
  for (;;) {
    uint8_t st; { Lock l(stateMutex); st = g.status; }
    digitalWrite(PIN_LED_G, st == ST_NORMAL);
    digitalWrite(PIN_LED_Y, st == ST_WARNING);
    digitalWrite(PIN_LED_R, st == ST_CRITICAL);

    bool beep = false;                            // critical: beep-beep-beep, then pause (1.5 s cycle)
    if (st == ST_CRITICAL) {
      uint32_t p = millis() % 1500;
      beep = (p < 200) || (p >= 350 && p < 550) || (p >= 700 && p < 900);
    }
    buzzerSet(beep);
    vTaskDelay(pdMS_TO_TICKS(25));
  }
}

/* --------------------------------- setup --------------------------------- */
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED_G, OUTPUT); pinMode(PIN_LED_Y, OUTPUT); pinMode(PIN_LED_R, OUTPUT);
#if !(defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcSetup(BUZZER_LEDC_CH, 2000, 8); ledcAttachPin(PIN_BUZZER, BUZZER_LEDC_CH);
#endif
  analogReadResolution(12);
  Wire.begin(PIN_SDA, PIN_SCL);
  dht.begin();

  mkTopic(T_HR, "heart_rate");           mkTopic(T_SPO2, "spo2");
  mkTopic(T_TEMP, "body_temperature");   mkTopic(T_STATUS, "patient_status");
  mkTopic(T_INTERVAL, "sampling_interval"); mkTopic(T_MODE, "sampling_mode");
  mkTopic(T_AUTO, "automatic_mode");     mkTopic(T_CMD, "doctor_sampling_command");
  mkTopic(T_DEVICE, "device_status");

  stateMutex = xSemaphoreCreateMutex();
  oledMutex  = xSemaphoreCreateMutex();
  sensorQueue   = xQueueCreate(10, sizeof(SensorSample));
  ctrlQueue     = xQueueCreate(16, sizeof(CtrlEvent));
  intervalQueue = xQueueCreate(1,  sizeof(IntervalUpdate));
  memset(&g, 0, sizeof g);
  g.intervalS = SAMPLE_MIN_S; g.mode = MODE_AUTO;

  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    LOG("SSD1306 init failed - check I2C wiring (SDA=21, SCL=22)\n");
  } else {
    Lock l(oledMutex);
    oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 0);  oled.print("SMART PATIENT MONITOR");
    oled.setCursor(0, 20); oled.print("Adaptive sampling");
    oled.setCursor(0, 32); oled.print("SIMULATED VALUES ONLY");
    oled.setCursor(0, 44); oled.print("Starting...");
    oled.display();
  }

  //                      function         name      stack  arg  prio  handle core
  xTaskCreatePinnedToCore(alertTask,      "alert",   2048, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(sensorTask,     "sensor",  4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(controllerTask, "ctrl",    4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(mqttTask,       "mqtt",    8192, NULL, 2, NULL, 0);   // core 0 next to the WiFi stack
  xTaskCreatePinnedToCore(displayTask,    "display", 4096, NULL, 1, NULL, 1);
  LOG("Tasks started. Topic base: %s\n", TOPIC_BASE);
}

void loop() {
  vTaskDelete(NULL);  
}
