#include "DFRobot_EnvironmentalSensor.h"
#include <HardwareSerial.h>
#include <math.h>

#define LORA_NODE_ID "01"
#define LORA_TX_PIN 35
#define LORA_RX_PIN 36
#define LORA_BAUD 9600

#define SENSOR_RX_PIN 18
#define SENSOR_TX_PIN 17
#define SENSOR_BAUD 9600

#define SEND_INTERVAL_MS 30000UL

HardwareSerial LORA(2);
DFRobot_EnvironmentalSensor environment(SEN050X_DEFAULT_DEVICE_ADDRESS, &Serial1);

static uint32_t g_seq = 0;
static unsigned long g_lastSendMs = 0;

enum AlarmState : uint8_t {
  ALARM_NORMAL = 0,
  ALARM_SUSPECT = 1,
  ALARM_WARNING = 2,
  ALARM_CRITICAL = 3
};

struct EnvData {
  float tempC;
  float humidity;
  float uv;
  float light;
  float pressure;
  float elevation;
};

static uint8_t calcXorChecksum(const char *payload) {
  uint8_t cs = 0;
  while (*payload) {
    cs ^= (uint8_t)(*payload);
    payload++;
  }
  return cs;
}

static bool isValidReading(const EnvData &data) {
  if (isnan(data.tempC) || data.tempC < -40.0f || data.tempC > 85.0f) return false;
  if (isnan(data.humidity) || data.humidity < 0.0f || data.humidity > 100.0f) return false;
  if (isnan(data.uv) || data.uv < 0.0f) return false;
  if (isnan(data.light) || data.light < 0.0f) return false;
  if (isnan(data.pressure) || data.pressure < 300.0f || data.pressure > 1200.0f) return false;
  if (isnan(data.elevation) || data.elevation < -500.0f || data.elevation > 10000.0f) return false;
  return true;
}

static bool readEnvironmentData(EnvData &data) {
  data.tempC = environment.getTemperature(TEMP_C);
  data.humidity = environment.getHumidity();
  data.uv = environment.getUltravioletIntensity();
  data.light = environment.getLuminousIntensity();
  data.pressure = environment.getAtmospherePressure(HPA);
  data.elevation = environment.getElevation();

  return isValidReading(data);
}

static uint8_t buildSensorStatus(bool readOk) {
  uint8_t status = 0;
  if (!readOk) {
    status |= 0x01;
  }
  return status;
}

static uint8_t evaluateAlarmState(const EnvData &data) {
  if (data.tempC >= 50.0f) {
    return ALARM_SUSPECT;
  }
  return ALARM_NORMAL;
}

static void sendEnvironmentFrame(const EnvData &data, uint8_t alarmState, uint8_t sensorStatus) {
  char payload[160];
  char frame[176];

  uint32_t seq = ++g_seq;
  uint32_t uptimeS = millis() / 1000UL;

  snprintf(
    payload,
    sizeof(payload),
    "ENV,%s,%lu,%lu,%.1f,%.1f,%.2f,%.0f,%.1f,%.1f,%u,%u",
    LORA_NODE_ID,
    (unsigned long)seq,
    (unsigned long)uptimeS,
    data.tempC,
    data.humidity,
    data.uv,
    data.light,
    data.pressure,
    data.elevation,
    alarmState,
    sensorStatus
  );

  uint8_t checksum = calcXorChecksum(payload);
  snprintf(frame, sizeof(frame), "$%s*%02X", payload, checksum);

  LORA.print(frame);
  LORA.print('\n');

  Serial.print("Send to LoRa: ");
  Serial.println(frame);
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(SENSOR_BAUD, SERIAL_8N1, SENSOR_RX_PIN, SENSOR_TX_PIN);
  LORA.begin(LORA_BAUD, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);

  delay(100);

  Serial.println("Initializing SEN0501 sensor...");

  int retryCount = 0;
  while (environment.begin() != 0) {
    retryCount++;
    Serial.print("Sensor init failed, retrying... (");
    Serial.print(retryCount);
    Serial.println(")");

    if (retryCount >= 5) {
      Serial.println("Sensor init failed too many times, check wiring.");
      while (1) {
        delay(1000);
      }
    }

    delay(500);
  }

  Serial.println("Sensor init OK");
}

void loop() {
  unsigned long now = millis();

  if (now - g_lastSendMs >= SEND_INTERVAL_MS) {
    g_lastSendMs = now;

    EnvData data;
    bool readOk = readEnvironmentData(data);
    uint8_t sensorStatus = buildSensorStatus(readOk);

    if (readOk) {
      uint8_t alarmState = evaluateAlarmState(data);
      sendEnvironmentFrame(data, alarmState, sensorStatus);
    } else {
      Serial.println("Invalid sensor data, skip sending this round.");
    }
  }

  // Future expansion:
  // 1. GPS polling
  // 2. Smoke sensor sampling
  // 3. Downlink command handling
}
