#include "DFRobot_EnvironmentalSensor.h"
#include <HardwareSerial.h>
#include <math.h>

#define LORA_NODE_ID "02"
#define LORA_TX_PIN 35
#define LORA_RX_PIN 36
#define LORA_BAUD 9600

#define SENSOR_RX_PIN 18
#define SENSOR_TX_PIN 17
#define SENSOR_BAUD 9600

// 环境数据正常上报周期：30 秒
#define SEND_INTERVAL_MS 30000UL
// 节点 2 启动后首次发送延迟：20 秒，便于与节点 1 错峰
#define INITIAL_SEND_DELAY_MS 20000UL

// UART2 连接 RP2040-LoRa，Serial1 连接环境传感器
HardwareSerial LORA(2);
DFRobot_EnvironmentalSensor environment(SEN050X_DEFAULT_DEVICE_ADDRESS, &Serial1);

// 报文序号和发送时间戳，用于非阻塞定时发送
static uint32_t g_seq = 0;
static unsigned long g_lastSendMs = 0;
static bool g_firstSendDone = false;

// 预留的告警等级，后续可直接扩展烟雾/火情逻辑
enum AlarmState : uint8_t {
  ALARM_NORMAL = 0,
  ALARM_SUSPECT = 1,
  ALARM_WARNING = 2,
  ALARM_CRITICAL = 3
};

// 当前节点采集到的一组环境数据
struct EnvData {
  float tempC;
  float humidity;
  float uv;
  float light;
  float pressure;
  float elevation;
};

static bool isFiniteValue(float value) {
  return !isnan(value) && !isinf(value);
}

// 计算 payload 的 XOR 校验和，网关收到后会用同样方法校验
static uint8_t calcXorChecksum(const char *payload) {
  uint8_t cs = 0;
  while (*payload) {
    cs ^= (uint8_t)(*payload);
    payload++;
  }
  return cs;
}

// 核心字段必须合法；非核心字段异常时回退为 0，避免整包丢弃
static bool validateAndNormalizeData(EnvData &data) {
  bool coreOk = true;

  if (!isFiniteValue(data.tempC) || data.tempC < -40.0f || data.tempC > 85.0f) {
    Serial.print("Invalid temperature: ");
    Serial.println(data.tempC);
    coreOk = false;
  }

  if (!isFiniteValue(data.humidity) || data.humidity < 0.0f || data.humidity > 100.0f) {
    Serial.print("Invalid humidity: ");
    Serial.println(data.humidity);
    coreOk = false;
  }

  if (!isFiniteValue(data.pressure) || data.pressure < 300.0f || data.pressure > 1200.0f) {
    Serial.print("Invalid pressure: ");
    Serial.println(data.pressure);
    coreOk = false;
  }

  if (!isFiniteValue(data.uv) || data.uv < 0.0f) {
    Serial.print("Invalid UV, fallback to 0: ");
    Serial.println(data.uv);
    data.uv = 0.0f;
  }

  if (!isFiniteValue(data.light) || data.light < 0.0f) {
    Serial.print("Invalid light, fallback to 0: ");
    Serial.println(data.light);
    data.light = 0.0f;
  }

  if (!isFiniteValue(data.elevation) || data.elevation < -500.0f || data.elevation > 10000.0f) {
    Serial.print("Invalid elevation, fallback to 0: ");
    Serial.println(data.elevation);
    data.elevation = 0.0f;
  }

  return coreOk;
}

// 从传感器读取一组数据，并打印调试信息方便定位异常字段
static bool readEnvironmentData(EnvData &data) {
  data.tempC = environment.getTemperature(TEMP_C);
  data.humidity = environment.getHumidity();
  data.uv = environment.getUltravioletIntensity();
  data.light = environment.getLuminousIntensity();
  data.pressure = environment.getAtmospherePressure(HPA);
  data.elevation = environment.getElevation();

  Serial.print("temp="); Serial.println(data.tempC);
  Serial.print("humidity="); Serial.println(data.humidity);
  Serial.print("uv="); Serial.println(data.uv);
  Serial.print("light="); Serial.println(data.light);
  Serial.print("pressure="); Serial.println(data.pressure);
  Serial.print("elevation="); Serial.println(data.elevation);

  return validateAndNormalizeData(data);
}

// 传感器状态位，bit0 表示本轮读取失败
static uint8_t buildSensorStatus(bool readOk) {
  uint8_t status = 0;
  if (!readOk) {
    status |= 0x01;
  }
  return status;
}

// 第一版先用简单温度阈值做本地预警占位
static uint8_t evaluateAlarmState(const EnvData &data) {
  if (data.tempC >= 50.0f) {
    return ALARM_SUSPECT;
  }
  return ALARM_NORMAL;
}

// 将环境数据打包成 $ENV,...*CS\n 文本报文发送给 LoRa 模块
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
  // Serial: USB 调试串口；Serial1: 传感器串口；LORA(UART2): LoRa 串口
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
  Serial.println("Node 02 first send delay: 20s");
}

void loop() {
  unsigned long now = millis();
  unsigned long targetInterval = g_firstSendDone ? SEND_INTERVAL_MS : INITIAL_SEND_DELAY_MS;

  // 非阻塞定时采集和发送，便于后面继续加入 GPS、烟雾等任务
  if (now - g_lastSendMs >= targetInterval) {
    g_lastSendMs = now;
    g_firstSendDone = true;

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

  // 预留扩展：
  // 1. GPS 轮询
  // 2. 烟雾传感器采样
  // 3. 下行命令处理
}
