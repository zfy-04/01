#include <WiFiS3.h>
#include <SoftwareSerial.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

char ssid[] = "LoRa_Gateway_R4";
char pass[] = "12345678";

// SoftwareSerial 与 RP2040-LoRa 模块通信，UNO R4 负责开 AP 和网页展示
SoftwareSerial loRaSerial(2, 3); // RX=2, TX=3
WiFiServer server(80);

// 网关当前缓存的一份节点数据
struct NodeData {
  bool valid;
  char type[8];
  char nodeID[8];
  unsigned long seq;
  unsigned long uptimeS;
  float temp;
  float humi;
  float uv;
  float light;
  float press;
  float elev;
  uint8_t alarm;
  uint8_t status;
  unsigned long lastRxMs;
  char raw[180];
};

NodeData node = {false, "ENV", "--", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, "Waiting for data..."};

// 串口逐字节接收缓存，按换行符切分一整帧
static char inputLine[200];
static size_t inputPos = 0;

// 调试开关：为 true 时会打印更多串口收发细节
static const bool DEBUG_LORA = true;

// 将十六进制字符转换为数值，用于解析校验和
static uint8_t fromHexChar(char c) {
  if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
  c = (char)toupper((unsigned char)c);
  if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
  return 0xFF;
}

// 解析两位十六进制字符串，例如 "AB" -> 0xAB
static bool parseHexByte(const char *s, uint8_t &value) {
  uint8_t hi = fromHexChar(s[0]);
  uint8_t lo = fromHexChar(s[1]);
  if (hi == 0xFF || lo == 0xFF) return false;
  value = (uint8_t)((hi << 4) | lo);
  return true;
}

// 与节点端一致的 XOR 校验算法
static uint8_t calcXorChecksum(const char *payload) {
  uint8_t cs = 0;
  while (*payload) {
    cs ^= (uint8_t)(*payload);
    payload++;
  }
  return cs;
}

// 将告警数值转成网页上可读的文本
static const char *alarmText(uint8_t alarm) {
  switch (alarm) {
    case 0: return "NORMAL";
    case 1: return "SUSPECT";
    case 2: return "WARNING";
    case 3: return "CRITICAL";
    default: return "UNKNOWN";
  }
}

// 90 秒内收到过该节点数据，就视为在线
static bool isNodeOnline() {
  if (!node.valid) return false;
  return (millis() - node.lastRxMs) <= 90000UL;
}

// 解析 ENV 业务报文字段，并写入网关当前缓存
static bool parseEnvPayload(char *payload) {
  char *fields[12];
  int count = 0;

  char *token = strtok(payload, ",");
  while (token != NULL && count < 12) {
    fields[count++] = token;
    token = strtok(NULL, ",");
  }

  if (count != 12) {
    if (DEBUG_LORA) {
      Serial.print("ENV field count mismatch: ");
      Serial.println(count);
    }
    return false;
  }

  if (strcmp(fields[0], "ENV") != 0) {
    if (DEBUG_LORA) {
      Serial.print("Unsupported packet type: ");
      Serial.println(fields[0]);
    }
    return false;
  }

  strncpy(node.type, fields[0], sizeof(node.type) - 1);
  node.type[sizeof(node.type) - 1] = '\0';

  strncpy(node.nodeID, fields[1], sizeof(node.nodeID) - 1);
  node.nodeID[sizeof(node.nodeID) - 1] = '\0';

  node.seq = strtoul(fields[2], NULL, 10);
  node.uptimeS = strtoul(fields[3], NULL, 10);
  node.temp = (float)atof(fields[4]);
  node.humi = (float)atof(fields[5]);
  node.uv = (float)atof(fields[6]);
  node.light = (float)atof(fields[7]);
  node.press = (float)atof(fields[8]);
  node.elev = (float)atof(fields[9]);
  node.alarm = (uint8_t)strtoul(fields[10], NULL, 10);
  node.status = (uint8_t)strtoul(fields[11], NULL, 10);
  node.lastRxMs = millis();
  node.valid = true;

  if (DEBUG_LORA) {
    Serial.print("Parsed ENV from node ");
    Serial.print(node.nodeID);
    Serial.print(", seq=");
    Serial.println(node.seq);
  }

  return true;
}

// 解析一整帧 LoRa 文本报文：$payload*CS
static bool parseFrame(char *frame) {
  // 某些串口桥接输出会在业务报文前附带前缀，例如：
  // "732b: $ENV,01,...*5B"
  // 这里主动截取第一个 '$' 开始的内容，兼容这类前缀。
  char *start = strchr(frame, '$');
  if (start != NULL && start != frame) {
    if (DEBUG_LORA) {
      Serial.print("Trim prefix: ");
      Serial.println(frame);
      Serial.print("Use payload frame: ");
      Serial.println(start);
    }
    frame = start;
  }

  if (DEBUG_LORA) {
    Serial.print("Frame in: ");
    Serial.println(frame);
  }

  if (frame[0] != '$') {
    if (DEBUG_LORA) {
      Serial.println("Frame rejected: missing '$'");
    }
    return false;
  }

  char *star = strchr(frame, '*');
  if (star == NULL) {
    if (DEBUG_LORA) {
      Serial.println("Frame rejected: missing '*'");
    }
    return false;
  }

  if (strlen(star + 1) < 2) {
    if (DEBUG_LORA) {
      Serial.println("Frame rejected: checksum too short");
    }
    return false;
  }

  uint8_t recvCs = 0;
  if (!parseHexByte(star + 1, recvCs)) {
    if (DEBUG_LORA) {
      Serial.println("Frame rejected: checksum is not hex");
    }
    return false;
  }

  *star = '\0';
  char *payload = frame + 1;

  uint8_t calcCs = calcXorChecksum(payload);
  if (DEBUG_LORA) {
    Serial.print("Payload: ");
    Serial.println(payload);
    Serial.print("Checksum recv=0x");
    if (recvCs < 16) Serial.print('0');
    Serial.print(recvCs, HEX);
    Serial.print(", calc=0x");
    if (calcCs < 16) Serial.print('0');
    Serial.println(calcCs, HEX);
  }

  if (calcCs != recvCs) {
    if (DEBUG_LORA) {
      Serial.println("Frame rejected: checksum mismatch");
    }
    return false;
  }

  char payloadCopy[180];
  strncpy(payloadCopy, payload, sizeof(payloadCopy) - 1);
  payloadCopy[sizeof(payloadCopy) - 1] = '\0';

  strncpy(node.raw, frame, sizeof(node.raw) - 1);
  node.raw[sizeof(node.raw) - 1] = '\0';

  return parseEnvPayload(payloadCopy);
}

// 从 LoRa 串口逐字节收数据，收到换行后再做整帧解析和校验
static void handleLoRaSerial() {
  while (loRaSerial.available()) {
    char c = (char)loRaSerial.read();

    if (DEBUG_LORA) {
      Serial.print("RX char: ");
      if (c == '\n') {
        Serial.println("\\n");
      } else if (c == '\r') {
        Serial.println("\\r");
      } else {
        Serial.println(c);
      }
    }

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      inputLine[inputPos] = '\0';

      if (inputPos > 0) {
        char frameCopy[200];
        strncpy(frameCopy, inputLine, sizeof(frameCopy) - 1);
        frameCopy[sizeof(frameCopy) - 1] = '\0';

        if (parseFrame(frameCopy)) {
          Serial.print("Valid frame: ");
          Serial.println(inputLine);
        } else {
          Serial.print("Invalid frame: ");
          Serial.println(inputLine);
        }
      } else if (DEBUG_LORA) {
        Serial.println("Empty line received");
      }

      inputPos = 0;
      continue;
    }

    if (inputPos < sizeof(inputLine) - 1) {
      inputLine[inputPos++] = c;
    } else {
      if (DEBUG_LORA) {
        Serial.println("Frame buffer overflow, drop current frame");
      }
      inputPos = 0;
    }
  }
}

// 提供给网页脚本轮询的 JSON 接口
static void sendJsonData(WiFiClient &client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json; charset=utf-8");
  client.println("Connection: close");
  client.println();

  client.print("{");
  client.print("\"ok\":");
  client.print(node.valid ? "true" : "false");
  client.print(",\"online\":");
  client.print(isNodeOnline() ? "true" : "false");
  client.print(",\"id\":\"");
  client.print(node.nodeID);
  client.print("\",\"seq\":");
  client.print(node.seq);
  client.print(",\"up\":");
  client.print(node.uptimeS);
  client.print(",\"t\":");
  client.print(node.temp, 1);
  client.print(",\"h\":");
  client.print(node.humi, 1);
  client.print(",\"u\":");
  client.print(node.uv, 2);
  client.print(",\"l\":");
  client.print(node.light, 0);
  client.print(",\"p\":");
  client.print(node.press, 1);
  client.print(",\"e\":");
  client.print(node.elev, 1);
  client.print(",\"alarm\":");
  client.print(node.alarm);
  client.print(",\"status\":");
  client.print(node.status);
  client.print("}");
}

// 返回主网页，页面通过定时 fetch('/data') 自动刷新
static void sendMainPage(WiFiClient &client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-type:text/html; charset=utf-8");
  client.println("Connection: close");
  client.println();

  client.print("<!DOCTYPE html><html><head>");
  client.print("<meta name='viewport' content='width=device-width, initial-scale=1.0'>");
  client.print("<title>LoRa Gateway</title>");
  client.print("<style>");
  client.print("body{background:#0b1220;color:#e8eefc;font-family:sans-serif;margin:0;padding:18px;}");
  client.print(".container{max-width:560px;margin:0 auto;}");
  client.print(".hero{background:linear-gradient(135deg,#15213a,#0f172a);padding:18px;border-radius:16px;margin-bottom:16px;border:1px solid #22304f;}");
  client.print(".hero h2{margin:0 0 8px 0;font-size:22px;}");
  client.print(".sub{font-size:13px;color:#9fb0d1;}");
  client.print(".grid{display:grid;grid-template-columns:1fr;gap:12px;}");
  client.print(".item{background:#111a2e;padding:16px;border-radius:14px;display:flex;justify-content:space-between;align-items:center;border-left:5px solid #334155;}");
  client.print(".label{font-size:14px;color:#9fb0d1;}");
  client.print(".val{font-size:20px;font-weight:bold;font-family:monospace;}");
  client.print(".c-t{border-color:#ff7043;}.c-h{border-color:#26c6da;}.c-u{border-color:#ffd54f;}.c-l{border-color:#66bb6a;}.c-p{border-color:#ab47bc;}.c-e{border-color:#8d6e63;}.c-a{border-color:#ef5350;}.c-s{border-color:#5c6bc0;}");
  client.print(".badge{display:inline-block;padding:4px 10px;border-radius:999px;font-size:12px;font-weight:bold;}");
  client.print(".on{background:#163b2b;color:#7df0a7;}.off{background:#3b1b1b;color:#ff9b9b;}");
  client.print("</style></head><body>");

  client.print("<div class='container'>");
  client.print("<div class='hero'>");
  client.print("<h2>Environment Gateway</h2>");
  client.print("<div id='meta' class='sub'>Node ID: ");
  client.print(node.nodeID);
  client.print(" | Seq: ");
  client.print(node.seq);
  client.print(" | Uptime: ");
  client.print(node.uptimeS);
  client.print(" s</div>");
  client.print("<div style='margin-top:10px;'>");
  client.print("<span id='online' class='badge ");
  client.print(isNodeOnline() ? "on" : "off");
  client.print("'>");
  client.print(isNodeOnline() ? "Node Online" : "Node Offline");
  client.print("</span></div></div>");

  client.print("<div class='grid'>");
  client.print("<div class='item c-t'><span class='label'>Temperature</span><span id='t' class='val'>");
  if (node.valid) client.print(node.temp, 1); else client.print("--");
  client.print(" C</span></div>");

  client.print("<div class='item c-h'><span class='label'>Humidity</span><span id='h' class='val'>");
  if (node.valid) client.print(node.humi, 1); else client.print("--");
  client.print(" %</span></div>");

  client.print("<div class='item c-u'><span class='label'>UV</span><span id='u' class='val'>");
  if (node.valid) client.print(node.uv, 2); else client.print("--");
  client.print("</span></div>");

  client.print("<div class='item c-l'><span class='label'>Light</span><span id='l' class='val'>");
  if (node.valid) client.print(node.light, 0); else client.print("--");
  client.print(" lx</span></div>");

  client.print("<div class='item c-p'><span class='label'>Pressure</span><span id='p' class='val'>");
  if (node.valid) client.print(node.press, 1); else client.print("--");
  client.print(" hPa</span></div>");

  client.print("<div class='item c-e'><span class='label'>Elevation</span><span id='e' class='val'>");
  if (node.valid) client.print(node.elev, 1); else client.print("--");
  client.print(" m</span></div>");

  client.print("<div class='item c-a'><span class='label'>Alarm</span><span id='alarm' class='val'>");
  client.print(alarmText(node.alarm));
  client.print("</span></div>");

  client.print("<div class='item c-s'><span class='label'>Sensor Status</span><span id='status' class='val'>");
  client.print(node.status);
  client.print("</span></div>");
  client.print("</div>");

  client.print("<p style='font-size:12px;color:#7184ab;text-align:center;margin-top:18px;'>Page refreshes every 3 seconds</p>");

  client.print("<script>");
  client.print("function alarmText(v){if(v===0)return 'NORMAL';if(v===1)return 'SUSPECT';if(v===2)return 'WARNING';if(v===3)return 'CRITICAL';return 'UNKNOWN';}");
  client.print("setInterval(function(){");
  client.print("fetch('/data').then(function(r){return r.json();}).then(function(d){");
  client.print("document.getElementById('t').innerText=(d.ok?Number(d.t).toFixed(1):'--')+' C';");
  client.print("document.getElementById('h').innerText=(d.ok?Number(d.h).toFixed(1):'--')+' %';");
  client.print("document.getElementById('u').innerText=d.ok?Number(d.u).toFixed(2):'--';");
  client.print("document.getElementById('l').innerText=(d.ok?Number(d.l).toFixed(0):'--')+' lx';");
  client.print("document.getElementById('p').innerText=(d.ok?Number(d.p).toFixed(1):'--')+' hPa';");
  client.print("document.getElementById('e').innerText=(d.ok?Number(d.e).toFixed(1):'--')+' m';");
  client.print("document.getElementById('alarm').innerText=alarmText(d.alarm);");
  client.print("document.getElementById('status').innerText=d.status;");
  client.print("document.getElementById('meta').innerText='Node ID: '+d.id+' | Seq: '+d.seq+' | Uptime: '+d.up+' s';");
  client.print("var online=document.getElementById('online');");
  client.print("if(d.online){online.innerText='Node Online';online.className='badge on';}else{online.innerText='Node Offline';online.className='badge off';}");
  client.print("}).catch(function(){});");
  client.print("},3000);");
  client.print("</script>");

  client.print("</div></body></html>");
}

void setup() {
  // 开启串口调试、LoRa 串口和 WiFi AP
  Serial.begin(115200);
  loRaSerial.begin(9600);

  if (WiFi.beginAP(ssid, pass) != WL_AP_LISTENING) {
    while (true) {
      delay(1000);
    }
  }

  server.begin();
  Serial.println("AP ready: 192.168.4.1");
  Serial.println("Gateway debug enabled, waiting for LoRa data...");
}

void loop() {
  // 先处理节点上报的数据，再处理浏览器请求
  handleLoRaSerial();

  WiFiClient client = server.available();
  if (client) {
    String request = "";
    unsigned long start = millis();

    while (client.connected() && millis() - start < 1000) {
      if (client.available()) {
        char c = client.read();
        request += c;
        if (c == '\n') {
          if (request.indexOf("GET /data") != -1) {
            sendJsonData(client);
          } else {
            sendMainPage(client);
          }
          break;
        }
      }
    }

    delay(1);
    client.stop();
  }
}
