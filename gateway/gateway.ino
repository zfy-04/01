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
};

NodeData nodes[2] = {
  {false, "ENV", "01", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
  {false, "ENV", "02", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}
};

static char inputLine[200];
static size_t inputPos = 0;
static const bool DEBUG_LORA = true;

static uint8_t fromHexChar(char c) {
  if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
  c = (char)toupper((unsigned char)c);
  if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
  return 0xFF;
}

static bool parseHexByte(const char *s, uint8_t &value) {
  uint8_t hi = fromHexChar(s[0]);
  uint8_t lo = fromHexChar(s[1]);
  if (hi == 0xFF || lo == 0xFF) return false;
  value = (uint8_t)((hi << 4) | lo);
  return true;
}

static uint8_t calcXorChecksum(const char *payload) {
  uint8_t cs = 0;
  while (*payload) {
    cs ^= (uint8_t)(*payload);
    payload++;
  }
  return cs;
}

static const char *alarmText(uint8_t alarm) {
  switch (alarm) {
    case 0: return "正常";
    case 1: return "疑似";
    case 2: return "预警";
    case 3: return "严重";
    default: return "未知";
  }
}

static NodeData *findNodeById(const char *nodeID) {
  for (int i = 0; i < 2; i++) {
    if (strcmp(nodes[i].nodeID, nodeID) == 0) {
      return &nodes[i];
    }
  }
  return NULL;
}

static bool isNodeOnline(const NodeData &node) {
  if (!node.valid) return false;
  return (millis() - node.lastRxMs) <= 90000UL;
}

static bool getQueryValue(const String &request, const char *key, char *out, size_t outSize) {
  String pattern = String(key) + "=";
  int start = request.indexOf(pattern);
  if (start < 0) return false;

  start += pattern.length();
  int end = request.indexOf(' ', start);
  if (end < 0) end = request.length();

  String value = request.substring(start, end);
  int amp = value.indexOf('&');
  if (amp >= 0) value = value.substring(0, amp);
  if (value.length() == 0) return false;

  strncpy(out, value.c_str(), outSize - 1);
  out[outSize - 1] = '\0';
  return true;
}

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

  NodeData *node = findNodeById(fields[1]);
  if (node == NULL) {
    if (DEBUG_LORA) {
      Serial.print("Unknown node id: ");
      Serial.println(fields[1]);
    }
    return false;
  }

  strncpy(node->type, fields[0], sizeof(node->type) - 1);
  node->type[sizeof(node->type) - 1] = '\0';
  strncpy(node->nodeID, fields[1], sizeof(node->nodeID) - 1);
  node->nodeID[sizeof(node->nodeID) - 1] = '\0';
  node->seq = strtoul(fields[2], NULL, 10);
  node->uptimeS = strtoul(fields[3], NULL, 10);
  node->temp = (float)atof(fields[4]);
  node->humi = (float)atof(fields[5]);
  node->uv = (float)atof(fields[6]);
  node->light = (float)atof(fields[7]);
  node->press = (float)atof(fields[8]);
  node->elev = (float)atof(fields[9]);
  node->alarm = (uint8_t)strtoul(fields[10], NULL, 10);
  node->status = (uint8_t)strtoul(fields[11], NULL, 10);
  node->lastRxMs = millis();
  node->valid = true;

  if (DEBUG_LORA) {
    Serial.print("Parsed ENV from node ");
    Serial.print(node->nodeID);
    Serial.print(", seq=");
    Serial.println(node->seq);
  }

  return true;
}

static bool parseFrame(char *frame) {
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
    if (DEBUG_LORA) Serial.println("Frame rejected: missing '$'");
    return false;
  }

  char *star = strchr(frame, '*');
  if (star == NULL) {
    if (DEBUG_LORA) Serial.println("Frame rejected: missing '*'");
    return false;
  }

  if (strlen(star + 1) < 2) {
    if (DEBUG_LORA) Serial.println("Frame rejected: checksum too short");
    return false;
  }

  uint8_t recvCs = 0;
  if (!parseHexByte(star + 1, recvCs)) {
    if (DEBUG_LORA) Serial.println("Frame rejected: checksum is not hex");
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
    if (DEBUG_LORA) Serial.println("Frame rejected: checksum mismatch");
    return false;
  }

  char payloadCopy[180];
  strncpy(payloadCopy, payload, sizeof(payloadCopy) - 1);
  payloadCopy[sizeof(payloadCopy) - 1] = '\0';
  return parseEnvPayload(payloadCopy);
}

static void handleLoRaSerial() {
  while (loRaSerial.available()) {
    char c = (char)loRaSerial.read();

    if (DEBUG_LORA) {
      Serial.print("RX char: ");
      if (c == '\n') Serial.println("\\n");
      else if (c == '\r') Serial.println("\\r");
      else Serial.println(c);
    }

    if (c == '\r') continue;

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
      if (DEBUG_LORA) Serial.println("Frame buffer overflow, drop current frame");
      inputPos = 0;
    }
  }
}

static void sendNodeJson(WiFiClient &client, const NodeData &node) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json; charset=utf-8");
  client.println("Connection: close");
  client.println();

  client.print("{");
  client.print("\"ok\":");
  client.print(node.valid ? "true" : "false");
  client.print(",\"online\":");
  client.print(isNodeOnline(node) ? "true" : "false");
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

static void sendHomePage(WiFiClient &client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-type:text/html; charset=utf-8");
  client.println("Connection: close");
  client.println();

  client.print("<!DOCTYPE html><html><head>");
  client.print("<meta name='viewport' content='width=device-width, initial-scale=1.0'>");
  client.print("<title>环境监测网关</title>");
  client.print("<style>");
  client.print("body{background:#0b1220;color:#e8eefc;font-family:sans-serif;margin:0;padding:18px;}");
  client.print(".container{max-width:560px;margin:0 auto;}");
  client.print(".hero{background:linear-gradient(135deg,#15213a,#0f172a);padding:18px;border-radius:16px;margin-bottom:16px;border:1px solid #22304f;}");
  client.print(".hero h2{margin:0 0 8px 0;font-size:24px;}");
  client.print(".sub{font-size:13px;color:#9fb0d1;}");
  client.print(".card{display:block;text-decoration:none;background:#111a2e;padding:18px;border-radius:16px;margin:14px 0;border:1px solid #22304f;color:#e8eefc;}");
  client.print(".title{font-size:20px;font-weight:bold;margin-bottom:8px;}");
  client.print(".meta{font-size:13px;color:#9fb0d1;}");
  client.print(".badge{display:inline-block;padding:4px 10px;border-radius:999px;font-size:12px;font-weight:bold;margin-top:10px;}");
  client.print(".on{background:#163b2b;color:#7df0a7;}.off{background:#3b1b1b;color:#ff9b9b;}");
  client.print("</style></head><body>");

  client.print("<div class='container'>");
  client.print("<div class='hero'><h2>环境监测网关</h2><div class='sub'>请选择要查看的节点</div></div>");

  for (int i = 0; i < 2; i++) {
    NodeData &node = nodes[i];
    bool online = isNodeOnline(node);
    client.print("<a class='card' href='/node?id=");
    client.print(node.nodeID);
    client.print("'>");
    client.print("<div class='title'>节点 <span id='title-");
    client.print(node.nodeID);
    client.print("'>");
    client.print(node.nodeID);
    client.print("</span></div>");
    client.print("<div class='meta' id='meta-");
    client.print(node.nodeID);
    client.print("'>序号: ");
    client.print(node.seq);
    client.print(" | 报警: ");
    client.print(alarmText(node.alarm));
    client.print("</div>");
    client.print("<div class='meta' id='reading-");
    client.print(node.nodeID);
    client.print("'>");
    if (node.valid) {
      client.print("温度: ");
      client.print(node.temp, 1);
      client.print(" C | 湿度: ");
      client.print(node.humi, 1);
      client.print(" %");
    } else {
      client.print("等待数据...");
    }
    client.print("</div>");
    client.print("<span id='badge-");
    client.print(node.nodeID);
    client.print("' class='badge ");
    client.print(online ? "on" : "off");
    client.print("'>");
    client.print(online ? "在线" : "离线");
    client.print("</span>");
    client.print("</a>");
  }

  client.print("<script>");
  client.print("function alarmText(v){if(v===0)return '正常';if(v===1)return '疑似';if(v===2)return '预警';if(v===3)return '严重';return '未知';}");
  client.print("function updateNodeCard(id,d){");
  client.print("document.getElementById('meta-'+id).innerText='序号: '+d.seq+' | 报警: '+alarmText(d.alarm);");
  client.print("document.getElementById('reading-'+id).innerText=d.ok?('温度: '+Number(d.t).toFixed(1)+' C | 湿度: '+Number(d.h).toFixed(1)+' %'):'等待数据...';");
  client.print("var badge=document.getElementById('badge-'+id);");
  client.print("if(d.online){badge.innerText='在线';badge.className='badge on';}else{badge.innerText='离线';badge.className='badge off';}");
  client.print("}");
  client.print("function pollNode(id){fetch('/data?id='+id).then(function(r){return r.json();}).then(function(d){updateNodeCard(id,d);}).catch(function(){});}");
  client.print("setInterval(function(){pollNode('01');pollNode('02');},1000);");
  client.print("</script>");

  client.print("</div></body></html>");
}

static void sendNodePage(WiFiClient &client, const NodeData &node) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-type:text/html; charset=utf-8");
  client.println("Connection: close");
  client.println();

  client.print("<!DOCTYPE html><html><head>");
  client.print("<meta name='viewport' content='width=device-width, initial-scale=1.0'>");
  client.print("<title>节点详情</title>");
  client.print("<style>");
  client.print("body{background:#0b1220;color:#e8eefc;font-family:sans-serif;margin:0;padding:18px;}");
  client.print(".container{max-width:560px;margin:0 auto;}");
  client.print(".top{display:flex;justify-content:space-between;align-items:center;margin-bottom:16px;}");
  client.print(".back{color:#7dd3fc;text-decoration:none;font-size:14px;}");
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
  client.print("<div class='top'><a class='back' href='/'>返回首页</a></div>");
  client.print("<div class='hero'>");
  client.print("<h2>节点 ");
  client.print(node.nodeID);
  client.print("</h2>");
  client.print("<div id='meta' class='sub'>序号: ");
  client.print(node.seq);
  client.print(" | 运行时间: ");
  client.print(node.uptimeS);
  client.print(" s</div>");
  client.print("<div style='margin-top:10px;'><span id='online' class='badge ");
  client.print(isNodeOnline(node) ? "on" : "off");
  client.print("'>");
  client.print(isNodeOnline(node) ? "在线" : "离线");
  client.print("</span></div>");
  client.print("</div>");

  client.print("<div class='grid'>");
  client.print("<div class='item c-t'><span class='label'>温度</span><span id='t' class='val'>");
  if (node.valid) client.print(node.temp, 1); else client.print("--");
  client.print(" C</span></div>");
  client.print("<div class='item c-h'><span class='label'>湿度</span><span id='h' class='val'>");
  if (node.valid) client.print(node.humi, 1); else client.print("--");
  client.print(" %</span></div>");
  client.print("<div class='item c-u'><span class='label'>紫外线</span><span id='u' class='val'>");
  if (node.valid) client.print(node.uv, 2); else client.print("--");
  client.print("</span></div>");
  client.print("<div class='item c-l'><span class='label'>光照</span><span id='l' class='val'>");
  if (node.valid) client.print(node.light, 0); else client.print("--");
  client.print(" lx</span></div>");
  client.print("<div class='item c-p'><span class='label'>气压</span><span id='p' class='val'>");
  if (node.valid) client.print(node.press, 1); else client.print("--");
  client.print(" hPa</span></div>");
  client.print("<div class='item c-e'><span class='label'>海拔</span><span id='e' class='val'>");
  if (node.valid) client.print(node.elev, 1); else client.print("--");
  client.print(" m</span></div>");
  client.print("<div class='item c-a'><span class='label'>报警状态</span><span id='alarm' class='val'>");
  client.print(alarmText(node.alarm));
  client.print("</span></div>");
  client.print("<div class='item c-s'><span class='label'>传感器状态</span><span id='status' class='val'>");
  client.print(node.status);
  client.print("</span></div>");
  client.print("</div>");

  client.print("<p style='font-size:12px;color:#7184ab;text-align:center;margin-top:18px;'>检测到新数据后会自动更新</p>");
  client.print("<script>");
  client.print("var nodeId='");
  client.print(node.nodeID);
  client.print("';var lastSeq=-1;");
  client.print("function alarmText(v){if(v===0)return '正常';if(v===1)return '疑似';if(v===2)return '预警';if(v===3)return '严重';return '未知';}");
  client.print("function applyData(d){");
  client.print("document.getElementById('t').innerText=(d.ok?Number(d.t).toFixed(1):'--')+' C';");
  client.print("document.getElementById('h').innerText=(d.ok?Number(d.h).toFixed(1):'--')+' %';");
  client.print("document.getElementById('u').innerText=d.ok?Number(d.u).toFixed(2):'--';");
  client.print("document.getElementById('l').innerText=(d.ok?Number(d.l).toFixed(0):'--')+' lx';");
  client.print("document.getElementById('p').innerText=(d.ok?Number(d.p).toFixed(1):'--')+' hPa';");
  client.print("document.getElementById('e').innerText=(d.ok?Number(d.e).toFixed(1):'--')+' m';");
  client.print("document.getElementById('alarm').innerText=alarmText(d.alarm);");
  client.print("document.getElementById('status').innerText=d.status;");
  client.print("document.getElementById('meta').innerText='序号: '+d.seq+' | 运行时间: '+d.up+' s';");
  client.print("var online=document.getElementById('online');");
  client.print("if(d.online){online.innerText='在线';online.className='badge on';}else{online.innerText='离线';online.className='badge off';}");
  client.print("lastSeq=d.seq;}");
  client.print("setInterval(function(){fetch('/data?id='+nodeId).then(function(r){return r.json();}).then(function(d){if(d.seq!==lastSeq){applyData(d);}}).catch(function(){});},1000);");
  client.print("</script>");
  client.print("</div></body></html>");
}

static void sendNotFound(WiFiClient &client) {
  client.println("HTTP/1.1 404 Not Found");
  client.println("Content-Type: text/plain; charset=utf-8");
  client.println("Connection: close");
  client.println();
  client.println("未找到页面");
}

void setup() {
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
          char nodeId[8];

          if (request.indexOf("GET /data?id=") != -1 && getQueryValue(request, "id", nodeId, sizeof(nodeId))) {
            NodeData *node = findNodeById(nodeId);
            if (node != NULL) sendNodeJson(client, *node);
            else sendNotFound(client);
          } else if (request.indexOf("GET /node?id=") != -1 && getQueryValue(request, "id", nodeId, sizeof(nodeId))) {
            NodeData *node = findNodeById(nodeId);
            if (node != NULL) sendNodePage(client, *node);
            else sendNotFound(client);
          } else if (request.indexOf("GET / ") != -1) {
            sendHomePage(client);
          } else {
            sendNotFound(client);
          }
          break;
        }
      }
    }

    delay(1);
    client.stop();
  }
}
