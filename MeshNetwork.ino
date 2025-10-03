/*
 * Heltec WiFi LoRa 32 V3 Firmware with Mesh Network, Offline Web Interface, and Logo Display
 * - LoRa-based mesh network with PING/PONG/HELLO messages, multi-hop routing, node discovery, and inactive node removal
 * - Displays logo from nit_logo_rotated_180deg.h on boot, with active/inactive symbols for node status
 * - WiFi AP and web server for node name setting, message sending, and status display
 * - Automatic deep sleep after 5 minutes of inactivity
 * - Fully offline web interface with inline CSS (no CDNs)
 * - Removed GPIO0 interrupt functionality
 * - Added debugging for user message sending/receiving
 * 
 * Based on original code by Aaron.Lee from HelTec Automation, Chengdu, China
 * https://heltec.org
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LoRaWan_APP.h>
#include <Wire.h>
#include "HT_SSD1306Wire.h"
#include "nit_logo_rotated_180deg.h"

#define RF_FREQUENCY                                433000000 // Hz
#define TX_OUTPUT_POWER                             18        // dBm
#define LORA_BANDWIDTH                              0         // [0: 125 kHz]
#define LORA_SPREADING_FACTOR                       12        // [SF7..SF12]
#define LORA_CODINGRATE                             1         // [1: 4/5]
#define LORA_PREAMBLE_LENGTH                        8
#define LORA_SYMBOL_TIMEOUT                         0
#define LORA_FIX_LENGTH_PAYLOAD_ON                  false
#define LORA_IQ_INVERSION_ON                        false
#define BUFFER_SIZE                                 240       // For mesh messages

char txpacket[BUFFER_SIZE];
char rxpacket[BUFFER_SIZE];

SSD1306Wire factory_display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);
WebServer server(80);

static RadioEvents_t RadioEvents;
void OnTxDone();
void OnTxTimeout();
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);

typedef enum { LOWPOWER, STATE_RX, STATE_TX } States_t;
States_t state;

int txCount = 0, rxCount = 0;
int16_t Rssi, rxSize;
bool receiveFlag = false;
String nodeName = "Node_" + String(random(1000)); // Unique default node name

// Structure for node info with last seen timestamp
struct NodeInfo {
  String name;
  unsigned long lastSeen;
};

NodeInfo nodeList[10];
int nodeCount = 0;
String receivedMessages = "";

// Power-saving variables
unsigned long lastActivityTime = 0;
const unsigned long INACTIVITY_TIMEOUT = 300000; // 5 minutes in milliseconds
bool deepSleepFlag = false;

// Mesh network variables
struct Message {
  String from;
  String to;
  String id;
  int hops;
  String body;
  unsigned long timestamp;
};

const int MAX_HOPS = 3;
const int MAX_RECENT = 20;
const unsigned long PING_INTERVAL = 60000; // Ping every 30 seconds
const unsigned long NODE_TIMEOUT = 120000; // 2 minutes timeout for inactive nodes
String recentMessagesFrom[MAX_RECENT];
String recentMessagesID[MAX_RECENT];
int recentIndex = 0;
unsigned long lastPingTime = 0;
unsigned long lastCleanupTime = 0;

// Factory test variables
String packet = "waiting lora data!";
String show_lora = "lora data show";

void VextON() {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
  Serial.println("Vext powered ON for OLED");
}

void VextOFF() {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, HIGH);
  Serial.println("Vext powered OFF");
}

void OnTxDone() {
  Serial.println("TX Done");
  state = STATE_RX;
}

void OnTxTimeout() {
  Radio.Sleep();
  Serial.println("TX Timeout");
  state = STATE_TX;
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  rxCount++;
  Rssi = rssi;
  rxSize = size;
  memcpy(rxpacket, payload, size);
  rxpacket[size] = '\0';
  receiveFlag = true;
  Radio.Sleep();
  Serial.printf("Received: %s with RSSI %d, length %d\n", rxpacket, Rssi, rxSize);
  state = STATE_TX;
}

void lora_init() {
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  RadioEvents.TxDone = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone = OnRxDone;
  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE, LORA_PREAMBLE_LENGTH,
                    LORA_FIX_LENGTH_PAYLOAD_ON, true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH, LORA_SYMBOL_TIMEOUT,
                    LORA_FIX_LENGTH_PAYLOAD_ON, 0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
  state = STATE_RX;
}

void safeSendPacket(const char* packet) {
  size_t len = strnlen(packet, BUFFER_SIZE - 1);
  if (len == BUFFER_SIZE - 1) {
    Serial.println("Warning: Packet too long or not null-terminated");
    return;
  }
  // Ensure radio is ready
  if (state != STATE_RX) {
    Serial.println("Waiting for radio to be ready...");
    while (state != STATE_RX) {
      Radio.IrqProcess();
      delay(10);
    }
  }
  Serial.printf("Sending packet: %s\n", packet);
  Radio.Send((uint8_t *)packet, len);
  txCount++;
}

void sendPing() {
  String pingMsg = nodeName + ";ALL;" + String(millis()) + ";0;PING";
  if (pingMsg.length() >= BUFFER_SIZE - 1) {
    Serial.println("Warning: Ping message too long");
    return;
  }
  pingMsg.toCharArray(txpacket, BUFFER_SIZE);
  txpacket[pingMsg.length()] = '\0';
  safeSendPacket(txpacket);
  storeMessageID(nodeName, String(millis()));
  Serial.println("Sent PING to all nodes");
  factory_display.clear();
  factory_display.drawString(0, 0, "Sent PING");
  factory_display.drawString(0, 10, "Known: " + String(nodeCount));
  factory_display.display();
  Serial.println("OLED: Displayed PING sent");
  digitalWrite(LED, HIGH);
  delay(100);
  digitalWrite(LED, LOW);
}

bool isDuplicate(String from, String id) {
  for (int i = 0; i < MAX_RECENT; i++) {
    if (recentMessagesFrom[i] == from && recentMessagesID[i] == id) return true;
  }
  return false;
}

void storeMessageID(String from, String id) {
  recentMessagesFrom[recentIndex] = from;
  recentMessagesID[recentIndex] = id;
  recentIndex = (recentIndex + 1) % MAX_RECENT;
}

void updateKnownNodes(String newNode, unsigned long timestamp) {
  bool known = false;
  for (int i = 0; i < nodeCount; i++) {
    if (nodeList[i].name == newNode) {
      nodeList[i].lastSeen = timestamp;
      known = true;
      break;
    }
  }
  if (!known && nodeCount < 10 && newNode != nodeName) {
    nodeList[nodeCount].name = newNode;
    nodeList[nodeCount].lastSeen = timestamp;
    nodeCount++;
    factory_display.clear();
    factory_display.drawString(0, 0, "New Node:");
    factory_display.drawString(0, 10, newNode);
    factory_display.display();
    Serial.println("OLED: Displayed new node: " + newNode);
    delay(2000);
    digitalWrite(LED, HIGH);
    delay(100);
    digitalWrite(LED, LOW);
  }
}

void cleanupInactiveNodes() {
  unsigned long currentTime = millis();
  int i = 0;
  while (i < nodeCount) {
    if (currentTime - nodeList[i].lastSeen > NODE_TIMEOUT && nodeList[i].name != nodeName) {
      Serial.println("Removing inactive node: " + nodeList[i].name);
      for (int j = i; j < nodeCount - 1; j++) {
        nodeList[j] = nodeList[j + 1];
      }
      nodeCount--;
      factory_display.clear();
      factory_display.drawString(0, 0, "Removed:");
      factory_display.drawString(0, 10, nodeList[i].name);
      factory_display.display();
      Serial.println("OLED: Displayed removed node: " + nodeList[i].name);
      delay(2000);
    } else {
      i++;
    }
  }
}

void handleRoot() {
  String html = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<title>Networker Dashboard</title>";
  html += "<style>";
  html += "body { font-family: Arial, sans-serif; margin: 0; padding: 20px; background: #f4f4f9; transition: background-color 0.3s, color 0.3s; }";
  html += ".dark-mode { background: #2c3e50; color: #ecf0f1; }";
  html += ".dark-mode .form-container, .dark-mode .status-container, .dark-mode .nodes-container, .dark-mode .messages-container { background: #34495e; color: #ecf0f1; }";
  html += ".dark-mode .button { background: #2980b9; }";
  html += ".dark-mode .node, .dark-mode .message { background: #3d566e; }";
  html += ".container { max-width: 800px; margin: auto; }";
  html += "header { background: linear-gradient(to right, #3498db, #8e44ad); color: white; padding: 20px; border-radius: 8px; text-align: center; margin-bottom: 20px; }";
  html += "h1 { font-size: 2em; margin: 0; }";
  html += "h2 { font-size: 1.5em; margin-bottom: 10px; }";
  html += ".form-container, .status-container, .nodes-container, .messages-container { background: white; padding: 20px; border-radius: 8px; box-shadow: 0 2px 10px rgba(0,0,0,0.1); margin-bottom: 20px; }";
  html += "label { display: block; margin-bottom: 8px; font-weight: bold; }";
  html += "input, select, textarea { width: 100%; padding: 10px; margin-bottom: 10px; border: 1px solid #ddd; border-radius: 4px; box-sizing: border-box; }";
  html += "input:focus, select:focus, textarea:focus { outline: none; border-color: #3498db; }";
  html += ".button { display: inline-block; padding: 10px 20px; background: #3498db; color: white; border: none; border-radius: 4px; cursor: pointer; transition: background 0.3s, transform 0.2s; text-align: center; }";
  html += ".button:hover { background: #2980b9; transform: scale(1.05); }";
  html += ".status-container p { margin: 0; }";
  html += ".nodes-container, .messages-container { border: 1px solid #ddd; border-radius: 4px; }";
  html += ".node, .message { background: #f9f9f9; padding: 10px; margin: 5px; border-radius: 4px; transition: transform 0.2s; }";
  html += ".node:hover, .message:hover { transform: scale(1.02); }";
  html += ".node .status-dot { display: inline-block; width: 8px; height: 8px; background: #2ecc71; border-radius: 50%; margin-right: 8px; }";
  html += ".nodes, .messages { max-height: 300px; overflow-y: auto; padding: 10px; }";
  html += ".spinner { display: none; margin-left: 8px; font-size: 0.8em; animation: spin 1s linear infinite; }";
  html += ".sending .spinner { display: inline-block; }";
  html += "@keyframes spin { 0% { transform: rotate(0deg); } 100% { transform: rotate(360deg); } }";
  html += "</style></head><body>";
  html += "<div class='container'>";
  html += "<header><h1>Networker Node: " + nodeName + "</h1>";
  html += "<button id='themeToggle' class='button'>Toggle Dark Mode</button></header>";

  html += "<div class='form-container'>";
  html += "<h2>Node Settings</h2>";
  html += "<label for='nodeName'>Node Name:</label>";
  html += "<input id='nodeName' value='" + nodeName + "' placeholder='Enter node name'>";
  html += "<button type='button' onclick='updateNodeName()' class='button'>Update</button>";
  html += "</div>";

  html += "<div class='form-container'>";
  html += "<h2>Send Message</h2>";
  html += "<label for='targetNode'>Send to:</label>";
  html += "<select id='targetNode'>";
  for (int i = 0; i < nodeCount; i++) html += "<option value='" + nodeList[i].name + "'>" + nodeList[i].name + "</option>";
  html += "</select>";
  html += "<label for='messageContent'>Message:</label>";
  html += "<textarea id='messageContent' rows='4' placeholder='Type your message'></textarea>";
  html += "<button type='button' onclick='sendMessage()' class='button'>Send <span class='spinner'>⏳</span></button>";
  html += "</div>";

  html += "<div class='status-container'>";
  html += "<h2>Status</h2>";
  html += "<p>Sent: <strong>" + String(txCount) + "</strong>, Received: <strong>" + String(rxCount) + "</strong></p>";
  html += "</div>";

  html += "<div class='nodes-container'>";
  html += "<h2>Known Nodes</h2>";
  html += "<div class='nodes' id='nodes'>";
  for (int i = 0; i < nodeCount; i++) {
    html += "<div class='node'><span class='status-dot'></span>" + nodeList[i].name + "</div>";
  }
  html += "</div></div>";

  html += "<div class='messages-container'>";
  html += "<h2>Messages</h2>";
  html += "<div class='messages' id='messages'>";
  int lastIndex = receivedMessages.length();
  for (int i = receivedMessages.lastIndexOf('\n', lastIndex - 1); i >= 0 && receivedMessages.length() > 0; i = receivedMessages.lastIndexOf('\n', i - 1)) {
    String msg = receivedMessages.substring(i + 1, lastIndex);
    if (msg.length() > 0) html += "<div class='message'>" + msg + "</div>";
    lastIndex = i;
  }
  html += "</div></div>";

  html += "<script>";
  html += "function updateNodeName() {";
  html += "  fetch('/setName?name=' + encodeURIComponent(document.getElementById('nodeName').value)).then(() => location.reload())";
  html += "    .catch(err => console.error('Failed to update name:', err));";
  html += "}";
  html += "function sendMessage() {";
  html += "  const btn = event.target;";
  html += "  btn.classList.add('sending');";
  html += "  const to = document.getElementById('targetNode').value;";
  html += "  const content = document.getElementById('messageContent').value;";
  html += "  if (!to || !content) {";
  html += "    alert('Please select a target and enter a message');";
  html += "    btn.classList.remove('sending');";
  html += "    return;";
  html += "  }";
  html += "  const formData = new FormData();";
  html += "  formData.append('to', to);";
  html += "  formData.append('msg', content);";
  html += "  fetch('/send', { method: 'POST', body: formData })";
  html += "    .then(response => {";
  html += "      if (!response.ok) throw new Error('Failed to send message: ' + response.status);";
  html += "      document.getElementById('messageContent').value = '';";
  html += "      btn.classList.remove('sending');";
  html += "    })";
  html += "    .catch(err => {";
  html += "      console.error('Send error:', err);";
  html += "      alert('Failed to send message: ' + err.message);";
  html += "      btn.classList.remove('sending');";
  html += "    });";
  html += "}";
  html += "setInterval(() => {";
  html += "  fetch('/update').then(r => r.text()).then(data => {";
  html += "    const [nodes, messages] = data.split('NODESEP');";
  html += "    document.getElementById('nodes').innerHTML = nodes;";
  html += "    document.getElementById('messages').innerHTML = messages;";
  html += "  }).catch(err => console.error('Update error:', err));";
  html += "}, 5000);";
  html += "document.getElementById('themeToggle').addEventListener('click', () => {";
  html += "  document.body.classList.toggle('dark-mode');";
  html += "  const isDark = document.body.classList.contains('dark-mode');";
  html += "  document.getElementById('themeToggle').innerHTML = isDark ? 'Toggle Light Mode' : 'Toggle Dark Mode';";
  html += "});";
  html += "</script></body></html>";
  server.send(200, "text/html", html);
}

void handleSetName() {
  if (server.hasArg("name")) {
    nodeName = server.arg("name");
    factory_display.clear();
    factory_display.drawString(0, 0, "Name: " + nodeName);
    factory_display.display();
    Serial.println("OLED: Displayed new node name: " + nodeName);
  } else {
    Serial.println("Error: No 'name' argument in /setName request");
  }
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleSend() {
  Serial.println("handleSend: Received request");
  if (server.hasArg("to") && server.hasArg("msg")) {
    String dest = server.arg("to");
    String msg = server.arg("msg");
    Serial.printf("handleSend: to=%s, msg=%s\n", dest.c_str(), msg.c_str());
    String id = String(millis());
    String payload = nodeName + ";" + dest + ";" + id + ";0;" + msg;
    Serial.printf("handleSend: Constructed payload: %s\n", payload.c_str());
    if (payload.length() >= BUFFER_SIZE - 1) {
      Serial.println("Warning: Message too long");
      server.send(400, "text/plain", "Message too long");
      return;
    }
    payload.toCharArray(txpacket, BUFFER_SIZE);
    txpacket[payload.length()] = '\0';
    safeSendPacket(txpacket);
    storeMessageID(nodeName, id);
    factory_display.clear();
    factory_display.drawString(0, 0, "Sent to " + dest);
    factory_display.drawString(0, 10, msg.substring(0, 16));
    factory_display.display();
    Serial.println("OLED: Displayed sent message to " + dest);
    digitalWrite(LED, HIGH);
    delay(100);
    digitalWrite(LED, LOW);
  } else {
    Serial.println("Error: Missing 'to' or 'msg' arguments in /send request");
    server.send(400, "text/plain", "Missing parameters");
    return;
  }
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void handleUpdate() {
  String nodesHtml = "";
  String messagesHtml = "";
  for (int i = 0; i < nodeCount; i++) {
    nodesHtml += "<div class='node'><span class='status-dot'></span>" + nodeList[i].name + "</div>";
  }
  int lastIndex = receivedMessages.length();
  for (int i = receivedMessages.lastIndexOf('\n', lastIndex - 1); i >= 0 && receivedMessages.length() > 0; i = receivedMessages.lastIndexOf('\n', i - 1)) {
    String msg = receivedMessages.substring(i + 1, lastIndex);
    if (msg.length() > 0) {
      messagesHtml += "<div class='message'>" + msg + "</div>";
    }
    lastIndex = i;
  }
  server.send(200, "text/html", nodesHtml + "NODESEP" + messagesHtml);
}

void WIFISetUp() {
  WiFi.mode(WIFI_AP);
  uint64_t chipid = ESP.getEfuseMac();
  char ssid[32];
  snprintf(ssid, sizeof(ssid), "Networker_%04X", (uint16_t)(chipid >> 32));
  WiFi.softAP(ssid, "12345678");
  IPAddress IP = WiFi.softAPIP();
  Serial.print("AP IP address: ");
  Serial.println(IP);
  factory_display.clear();
  factory_display.drawString(0, 0, "WiFi AP: " + String(ssid));
  factory_display.drawString(0, 10, "IP: " + IP.toString());
  factory_display.display();
  Serial.println("OLED: Displayed WiFi AP info");
  delay(2000);
}

void WIFIScan(unsigned int value) {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  for (unsigned int i = 0; i < value; i++) {
    factory_display.clear();
    factory_display.drawString(0, 0, "Scan start...");
    factory_display.display();
    Serial.println("OLED: Displayed WiFi scan start");
    int n = WiFi.scanNetworks();
    factory_display.clear();
    factory_display.drawString(0, 0, "Scan done");
    factory_display.display();
    Serial.println("OLED: Displayed WiFi scan done");
    delay(500);
    factory_display.clear();
    if (n == 0) {
      factory_display.drawString(0, 0, "No networks found");
    } else {
      factory_display.drawString(0, 0, String(n) + " nets found:");
      for (int j = 0; j < n && j < 4; j++) {
        factory_display.drawString(0, (j + 1) * 10, WiFi.SSID(j).substring(0, 12) + " (" + WiFi.RSSI(j) + ")");
      }
    }
    factory_display.display();
    Serial.println("OLED: Displayed WiFi scan results");
    delay(2000);
  }
  WIFISetUp();
}

void setup() {
  Serial.begin(115200);
  VextON();
  delay(100);
  factory_display.init();
  factory_display.clear();
  factory_display.drawXbm(32, 0, logo_width, logo_height, (const unsigned char *)logo_bits);
  factory_display.display();
  Serial.println("OLED: Displayed logo");
  delay(3000);

  factory_display.clear();
  factory_display.drawString(0, 0, "Booting...");
  factory_display.drawString(0, 10, nodeName);
  factory_display.display();
  Serial.println("OLED: Displayed boot message");
  delay(2000);

  WIFISetUp();
  server.on("/", handleRoot);
  server.on("/setName", handleSetName);
  server.on("/send", HTTP_POST, handleSend); // Specify POST method
  server.on("/update", handleUpdate);
  server.begin();

  WIFIScan(1);

  uint64_t chipid = ESP.getEfuseMac();
  Serial.printf("ESP32ChipID=%04X%08X\n", (uint16_t)(chipid >> 32), (uint32_t)chipid);

  lora_init();

  nodeList[nodeCount].name = nodeName;
  nodeList[nodeCount].lastSeen = millis();
  nodeCount++;

  String hello = nodeName + ";ALL;" + String(millis()) + ";0;HELLO";
  if (hello.length() < BUFFER_SIZE - 1) {
    hello.toCharArray(txpacket, BUFFER_SIZE);
    txpacket[hello.length()] = '\0';
    safeSendPacket(txpacket);
    storeMessageID(nodeName, String(millis()));
    factory_display.clear();
    factory_display.drawString(0, 0, "Sent HELLO");
    factory_display.display();
    Serial.println("OLED: Displayed HELLO sent");
    digitalWrite(LED, HIGH);
    delay(100);
    digitalWrite(LED, LOW);
  }

  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);

  lastActivityTime = millis();
  factory_display.clear();
  factory_display.drawString(0, 0, "Node: " + nodeName);
  factory_display.drawString(0, 10, "Waiting...");
  factory_display.display();
  Serial.println("OLED: Displayed waiting message");
}

void loop() {
  server.handleClient();
  if (server.client()) {
    lastActivityTime = millis();
  }

  if (deepSleepFlag) {
    VextOFF();
    Radio.Sleep();
    SPI.end();
    pinMode(RADIO_DIO_1, ANALOG);
    pinMode(RADIO_NSS, ANALOG);
    pinMode(RADIO_RESET, ANALOG);
    pinMode(RADIO_BUSY, ANALOG);
    pinMode(LORA_CLK, ANALOG);
    pinMode(LORA_MISO, ANALOG);
    pinMode(LORA_MOSI, ANALOG);
    esp_sleep_enable_timer_wakeup(600 * 1000 * (uint64_t)1000);
    esp_deep_sleep_start();
  }

  unsigned long currentTime = millis();
  if (currentTime - lastPingTime >= PING_INTERVAL) {
    sendPing();
    lastPingTime = currentTime;
  }

  if (currentTime - lastCleanupTime >= 30000) {
    cleanupInactiveNodes();
    lastCleanupTime = currentTime;
  }

  if (currentTime - lastActivityTime >= INACTIVITY_TIMEOUT) {
    Serial.println("No activity for 5 minutes, entering deep sleep");
    factory_display.clear();
    factory_display.drawString(0, 0, "Deep Sleep");
    factory_display.display();
    Serial.println("OLED: Displayed deep sleep message");
    delay(1000);
    deepSleepFlag = true;
  }

  if (receiveFlag) {
    lastActivityTime = millis();
    receiveFlag = false;
    String pkt = String(rxpacket);
    Serial.printf("Processing received packet: %s\n", pkt.c_str());
    Message m;
    int p1 = pkt.indexOf(';');
    int p2 = pkt.indexOf(';', p1 + 1);
    int p3 = pkt.indexOf(';', p2 + 1);
    int p4 = pkt.indexOf(';', p3 + 1);

    digitalWrite(LED, HIGH);
    delay(50);
    digitalWrite(LED, LOW);

    if (p1 < 0 || p2 < 0 || p3 < 0 || p4 < 0) {
      Serial.println("Invalid packet format, treating as legacy");
      packet = "R_data: " + pkt;
      String packSize = "R_Size: " + String(rxSize) + " R_rssi: " + String(Rssi);
      String send_num = "send num: " + String(txCount);
      factory_display.clear();
      factory_display.drawString(0, 0, show_lora);
      factory_display.drawString(0, 10, packet.substring(0, 16));
      factory_display.drawString(0, 20, packSize);
      factory_display.drawString(0, 30, send_num);
      factory_display.display();
      Serial.println("OLED: Displayed legacy packet");
      if ((rxCount % 2) == 0) {
        digitalWrite(LED, HIGH);
        delay(100);
        digitalWrite(LED, LOW);
      }
    } else {
      m.from = pkt.substring(0, p1);
      m.to = pkt.substring(p1 + 1, p2);
      m.id = pkt.substring(p2 + 1, p3);
      m.hops = pkt.substring(p3 + 1, p4).toInt();
      m.body = pkt.substring(p4 + 1);
      m.timestamp = millis();
      Serial.printf("Parsed packet: from=%s, to=%s, id=%s, hops=%d, body=%s\n", 
                    m.from.c_str(), m.to.c_str(), m.id.c_str(), m.hops, m.body.c_str());

      if (isDuplicate(m.from, m.id)) {
        Serial.println("Duplicate packet, discarding");
        return;
      }
      storeMessageID(m.from, m.id);

      updateKnownNodes(m.from, m.timestamp);

      if (m.body == "PING") {
        String pongMsg = nodeName + ";" + m.from + ";" + String(millis()) + ";0;PONG";
        if (pongMsg.length() < BUFFER_SIZE - 1) {
          pongMsg.toCharArray(txpacket, BUFFER_SIZE);
          txpacket[pongMsg.length()] = '\0';
          safeSendPacket(txpacket);
          Serial.println("Sent PONG to " + m.from);
          factory_display.clear();
          factory_display.drawString(0, 0, "Sent PONG to");
          factory_display.drawString(0, 10, m.from);
          factory_display.display();
          Serial.println("OLED: Displayed PONG sent");
          delay(2000);
        }
      } else if (m.body == "HELLO") {
        if (m.hops < MAX_HOPS) {
          String forwardHello = m.from + ";ALL;" + m.id + ";" + String(m.hops + 1) + ";HELLO";
          if (forwardHello.length() < BUFFER_SIZE - 1) {
            forwardHello.toCharArray(txpacket, BUFFER_SIZE);
            txpacket[forwardHello.length()] = '\0';
            safeSendPacket(txpacket);
            factory_display.clear();
            factory_display.drawString(0, 0, "Forwarded HELLO");
            factory_display.drawString(0, 10, "From: " + m.from);
            factory_display.display();
            Serial.println("OLED: Displayed forwarded HELLO");
            delay(2000);
          }
        }
      } else if (m.to == nodeName || m.to == "ALL") {
        String timeStr = String(m.timestamp / 1000) + "s";
        receivedMessages = "[" + timeStr + "] From: " + m.from + " (RSSI: " + String(Rssi) + " dBm)\n" + m.body + "\n\n" + receivedMessages;
        factory_display.clear();
        factory_display.drawString(0, 0, "From: " + m.from);
        factory_display.drawString(0, 10, m.body.substring(0, 16));
        factory_display.drawString(0, 20, "RSSI: " + String(Rssi));
        factory_display.display();
        Serial.println("OLED: Displayed received message from " + m.from);
        digitalWrite(LED, HIGH);
        delay(200);
        digitalWrite(LED, LOW);
      }

      if (m.from != nodeName && m.hops < MAX_HOPS && m.body != "PONG") {
        String forward = m.from + ";" + m.to + ";" + m.id + ";" + String(m.hops + 1) + ";" + m.body;
        if (forward.length() < BUFFER_SIZE - 1) {
          forward.toCharArray(txpacket, BUFFER_SIZE);
          txpacket[forward.length()] = '\0';
          safeSendPacket(txpacket);
          factory_display.clear();
          factory_display.drawString(0, 0, "Forwarded to");
          factory_display.drawString(0, 10, m.to);
          factory_display.display();
          Serial.println("OLED: Displayed forwarded message");
          delay(2000);
        }
      }
    }
  }

  switch (state) {
    case STATE_TX:
      state = STATE_RX;
      break;
    case STATE_RX:
      Radio.Rx(0);
      state = LOWPOWER;
      break;
    case LOWPOWER:
      Radio.IrqProcess();
      break;
  }
}