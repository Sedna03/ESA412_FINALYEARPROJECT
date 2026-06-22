#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <WebSocketsServer.h>

#ifndef WIFI_SSID
#define WIFI_SSID "Raspberry Pi"
#endif

#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD "03061312087"
#endif

#ifndef STM32_SERIAL_BAUD
#define STM32_SERIAL_BAUD 460800
#endif

#ifndef TCP_PORT
#define TCP_PORT 8080
#endif

#ifndef WS_PORT
#define WS_PORT 8081
#endif

namespace {
constexpr uint8_t kMaxTcpClients = 4;
constexpr size_t kSerialChunkSize = 256;
constexpr uint32_t kWifiRetryMs = 5000;
constexpr uint32_t kStatusPrintMs = 2000;
constexpr uint32_t kStaConnectTimeoutMs = 15000;
constexpr uint32_t kConfigMagic = 0x46595033UL;  // "FYP3"
constexpr uint8_t kConfigVersion = 1;
constexpr size_t kEepromSize = 256;
constexpr char kDefaultApSsid[] = "STM32_LIDAR_MAP";
constexpr char kDefaultApPassword[] = "12345678";
constexpr uint8_t kDefaultApChannel = 5;

enum class ConfigWifiMode : uint8_t {
  Sta = 0,
  Ap = 1,
};

enum class RuntimeWifiMode : uint8_t {
  Sta,
  Ap,
  FallbackAp,
};

struct WifiConfig {
  uint32_t magic;
  uint8_t version;
  uint8_t mode;
  char apSsid[33];
  char apPassword[65];
  uint8_t apChannel;
  char staSsid[33];
  char staPassword[65];
  uint32_t checksum;
};

WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClients[kMaxTcpClients];
ESP8266WebServer httpServer(80);
WebSocketsServer webSocket(WS_PORT);

WifiConfig wifiConfig;
RuntimeWifiMode runtimeWifiMode = RuntimeWifiMode::FallbackAp;
uint8_t serialBuffer[kSerialChunkSize];
uint8_t bridgeBuffer[kSerialChunkSize];
size_t bridgeBufferLen = 0;
String cfgLine;
uint8_t cfgPrefixMatch = 0;
bool cfgCapturing = false;
uint32_t cfgPrefixStartedMs = 0;
uint32_t lastWifiAttemptMs = 0;
uint32_t wifiModeStartedMs = 0;
uint32_t lastStatusPrintMs = 0;
uint32_t bytesFromStm32 = 0;
uint32_t bytesToNetwork = 0;
uint32_t bytesToWebSocket = 0;
uint32_t bytesToStm32 = 0;
uint32_t tcpClientConnects = 0;
uint32_t wsClientConnects = 0;
uint32_t wsClientDisconnects = 0;
uint8_t activeWsClients = 0;

void copyCString(char *dest, size_t destSize, const char *src) {
  if (destSize == 0) {
    return;
  }

  snprintf(dest, destSize, "%s", src ? src : "");
}

uint32_t computeChecksum(const WifiConfig &config) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&config);
  const size_t end = offsetof(WifiConfig, checksum);
  uint32_t hash = 2166136261UL;
  for (size_t i = 0; i < end; ++i) {
    hash ^= bytes[i];
    hash *= 16777619UL;
  }
  return hash;
}

void setDefaultConfig() {
  memset(&wifiConfig, 0, sizeof(wifiConfig));
  wifiConfig.magic = kConfigMagic;
  wifiConfig.version = kConfigVersion;
  wifiConfig.mode = strlen(WIFI_SSID) > 0 ? static_cast<uint8_t>(ConfigWifiMode::Sta)
                                          : static_cast<uint8_t>(ConfigWifiMode::Ap);
  copyCString(wifiConfig.apSsid, sizeof(wifiConfig.apSsid), kDefaultApSsid);
  copyCString(wifiConfig.apPassword, sizeof(wifiConfig.apPassword), kDefaultApPassword);
  wifiConfig.apChannel = kDefaultApChannel;
  copyCString(wifiConfig.staSsid, sizeof(wifiConfig.staSsid), WIFI_SSID);
  copyCString(wifiConfig.staPassword, sizeof(wifiConfig.staPassword), WIFI_PASSWORD);
  wifiConfig.checksum = computeChecksum(wifiConfig);
}

bool isValidConfig(const WifiConfig &config) {
  if (config.magic != kConfigMagic || config.version != kConfigVersion) {
    return false;
  }

  if (config.mode != static_cast<uint8_t>(ConfigWifiMode::Sta) &&
      config.mode != static_cast<uint8_t>(ConfigWifiMode::Ap)) {
    return false;
  }

  if (config.apChannel < 1 || config.apChannel > 13) {
    return false;
  }

  return config.checksum == computeChecksum(config);
}

void loadConfig() {
  EEPROM.begin(kEepromSize);
  EEPROM.get(0, wifiConfig);
  if (!isValidConfig(wifiConfig)) {
    setDefaultConfig();
    EEPROM.put(0, wifiConfig);
    EEPROM.commit();
  }
}

void saveConfig() {
  wifiConfig.magic = kConfigMagic;
  wifiConfig.version = kConfigVersion;
  wifiConfig.checksum = computeChecksum(wifiConfig);
  EEPROM.put(0, wifiConfig);
  EEPROM.commit();
}

String jsonEscape(const char *text) {
  String out;
  if (text == nullptr) {
    return out;
  }

  while (*text) {
    const char c = *text++;
    if (c == '\\' || c == '"') {
      out += '\\';
      out += c;
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else {
      out += c;
    }
  }
  return out;
}

String configModeName() {
  return wifiConfig.mode == static_cast<uint8_t>(ConfigWifiMode::Ap) ? "ap" : "sta";
}

String runtimeModeName() {
  switch (runtimeWifiMode) {
    case RuntimeWifiMode::Ap:
      return "ap";
    case RuntimeWifiMode::Sta:
      return "sta";
    case RuntimeWifiMode::FallbackAp:
    default:
      return "fallback_ap";
  }
}

IPAddress activeIpAddress() {
  if (runtimeWifiMode == RuntimeWifiMode::Sta && WiFi.status() == WL_CONNECTED) {
    return WiFi.localIP();
  }
  return WiFi.softAPIP();
}

String activeSsid() {
  if (runtimeWifiMode == RuntimeWifiMode::Sta && WiFi.status() == WL_CONNECTED) {
    return WiFi.SSID();
  }
  if (runtimeWifiMode == RuntimeWifiMode::Ap || runtimeWifiMode == RuntimeWifiMode::FallbackAp) {
    return String(wifiConfig.apSsid);
  }
  return "";
}

bool apPasswordValid(const char *password) {
  const size_t len = strlen(password);
  return len == 0 || len >= 8;
}

void stopTcpClients() {
  for (WiFiClient &client : tcpClients) {
    if (client) {
      client.stop();
    }
  }
}

void startAp(RuntimeWifiMode mode) {
  runtimeWifiMode = mode;
  wifiModeStartedMs = millis();
  lastWifiAttemptMs = 0;
  stopTcpClients();
  WiFi.disconnect();
  WiFi.softAPdisconnect(true);
  delay(50);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(
      wifiConfig.apSsid,
      strlen(wifiConfig.apPassword) > 0 ? wifiConfig.apPassword : nullptr,
      wifiConfig.apChannel);
}

void startSta() {
  if (strlen(wifiConfig.staSsid) == 0) {
    startAp(RuntimeWifiMode::FallbackAp);
    return;
  }

  runtimeWifiMode = RuntimeWifiMode::Sta;
  wifiModeStartedMs = millis();
  lastWifiAttemptMs = millis();
  stopTcpClients();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(wifiConfig.staSsid, wifiConfig.staPassword);
}

void applyWifiConfig() {
  if (wifiConfig.mode == static_cast<uint8_t>(ConfigWifiMode::Ap)) {
    startAp(RuntimeWifiMode::Ap);
  } else {
    startSta();
  }
}

void maintainWifi() {
  if (wifiConfig.mode == static_cast<uint8_t>(ConfigWifiMode::Ap)) {
    return;
  }

  if (runtimeWifiMode == RuntimeWifiMode::FallbackAp) {
    return;
  }

  if (WiFi.status() == WL_CONNECTED) {
    digitalWrite(LED_BUILTIN, LOW);
    return;
  }

  const uint32_t now = millis();
  if (now - wifiModeStartedMs > kStaConnectTimeoutMs) {
    startAp(RuntimeWifiMode::FallbackAp);
    return;
  }

  if (now - lastWifiAttemptMs >= kWifiRetryMs) {
    lastWifiAttemptMs = now;
    WiFi.disconnect();
    WiFi.begin(wifiConfig.staSsid, wifiConfig.staPassword);
  }
}

void acceptTcpClients() {
  if (!tcpServer.hasClient()) {
    return;
  }

  for (WiFiClient &client : tcpClients) {
    if (!client || !client.connected()) {
      if (client) {
        client.stop();
      }
      client = tcpServer.accept();
      client.setNoDelay(true);
      ++tcpClientConnects;
      return;
    }
  }

  WiFiClient extraClient = tcpServer.accept();
  extraClient.stop();
}

void forwardToTcpClients(const uint8_t *data, size_t length) {
  for (WiFiClient &client : tcpClients) {
    if (!client || !client.connected()) {
      continue;
    }

    const size_t written = client.write(data, length);
    bytesToNetwork += written;
  }
}

void forwardToNetwork(const uint8_t *data, size_t length) {
  if (length == 0) {
    return;
  }

  forwardToTcpClients(data, length);
  webSocket.broadcastBIN(data, length);
  if (activeWsClients > 0) {
    bytesToWebSocket += length * activeWsClients;
  }
}

void flushBridgeBuffer() {
  if (bridgeBufferLen == 0) {
    return;
  }
  bytesFromStm32 += bridgeBufferLen;
  forwardToNetwork(bridgeBuffer, bridgeBufferLen);
  bridgeBufferLen = 0;
}

void appendBridgeByte(uint8_t value) {
  bridgeBuffer[bridgeBufferLen++] = value;
  if (bridgeBufferLen >= sizeof(bridgeBuffer)) {
    flushBridgeBuffer();
  }
}

void forwardNetworkToStm32(uint8_t *data, size_t length) {
  if (data == nullptr || length == 0) {
    return;
  }

  bytesToStm32 += Serial.write(data, length);
}

void handleWebSocketEvent(uint8_t clientId, WStype_t type, uint8_t *payload, size_t length) {
  (void)clientId;

  if (type == WStype_CONNECTED) {
    ++wsClientConnects;
    ++activeWsClients;
  } else if (type == WStype_DISCONNECTED) {
    ++wsClientDisconnects;
    if (activeWsClients > 0) {
      --activeWsClients;
    }
  } else if (type == WStype_BIN || type == WStype_TEXT) {
    forwardNetworkToStm32(payload, length);
  }
}

uint8_t activeTcpClientCount() {
  uint8_t count = 0;
  for (WiFiClient &client : tcpClients) {
    if (client && client.connected()) {
      ++count;
    }
  }
  return count;
}

String stateJson() {
  String body;
  body.reserve(768);
  body += "{\"savedMode\":\"";
  body += configModeName();
  body += "\",\"runtimeMode\":\"";
  body += runtimeModeName();
  body += "\",\"wifiStatus\":\"";
  body += (WiFi.status() == WL_CONNECTED ? "connected" : "disconnected");
  body += "\",\"activeSsid\":\"";
  body += jsonEscape(activeSsid().c_str());
  body += "\",\"ip\":\"";
  body += activeIpAddress().toString();
  body += "\",\"staSsid\":\"";
  body += jsonEscape(wifiConfig.staSsid);
  body += "\",\"staPasswordSet\":";
  body += strlen(wifiConfig.staPassword) > 0 ? "true" : "false";
  body += ",\"apSsid\":\"";
  body += jsonEscape(wifiConfig.apSsid);
  body += "\",\"apPasswordSet\":";
  body += strlen(wifiConfig.apPassword) > 0 ? "true" : "false";
  body += ",\"apChannel\":";
  body += wifiConfig.apChannel;
  body += ",\"tcpPort\":";
  body += TCP_PORT;
  body += ",\"wsPort\":";
  body += WS_PORT;
  body += ",\"uartBaud\":";
  body += STM32_SERIAL_BAUD;
  body += ",\"uptimeMs\":";
  body += millis();
  body += "}";
  return body;
}

void handleHttpStatus() {
  String body;
  body.reserve(1024);
  body += "ESP8266 WiFi Bridge\n";
  body += "wifi_status=";
  body += (WiFi.status() == WL_CONNECTED ? "connected" : "disconnected");
  body += "\nsaved_mode=";
  body += configModeName();
  body += "\nruntime_mode=";
  body += runtimeModeName();
  body += "\nssid=";
  body += runtimeWifiMode == RuntimeWifiMode::Sta ? wifiConfig.staSsid : wifiConfig.apSsid;
  body += "\nip=";
  body += activeIpAddress().toString();
  body += "\ntcp_port=";
  body += TCP_PORT;
  body += "\nws_port=";
  body += WS_PORT;
  body += "\nactive_tcp_clients=";
  body += activeTcpClientCount();
  body += "\ntcp_client_connects=";
  body += tcpClientConnects;
  body += "\nactive_ws_clients=";
  body += activeWsClients;
  body += "\nws_client_connects=";
  body += wsClientConnects;
  body += "\nws_client_disconnects=";
  body += wsClientDisconnects;
  body += "\nbytes_from_stm32_uart=";
  body += bytesFromStm32;
  body += "\nbytes_to_network=";
  body += bytesToNetwork;
  body += "\nbytes_to_websocket=";
  body += bytesToWebSocket;
  body += "\nbytes_to_stm32_uart=";
  body += bytesToStm32;
  body += "\nuart_baud=";
  body += STM32_SERIAL_BAUD;
  body += "\nuptime_ms=";
  body += millis();
  body += "\n";

  httpServer.send(200, "text/plain", body);
}

int findJsonValueStart(const String &json, const char *key) {
  String needle = "\"";
  needle += key;
  needle += "\"";
  int index = json.indexOf(needle);
  if (index < 0) {
    return -1;
  }

  index = json.indexOf(':', index + needle.length());
  if (index < 0) {
    return -1;
  }

  ++index;
  while (index < static_cast<int>(json.length()) && isspace(json[index])) {
    ++index;
  }
  return index;
}

bool readJsonString(const String &json, const char *key, String &value) {
  int index = findJsonValueStart(json, key);
  if (index < 0 || index >= static_cast<int>(json.length()) || json[index] != '"') {
    return false;
  }

  ++index;
  value = "";
  bool escaping = false;
  while (index < static_cast<int>(json.length())) {
    const char c = json[index++];
    if (escaping) {
      if (c == 'n') {
        value += '\n';
      } else if (c == 'r') {
        value += '\r';
      } else {
        value += c;
      }
      escaping = false;
    } else if (c == '\\') {
      escaping = true;
    } else if (c == '"') {
      return true;
    } else {
      value += c;
    }
  }
  return false;
}

bool readJsonUInt(const String &json, const char *key, uint8_t &value) {
  int index = findJsonValueStart(json, key);
  if (index < 0) {
    return false;
  }

  int parsed = 0;
  bool sawDigit = false;
  while (index < static_cast<int>(json.length()) && isdigit(json[index])) {
    sawDigit = true;
    parsed = parsed * 10 + (json[index++] - '0');
  }
  if (!sawDigit || parsed < 0 || parsed > 255) {
    return false;
  }

  value = static_cast<uint8_t>(parsed);
  return true;
}

void sendCfgError(const char *message) {
  Serial.print("CFG:ERR ");
  Serial.println(message);
}

void sendCfgState() {
  Serial.print("CFG:STATE ");
  Serial.println(stateJson());
}

const char *encryptionName(uint8_t encType) {
  switch (encType) {
    case ENC_TYPE_NONE:
      return "open";
    case ENC_TYPE_WEP:
      return "wep";
    case ENC_TYPE_TKIP:
      return "wpa";
    case ENC_TYPE_CCMP:
      return "wpa2";
    case ENC_TYPE_AUTO:
      return "auto";
    default:
      return "unknown";
  }
}

void handleCfgScan() {
  Serial.println("CFG:SCAN_BEGIN");
  if (runtimeWifiMode == RuntimeWifiMode::Ap || runtimeWifiMode == RuntimeWifiMode::FallbackAp) {
    WiFi.mode(WIFI_AP_STA);
    delay(100);
  }

  const int count = WiFi.scanNetworks(false, true);
  if (count < 0) {
    sendCfgError("scan_failed");
    if (runtimeWifiMode == RuntimeWifiMode::Ap || runtimeWifiMode == RuntimeWifiMode::FallbackAp) {
      WiFi.mode(WIFI_AP);
    }
    return;
  }

  for (int i = 0; i < count; ++i) {
    Serial.print("CFG:NET {\"ssid\":\"");
    Serial.print(jsonEscape(WiFi.SSID(i).c_str()));
    Serial.print("\",\"rssi\":");
    Serial.print(WiFi.RSSI(i));
    Serial.print(",\"encryption\":\"");
    Serial.print(encryptionName(WiFi.encryptionType(i)));
    Serial.print("\",\"channel\":");
    Serial.print(WiFi.channel(i));
    Serial.println("}");
    delay(1);
  }

  WiFi.scanDelete();
  if (runtimeWifiMode == RuntimeWifiMode::Ap || runtimeWifiMode == RuntimeWifiMode::FallbackAp) {
    WiFi.mode(WIFI_AP);
  }
  Serial.print("CFG:SCAN_DONE ");
  Serial.println(count);
}

bool applySavePayload(const String &payload) {
  String mode;
  if (readJsonString(payload, "mode", mode)) {
    if (mode == "ap") {
      wifiConfig.mode = static_cast<uint8_t>(ConfigWifiMode::Ap);
    } else if (mode == "sta") {
      wifiConfig.mode = static_cast<uint8_t>(ConfigWifiMode::Sta);
    } else {
      sendCfgError("invalid_mode");
      return false;
    }
  }

  String value;
  if (readJsonString(payload, "apSsid", value)) {
    value.trim();
    if (value.length() == 0 || value.length() > 32) {
      sendCfgError("invalid_ap_ssid");
      return false;
    }
    copyCString(wifiConfig.apSsid, sizeof(wifiConfig.apSsid), value.c_str());
  }

  if (readJsonString(payload, "apPassword", value)) {
    if (value.length() > 64 || !apPasswordValid(value.c_str())) {
      sendCfgError("invalid_ap_password");
      return false;
    }
    copyCString(wifiConfig.apPassword, sizeof(wifiConfig.apPassword), value.c_str());
  }

  uint8_t channel = 0;
  if (readJsonUInt(payload, "apChannel", channel)) {
    if (channel < 1 || channel > 13) {
      sendCfgError("invalid_ap_channel");
      return false;
    }
    wifiConfig.apChannel = channel;
  }

  if (readJsonString(payload, "staSsid", value)) {
    value.trim();
    if (value.length() > 32) {
      sendCfgError("invalid_sta_ssid");
      return false;
    }
    copyCString(wifiConfig.staSsid, sizeof(wifiConfig.staSsid), value.c_str());
  }

  if (readJsonString(payload, "staPassword", value)) {
    if (value.length() > 64) {
      sendCfgError("invalid_sta_password");
      return false;
    }
    copyCString(wifiConfig.staPassword, sizeof(wifiConfig.staPassword), value.c_str());
  }

  if (wifiConfig.mode == static_cast<uint8_t>(ConfigWifiMode::Sta) &&
      strlen(wifiConfig.staSsid) == 0) {
    sendCfgError("missing_sta_ssid");
    return false;
  }

  saveConfig();
  return true;
}

void handleConfigCommand(const String &line) {
  String command = line;
  command.trim();

  if (command == "CFG:GET") {
    sendCfgState();
  } else if (command == "CFG:SCAN") {
    handleCfgScan();
  } else if (command.startsWith("CFG:SAVE ")) {
    if (applySavePayload(command.substring(9))) {
      Serial.println("CFG:OK saved");
      sendCfgState();
    }
  } else if (command == "CFG:APPLY") {
    applyWifiConfig();
    Serial.println("CFG:OK applied");
    sendCfgState();
  } else if (command == "CFG:REBOOT") {
    Serial.println("CFG:OK rebooting");
    Serial.flush();
    delay(100);
    ESP.restart();
  } else {
    sendCfgError("unknown_command");
  }
}

void feedSerialByte(uint8_t value) {
  constexpr char kPrefix[] = "CFG:";

  if (cfgCapturing) {
    if (value == '\n') {
      handleConfigCommand(cfgLine);
      cfgLine = "";
      cfgCapturing = false;
    } else if (value != '\r') {
      if (cfgLine.length() < 512) {
        cfgLine += static_cast<char>(value);
      } else {
        sendCfgError("line_too_long");
        cfgLine = "";
        cfgCapturing = false;
      }
    }
    return;
  }

  if (value == static_cast<uint8_t>(kPrefix[cfgPrefixMatch])) {
    if (cfgPrefixMatch == 0) {
      cfgPrefixStartedMs = millis();
    }
    ++cfgPrefixMatch;
    if (cfgPrefixMatch == 4) {
      flushBridgeBuffer();
      cfgLine = "CFG:";
      cfgPrefixMatch = 0;
      cfgPrefixStartedMs = 0;
      cfgCapturing = true;
    }
    return;
  }

  for (uint8_t i = 0; i < cfgPrefixMatch; ++i) {
    appendBridgeByte(static_cast<uint8_t>(kPrefix[i]));
  }
  cfgPrefixMatch = 0;
  cfgPrefixStartedMs = 0;
  appendBridgeByte(value);
}

void flushStaleConfigPrefix() {
  if (cfgPrefixMatch == 0 || cfgCapturing || millis() - cfgPrefixStartedMs < 5) {
    return;
  }

  constexpr char kPrefix[] = "CFG:";
  for (uint8_t i = 0; i < cfgPrefixMatch; ++i) {
    appendBridgeByte(static_cast<uint8_t>(kPrefix[i]));
  }
  cfgPrefixMatch = 0;
  cfgPrefixStartedMs = 0;
}

void readTcpClientCommands() {
  uint8_t commandBuffer[128];
  for (WiFiClient &client : tcpClients) {
    if (!client || !client.connected()) {
      continue;
    }

    while (client.available() > 0) {
      const size_t readLen = client.read(commandBuffer, sizeof(commandBuffer));
      if (readLen > 0) {
        Serial.write(commandBuffer, readLen);
      }
    }
  }
}

void readStm32Serial() {
  while (Serial.available() > 0) {
    const size_t available = min(static_cast<size_t>(Serial.available()), sizeof(serialBuffer));
    const size_t readLen = Serial.readBytes(serialBuffer, available);
    for (size_t i = 0; i < readLen; ++i) {
      feedSerialByte(serialBuffer[i]);
    }
    yield();
  }
  flushStaleConfigPrefix();
  flushBridgeBuffer();
}

void printStatus() {
  const uint32_t now = millis();
  if (now - lastStatusPrintMs < kStatusPrintMs) {
    return;
  }
  lastStatusPrintMs = now;

  const bool online =
      (runtimeWifiMode == RuntimeWifiMode::Sta && WiFi.status() == WL_CONNECTED) ||
      runtimeWifiMode == RuntimeWifiMode::Ap ||
      runtimeWifiMode == RuntimeWifiMode::FallbackAp;
  digitalWrite(LED_BUILTIN, online ? LOW : HIGH);
}
}  // namespace

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(STM32_SERIAL_BAUD);
  Serial.setRxBufferSize(1024);
  Serial.setTimeout(2);

  loadConfig();

  WiFi.persistent(false);
  applyWifiConfig();

  tcpServer.begin();
  tcpServer.setNoDelay(true);

  httpServer.on("/", handleHttpStatus);
  httpServer.on("/status", handleHttpStatus);
  httpServer.begin();

  webSocket.begin();
  webSocket.onEvent(handleWebSocketEvent);
}

void loop() {
  maintainWifi();
  httpServer.handleClient();
  webSocket.loop();
  acceptTcpClients();
  readTcpClientCommands();
  readStm32Serial();
  printStatus();
}
