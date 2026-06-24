#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_gap_ble_api.h>
#include <esp_system.h>
#include <mbedtls/md.h>
#include <time.h>

static const char *DEFAULT_BLE_DEVICE_NAME = "SmartKey-Car";
static const char *DEFAULT_ADMIN_PASSWORD = "123456";
static const char *SERVICE_UUID = "FFE0";
static const char *WRITE_CHAR_UUID = "FFE1";
static const char *NOTIFY_CHAR_UUID = "FFE2";
static const char *TIME_SERVICE_UUID = "A001";
static const char *TIME_WRITE_CHAR_UUID = "A002";
static const char *CONFIG_SERVICE_UUID = "B001";
static const char *DEVICE_INFO_CHAR_UUID = "B002";
static const char *KEYLESS_CONFIG_CHAR_UUID = "B003";
static const char *AP_SSID = "SmartKey-Config";
static const char *FIRMWARE_VERSION = "1.1.0";
static const char *HARDWARE_MODEL = "智慧钥匙ESP32";
static const char *BUILD_STAMP = __DATE__ " " __TIME__;

static const int KEY_POWER_GPIO = 16;
static const int STATUS_LED_GPIO = 23;
static const int FACTORY_BUTTON_GPIO = 0;
static const int KEY_BUTTON_GPIOS[] = {17, 26, 27};
static const uint8_t WIFI_AP_PASSWORD_MIN_LEN = 8;

struct ActionConfig {
  const char *command;
  int gpio;
  uint32_t pulseMs;
  uint8_t repeats;
  uint32_t gapMs;
  bool powerOffAfter;
};

struct QueuedAction {
  char command[24];
  char reqId[24];
};

static ActionConfig actions[] = {
  {"开锁", 17, 200, 1, 0, false},
  {"锁车", 27, 200, 1, 0, true},
  {"开后备箱", 26, 200, 2, 100, false},
  {"开窗", 17, 5000, 1, 0, false},
  {"关窗", -1, 0, 1, 0, false},
  {"寻车", 27, 200, 2, 100, true},
  {"一键启动", 17, 1200, 1, 0, false},
  {"鸣笛", 27, 250, 1, 0, false},
};
static const size_t ACTION_COUNT = sizeof(actions) / sizeof(actions[0]);

Preferences prefs;
WebServer server(80);
BLEServer *bleServer = nullptr;
BLECharacteristic *writeNotifyCharacteristic = nullptr;
BLECharacteristic *notifyCharacteristic = nullptr;
BLECharacteristic *deviceInfoCharacteristic = nullptr;
BLECharacteristic *keylessConfigCharacteristic = nullptr;
QueueHandle_t actionQueue = nullptr;

String adminPassword;
String bleDeviceName = DEFAULT_BLE_DEVICE_NAME;
uint32_t prePowerMs = 800;
uint32_t lockPowerOffDelaySeconds = 3;
bool awayLockEnabled = false;
bool awayPowerOffEnabled = false;
bool keylessUnlockEnabled = false;
int keylessUnlockRssi = -65;
uint64_t lastSyncedEpochMs = 0;

bool bleConnected = false;
bool bleTimeSyncedThisConnection = false;
uint32_t bleConnectedAtMs = 0;
uint16_t bleConnId = 0;
esp_bd_addr_t blePeerAddress = {0};
bool blePeerAddressValid = false;
int latestPeerRssi = -127;
int keylessRssiSamples[3] = {-127, -127, -127};
uint8_t keylessRssiSampleCount = 0;
uint8_t keylessRssiSampleIndex = 0;
bool rssiReadPending = false;
uint32_t lastRssiPollAtMs = 0;
uint8_t unlockThresholdHitCount = 0;
uint8_t awayThresholdHitCount = 0;
bool keylessAuthPending = false;
uint32_t keylessAuthRequestedAtMs = 0;
bool apStarted = false;
bool keyPowerOn = false;
bool vehicleUnlocked = false;
bool keylessSessionActive = false;
bool keylessAutoLockPending = false;
volatile bool actionRunning = false;
volatile bool stopLongActionRequested = false;
uint64_t epochBaseMs = 0;
uint32_t monoBaseMs = 0;
uint32_t lastPresenceMs = 0;
uint32_t keyPowerOffAtMs = 0;
uint32_t ledOffAtMs = 0;
bool statusLedOn = false;
uint32_t factoryButtonDownAtMs = 0;
bool factoryResetArmed = false;
bool factoryButtonLastPressed = false;
uint32_t factoryButtonLastChangeMs = 0;
uint32_t factoryButtonFirstClickMs = 0;
uint8_t factoryButtonClickCount = 0;
String lastAuthError = "AUTH";

static void saveConfig();
static void updateConfigCharacteristics();
static void processAuthorizedCommand(const String &reqId, const String &command, bool isAdmin);
static ActionConfig *findAction(const String &command);
static String commandTitle(const String &command);
static String resolvePhysicalActionCommand(const String &command);
static bool startConfigAp();
static void stopConfigAp();
static void triggerAwayAction(const String &reason);
static void pollPeerRssi();
static void checkKeylessState();
static void handleGapEvent(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);
static String buildPingStatusMessage();
static void resetKeylessRssiSamples();
static void pushKeylessRssiSample(int rssi);
static int filteredKeylessRssi();
static int keylessUnlockThreshold();
static int keylessAwayThreshold();

static const uint32_t KEYLESS_PRESENCE_TIMEOUT_MS = 7000UL;
static const uint32_t KEYLESS_RSSI_POLL_INTERVAL_MS = 1000UL;
static const uint32_t KEYLESS_AUTH_REQUEST_TIMEOUT_MS = 5000UL;
static const int KEYLESS_RSSI_HYSTERESIS = 4;
static const uint8_t KEYLESS_TRIGGER_HIT_TARGET = 2;

static String trimText(const String &value) {
  String copy = value;
  copy.trim();
  return copy;
}

static String upperText(const String &value) {
  String copy = trimText(value);
  copy.toUpperCase();
  return copy;
}

static String normalizeBleName(const String &value) {
  String name = trimText(value);
  if (!name.length()) name = DEFAULT_BLE_DEVICE_NAME;
  name.replace("\"", "");
  name.replace("'", "");
  name.replace("<", "");
  name.replace(">", "");
  if (name.length() > 31) name = name.substring(0, 31);
  return name;
}

static String htmlEscape(const String &value) {
  String escaped = value;
  escaped.replace("&", "&amp;");
  escaped.replace("\"", "&quot;");
  escaped.replace("<", "&lt;");
  escaped.replace(">", "&gt;");
  return escaped;
}

static uint64_t nowEpochMs() {
  if (epochBaseMs == 0) return 0;
  return epochBaseMs + (uint32_t)(millis() - monoBaseMs);
}

static String formatChinaTime(uint64_t epochMs) {
  if (epochMs == 0) return "not synced";
  time_t seconds = (time_t)(epochMs / 1000ULL) + 8 * 60 * 60;
  struct tm tmInfo;
  gmtime_r(&seconds, &tmInfo);
  char text[24] = {};
  snprintf(text, sizeof(text), "%04d-%02d-%02d %02d:%02d:%02d",
           tmInfo.tm_year + 1900, tmInfo.tm_mon + 1, tmInfo.tm_mday,
           tmInfo.tm_hour, tmInfo.tm_min, tmInfo.tm_sec);
  return String(text);
}

static void resetKeylessRssiSamples() {
  keylessRssiSampleCount = 0;
  keylessRssiSampleIndex = 0;
  for (uint8_t i = 0; i < 3; i++) keylessRssiSamples[i] = -127;
}

static void pushKeylessRssiSample(int rssi) {
  keylessRssiSamples[keylessRssiSampleIndex] = rssi;
  keylessRssiSampleIndex = (uint8_t)((keylessRssiSampleIndex + 1) % 3);
  if (keylessRssiSampleCount < 3) keylessRssiSampleCount++;
}

static int filteredKeylessRssi() {
  if (keylessRssiSampleCount == 0) return latestPeerRssi;
  int values[3] = {-127, -127, -127};
  for (uint8_t i = 0; i < keylessRssiSampleCount; i++) values[i] = keylessRssiSamples[i];
  for (uint8_t i = 0; i < keylessRssiSampleCount; i++) {
    for (uint8_t j = i + 1; j < keylessRssiSampleCount; j++) {
      if (values[j] < values[i]) {
        int temp = values[i];
        values[i] = values[j];
        values[j] = temp;
      }
    }
  }
  if (keylessRssiSampleCount == 1) return values[0];
  if (keylessRssiSampleCount == 2) return (values[0] + values[1]) / 2;
  return values[1];
}

static int keylessUnlockThreshold() {
  return constrain(keylessUnlockRssi + KEYLESS_RSSI_HYSTERESIS, -100, -20);
}

static int keylessAwayThreshold() {
  return constrain(keylessUnlockRssi - KEYLESS_RSSI_HYSTERESIS, -100, -20);
}

static String localMacText() {
  uint64_t mac = ESP.getEfuseMac();
  char text[18] = {};
  snprintf(text, sizeof(text), "%02X:%02X:%02X:%02X:%02X:%02X",
           (uint8_t)(mac >> 40), (uint8_t)(mac >> 32), (uint8_t)(mac >> 24),
           (uint8_t)(mac >> 16), (uint8_t)(mac >> 8), (uint8_t)mac);
  return String(text);
}

static String hmacSha256Hex(const String &key, const String &message) {
  unsigned char digest[32];
  mbedtls_md_context_t ctx;
  mbedtls_md_init(&ctx);
  const mbedtls_md_info_t *info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  mbedtls_md_setup(&ctx, info, 1);
  mbedtls_md_hmac_starts(&ctx, (const unsigned char *)key.c_str(), key.length());
  mbedtls_md_hmac_update(&ctx, (const unsigned char *)message.c_str(), message.length());
  mbedtls_md_hmac_finish(&ctx, digest);
  mbedtls_md_free(&ctx);
  char hex[65] = {};
  for (int i = 0; i < 32; i++) snprintf(hex + i * 2, 3, "%02X", digest[i]);
  return String(hex);
}

static String normalizeCommandAlias(const String &value) {
  String raw = trimText(value);
  String upper = upperText(raw);
  String compact = upper;
  compact.replace("_", "");
  compact.replace("-", "");
  compact.replace(" ", "");

  if (compact.startsWith("AWAY:")) return "CONFIG_AWAY:" + raw.substring(raw.indexOf(':') + 1);
  if (compact.startsWith("CONFIGAWAY:")) return "CONFIG_AWAY:" + raw.substring(raw.indexOf(':') + 1);
  if (compact.startsWith("KEYLESS:")) return "CONFIG_KEYLESS:" + raw.substring(raw.indexOf(':') + 1);
  if (compact.startsWith("CONFIGKEYLESS:")) return "CONFIG_KEYLESS:" + raw.substring(raw.indexOf(':') + 1);
  if (compact.startsWith("CONFIGLOCKPOWER:")) return "CONFIG_LOCK_POWER:" + raw.substring(raw.indexOf(':') + 1);
  if (upper.startsWith("TIME_SYNC:")) return "TIME_SYNC:" + raw.substring(raw.indexOf(':') + 1);
  if (compact == "STOP" || compact == "STOPACTION" || compact == "STOPWINDOW" || compact == "WINDOWSTOP" || raw == "停止") return "STOP_ACTION";

  if (raw == "无感解锁解锁" || compact == "KEYLESSUNLOCK") return "无感解锁解锁";
  if (raw == "无感解锁锁车" || compact == "KEYLESSLOCK") return "无感解锁锁车";
  if (raw == "开锁" || raw == "解锁" || raw == "解锁车辆") return "开锁";
  if (raw == "锁车" || raw == "锁定车辆") return "锁车";
  if (raw == "开后备箱" || raw == "后备箱") return "开后备箱";
  if (raw == "开窗") return "开窗";
  if (raw == "关窗" || raw == "关窗户") return "关窗";
  if (raw == "寻车") return "寻车";
  if (raw == "一键启动" || raw == "启动") return "一键启动";
  if (raw == "鸣笛" || raw == "喇叭") return "鸣笛";
  if (compact == "PING" || compact == "PRESENCE" || raw == "心跳") return "PING";
  if (upper == "DEBUG_ON" || compact == "DEBUGON" || raw == "开启调试" || raw == "打开调试" || raw == "调试开启") return "DEBUG_ON";
  if (upper == "DEBUG_OFF" || compact == "DEBUGOFF" || raw == "关闭调试" || raw == "调试关闭") return "DEBUG_OFF";
  if (compact == "RESETACTIONS") return "RESET_ACTIONS";
  if (compact == "REBOOT") return "REBOOT";
  return raw;
}

static String commandTitle(const String &command) {
  return normalizeCommandAlias(command);
}

static String resolvePhysicalActionCommand(const String &command) {
  String normalized = normalizeCommandAlias(command);
  if (normalized == "无感解锁解锁") return "开锁";
  if (normalized == "无感解锁锁车") return "锁车";
  return normalized;
}

static String commandSuccessText(const String &command) {
  String normalized = resolvePhysicalActionCommand(command);
  if (normalized == "开锁") return "开锁成功";
  if (normalized == "锁车") return "锁车成功";
  if (normalized == "开后备箱") return "后备箱已打开";
  if (normalized == "开窗") return "开窗成功";
  if (normalized == "关窗") return "关窗功能未接入";
  if (normalized == "寻车") return "寻车成功";
  if (normalized == "一键启动") return "启动指令已执行";
  if (normalized == "鸣笛") return "鸣笛成功";
  return "OK";
}

static String compactAckForBle(const String &message) {
  return message;
}

static void sendAck(const String &message) {
  String ack = compactAckForBle(message);
  Serial.println("TX: " + ack);
  if (writeNotifyCharacteristic) {
    writeNotifyCharacteristic->setValue(std::string(ack.c_str()));
    writeNotifyCharacteristic->notify();
  }
  if (notifyCharacteristic) {
    notifyCharacteristic->setValue(std::string(ack.c_str()));
    notifyCharacteristic->notify();
  }
}

static void sendEvent(const String &eventName, const String &message = "") {
  String payload = "EVT|" + eventName;
  if (message.length()) payload += "|" + message;
  sendAck(payload);
}

static void sendResponse(const String &type, const String &reqId, const String &command, const String &message = "") {
  String payload = type + "|" + reqId + "|" + command;
  if (message.length()) payload += "|" + message;
  sendAck(payload);
}

static bool isAdminConfigured() {
  return adminPassword.length() >= 6;
}

static String deviceInfoPayload() {
  return String("INFO|") + bleDeviceName + "|" + (isAdminConfigured() ? "ADMIN" : "NO_ADMIN") + "|" + FIRMWARE_VERSION + "|" + HARDWARE_MODEL + "|" + BUILD_STAMP;
}

static String keylessConfigPayload() {
  return String(keylessUnlockEnabled ? "1" : "0") + "|" + String(awayLockEnabled ? "1" : "0") + "|" + String(awayPowerOffEnabled ? "1" : "0") + "|" + String(keylessUnlockRssi);
}

static void updateConfigCharacteristics() {
  if (deviceInfoCharacteristic) deviceInfoCharacteristic->setValue(std::string(deviceInfoPayload().c_str()));
  if (keylessConfigCharacteristic) keylessConfigCharacteristic->setValue(std::string(keylessConfigPayload().c_str()));
}

static void resetActionDefaults() {
  actions[0] = {"开锁", 17, 200, 1, 0, false};
  actions[1] = {"锁车", 27, 200, 1, 0, true};
  actions[2] = {"开后备箱", 26, 200, 2, 100, false};
  actions[3] = {"开窗", 17, 5000, 1, 0, false};
  actions[4] = {"关窗", -1, 0, 1, 0, false};
  actions[5] = {"寻车", 27, 200, 2, 100, true};
  actions[6] = {"一键启动", 17, 1200, 1, 0, false};
  actions[7] = {"鸣笛", 27, 250, 1, 0, false};
}

static void loadConfig() {
  prefs.begin("smartkey", false);
  adminPassword = prefs.getString("admin", DEFAULT_ADMIN_PASSWORD);
  bleDeviceName = normalizeBleName(prefs.getString("bleName", DEFAULT_BLE_DEVICE_NAME));
  prePowerMs = prefs.getUInt("preMs", 800);
  lockPowerOffDelaySeconds = prefs.getUInt("lockOffSec", 3);
  awayLockEnabled = prefs.getBool("awayEn", false);
  awayPowerOffEnabled = prefs.getBool("awayPowerEn", false);
  keylessUnlockEnabled = prefs.getBool("keylessEn", false);
  keylessUnlockRssi = prefs.getInt("keylessRssi", -65);
  lastSyncedEpochMs = prefs.getULong64("lastEpoch", 0);
  for (size_t i = 0; i < ACTION_COUNT; i++) {
    String prefix = "a" + String(i);
    actions[i].gpio = prefs.getInt((prefix + "g").c_str(), actions[i].gpio);
    actions[i].pulseMs = prefs.getUInt((prefix + "m").c_str(), actions[i].pulseMs);
    actions[i].repeats = prefs.getUChar((prefix + "r").c_str(), actions[i].repeats);
    actions[i].gapMs = prefs.getUInt((prefix + "p").c_str(), actions[i].gapMs);
    actions[i].powerOffAfter = prefs.getBool((prefix + "o").c_str(), actions[i].powerOffAfter);
  }
}

static void saveConfig() {
  prefs.putString("admin", adminPassword);
  prefs.putString("bleName", bleDeviceName);
  prefs.putUInt("preMs", prePowerMs);
  prefs.putUInt("lockOffSec", lockPowerOffDelaySeconds);
  prefs.putBool("awayEn", awayLockEnabled);
  prefs.putBool("awayPowerEn", awayPowerOffEnabled);
  prefs.putBool("keylessEn", keylessUnlockEnabled);
  prefs.putInt("keylessRssi", keylessUnlockRssi);
  for (size_t i = 0; i < ACTION_COUNT; i++) {
    String prefix = "a" + String(i);
    prefs.putInt((prefix + "g").c_str(), actions[i].gpio);
    prefs.putUInt((prefix + "m").c_str(), actions[i].pulseMs);
    prefs.putUChar((prefix + "r").c_str(), actions[i].repeats);
    prefs.putUInt((prefix + "p").c_str(), actions[i].gapMs);
    prefs.putBool((prefix + "o").c_str(), actions[i].powerOffAfter);
  }
  updateConfigCharacteristics();
}

static void rememberSyncedEpoch(uint64_t epoch) {
  if (epoch <= lastSyncedEpochMs + 300000ULL) return;
  lastSyncedEpochMs = epoch;
  prefs.putULong64("lastEpoch", epoch);
}

static void setDeviceEpochMs(uint64_t epoch) {
  epochBaseMs = epoch;
  monoBaseMs = millis();
  lastPresenceMs = millis();
  bleTimeSyncedThisConnection = true;
  rememberSyncedEpoch(epoch);
}

static uint64_t parseEpochText(const String &value) {
  String text = trimText(value);
  if (text.startsWith("TIME_SYNC:")) text = text.substring(10);
  uint64_t epoch = strtoull(text.c_str(), nullptr, 10);
  return epoch > 1000000000000ULL ? epoch : 0;
}

static ActionConfig *findAction(const String &command) {
  String normalized = resolvePhysicalActionCommand(command);
  for (size_t i = 0; i < ACTION_COUNT; i++) {
    if (normalized == actions[i].command) return &actions[i];
  }
  return nullptr;
}

static void initPins() {
  pinMode(KEY_POWER_GPIO, OUTPUT);
  digitalWrite(KEY_POWER_GPIO, LOW);
  pinMode(STATUS_LED_GPIO, OUTPUT);
  digitalWrite(STATUS_LED_GPIO, LOW);
  pinMode(FACTORY_BUTTON_GPIO, INPUT_PULLUP);
  for (size_t i = 0; i < sizeof(KEY_BUTTON_GPIOS) / sizeof(KEY_BUTTON_GPIOS[0]); i++) {
    pinMode(KEY_BUTTON_GPIOS[i], OUTPUT);
    digitalWrite(KEY_BUTTON_GPIOS[i], LOW);
  }
}

static void setKeyPower(bool on) {
  keyPowerOffAtMs = 0;
  keyPowerOn = on;
  digitalWrite(KEY_POWER_GPIO, on ? HIGH : LOW);
}

static void prepareKeyActionPower() {
  // 任何按键动作前，先给钥匙总电源上电，再等待预供电时间。
  setKeyPower(true);
  delay(prePowerMs);
}

static void scheduleKeyPowerOff(uint32_t delaySeconds) {
  if (delaySeconds == 0) {
    setKeyPower(false);
    return;
  }
  keyPowerOffAtMs = millis() + delaySeconds * 1000UL;
}

static void forceIdleOutputsLow() {
  if (actionRunning) return;
  for (size_t i = 0; i < sizeof(KEY_BUTTON_GPIOS) / sizeof(KEY_BUTTON_GPIOS[0]); i++) digitalWrite(KEY_BUTTON_GPIOS[i], LOW);
}

static void blinkStatusLed() {
  digitalWrite(STATUS_LED_GPIO, HIGH);
  statusLedOn = true;
  ledOffAtMs = millis() + 80;
}

static void blinkStartupLed() {
  for (int i = 0; i < 2; i++) {
    digitalWrite(STATUS_LED_GPIO, HIGH);
    delay(80);
    digitalWrite(STATUS_LED_GPIO, LOW);
    delay(80);
  }
}

static bool enqueueAction(const String &reqId, const String &command) {
  if (!actionQueue) return false;
  QueuedAction item = {};
  String normalized = normalizeCommandAlias(command);
  normalized.toCharArray(item.command, sizeof(item.command));
  String normalizedReqId = trimText(reqId);
  normalizedReqId.toCharArray(item.reqId, sizeof(item.reqId));
  return xQueueSend(actionQueue, &item, 0) == pdPASS;
}

static void executeActionByCommand(const QueuedAction &item) {
  String command = normalizeCommandAlias(item.command);
  String physicalCommand = resolvePhysicalActionCommand(command);
  String reqId = trimText(item.reqId);
  ActionConfig *action = findAction(physicalCommand);
  if (!action) {
    sendResponse("ERR", reqId, command, "UNKNOWN_COMMAND");
    return;
  }
  sendResponse("ACK", reqId, command, "RUNNING");
  if (action->gpio < 0) {
    sendResponse("OK", reqId, command, commandSuccessText(command));
    return;
  }
  actionRunning = true;
  stopLongActionRequested = false;
  prepareKeyActionPower();
  for (uint8_t i = 0; i < action->repeats; i++) {
    digitalWrite(action->gpio, HIGH);
    uint32_t start = millis();
    while (millis() - start < action->pulseMs) {
      if (stopLongActionRequested) break;
      delay(5);
    }
    digitalWrite(action->gpio, LOW);
    if (stopLongActionRequested) break;
    if (i + 1 < action->repeats && action->gapMs > 0) delay(action->gapMs);
  }
  if (command == "无感解锁解锁") {
    vehicleUnlocked = true;
    keylessSessionActive = true;
    keylessAutoLockPending = false;
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
    awayThresholdHitCount = 0;
    lastPresenceMs = millis();
  } else if (command == "无感解锁锁车") {
    vehicleUnlocked = false;
    keylessSessionActive = false;
    keylessAutoLockPending = false;
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
    awayThresholdHitCount = 0;
  } else if (physicalCommand == "开锁") {
    vehicleUnlocked = true;
    keylessSessionActive = false;
    keylessAutoLockPending = false;
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
    awayThresholdHitCount = 0;
  } else if (physicalCommand == "锁车") {
    vehicleUnlocked = false;
    keylessSessionActive = false;
    keylessAutoLockPending = false;
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
    awayThresholdHitCount = 0;
  }
  if (command == "无感解锁锁车" && awayPowerOffEnabled) scheduleKeyPowerOff(lockPowerOffDelaySeconds);
  else if (physicalCommand == "锁车" && action->powerOffAfter) scheduleKeyPowerOff(lockPowerOffDelaySeconds);
  else if (action->powerOffAfter) setKeyPower(false);
  actionRunning = false;
  sendResponse("OK", reqId, command, commandSuccessText(command));
  if (command == "无感解锁解锁") {
    sendEvent("KEYLESS_STATUS", "UNLOCKED");
  } else if (command == "无感解锁锁车") {
    sendEvent("KEYLESS_STATUS", "LOCKED");
  }
}

static bool isTemporaryAllowedCommand(const String &command) {
  String normalized = normalizeCommandAlias(command);
  return normalized == "开锁" || normalized == "锁车" || normalized == "PING";
}

static String extractRequestIdFromPayload(const String &payload) {
  int p1 = payload.indexOf('|');
  int p2 = payload.indexOf('|', p1 + 1);
  if (p1 < 0 || p2 < 0) return "";
  return trimText(payload.substring(p1 + 1, p2));
}

static String extractCommandFromPayload(const String &payload) {
  if (payload.startsWith("A|")) {
    int p2 = payload.indexOf('|', payload.indexOf('|') + 1);
    int p3 = p2 >= 0 ? payload.indexOf('|', p2 + 1) : -1;
    if (p2 >= 0 && p3 >= 0) return normalizeCommandAlias(payload.substring(p2 + 1, p3));
  }
  if (payload.startsWith("U|")) {
    int p2 = payload.indexOf('|', payload.indexOf('|') + 1);
    int p3 = p2 >= 0 ? payload.indexOf('|', p2 + 1) : -1;
    if (p3 >= 0) return normalizeCommandAlias(payload.substring(p3 + 1));
  }
  return "UNKNOWN";
}

static bool parseAdminCommandPayload(const String &payload, String *reqIdOut, String *commandOut) {
  int p1 = payload.indexOf('|');
  int p2 = payload.indexOf('|', p1 + 1);
  int p3 = p2 >= 0 ? payload.indexOf('|', p2 + 1) : -1;
  if (p1 < 0 || p2 < 0 || p3 < 0) {
    lastAuthError = "BAD_PAYLOAD";
    return false;
  }
  String reqId = trimText(payload.substring(p1 + 1, p2));
  String commandText = trimText(payload.substring(p2 + 1, p3));
  String passwordText = trimText(payload.substring(p3 + 1));
  if (!isAdminConfigured() || passwordText != adminPassword) {
    lastAuthError = "ADMIN_AUTH_FAILED";
    return false;
  }
  String command = normalizeCommandAlias(commandText);
  if (!command.length()) {
    lastAuthError = "UNKNOWN_COMMAND";
    return false;
  }
  if (reqIdOut) *reqIdOut = reqId;
  if (commandOut) *commandOut = command;
  lastAuthError = "";
  return true;
}

static bool parseTemporaryTokenCommand(const String &payload, String *reqIdOut, String *commandOut) {
  int p1 = payload.indexOf('|');
  int p2 = payload.indexOf('|', p1 + 1);
  int p3 = p2 >= 0 ? payload.indexOf('|', p2 + 1) : -1;
  if (p1 < 0 || p2 < 0 || p3 < 0) {
    lastAuthError = "BAD_PAYLOAD";
    return false;
  }
  String reqId = trimText(payload.substring(p1 + 1, p2));
  String token = trimText(payload.substring(p2 + 1, p3));
  String command = normalizeCommandAlias(payload.substring(p3 + 1));
  int t1 = token.indexOf('.');
  int t2 = token.indexOf('.', t1 + 1);
  int t3 = token.indexOf('.', t2 + 1);
  if (t1 < 0 || t2 < 0 || t3 < 0) {
    lastAuthError = "AUTH_LOCAL_FORMAT";
    return false;
  }
  String version = token.substring(0, t1);
  String expiresText = token.substring(t1 + 1, t2);
  String nonce = token.substring(t2 + 1, t3);
  String signature = upperText(token.substring(t3 + 1));
  if (version != "TK1" || !isAdminConfigured()) {
    lastAuthError = "AUTH_LOCAL_UNKNOWN";
    return false;
  }
  if (!isTemporaryAllowedCommand(command)) {
    lastAuthError = "ADMIN_ONLY";
    return false;
  }
  uint64_t now = nowEpochMs();
  uint64_t expiresAt = strtoull(expiresText.c_str(), nullptr, 10);
  if (now == 0) {
    lastAuthError = "AUTH_TIME_NOT_SYNCED";
    return false;
  }
  if (expiresAt < now) {
    lastAuthError = "AUTH_LOCAL_EXPIRED";
    return false;
  }
  String body = "temp|v1|" + expiresText + "|" + nonce + "|开锁,锁车";
  String expected = hmacSha256Hex(adminPassword, body).substring(0, 16);
  if (expected != signature) {
    lastAuthError = "AUTH_LOCAL_UNKNOWN";
    return false;
  }
  if (reqIdOut) *reqIdOut = reqId;
  if (commandOut) *commandOut = command;
  lastAuthError = "";
  return true;
}

static void processAuthorizedCommand(const String &reqId, const String &command, bool isAdmin) {
  String normalizedCommand = normalizeCommandAlias(command);
  lastPresenceMs = millis();
  if (normalizedCommand.startsWith("CONFIG_AWAY:")) {
    if (!isAdmin) { sendResponse("ERR", reqId, "CONFIG_AWAY", "ADMIN_ONLY"); return; }
    String value = normalizedCommand.substring(normalizedCommand.indexOf(':') + 1);
    awayLockEnabled = value.toInt() == 1;
    saveConfig();
    sendResponse("OK", reqId, "CONFIG_AWAY", "SAVED");
    return;
  }
  if (normalizedCommand.startsWith("CONFIG_KEYLESS:")) {
    if (!isAdmin) { sendResponse("ERR", reqId, "CONFIG_KEYLESS", "ADMIN_ONLY"); return; }
    String value = normalizedCommand.substring(normalizedCommand.indexOf(':') + 1);
    int firstComma = value.indexOf(',');
    int secondComma = firstComma >= 0 ? value.indexOf(',', firstComma + 1) : -1;
    int thirdComma = secondComma >= 0 ? value.indexOf(',', secondComma + 1) : -1;
    if (firstComma < 0 || secondComma < 0 || thirdComma < 0) { sendResponse("ERR", reqId, "CONFIG_KEYLESS", "BAD_VALUE"); return; }
    keylessUnlockEnabled = value.substring(0, firstComma).toInt() == 1;
    awayLockEnabled = value.substring(firstComma + 1, secondComma).toInt() == 1;
    awayPowerOffEnabled = value.substring(secondComma + 1, thirdComma).toInt() == 1;
    keylessUnlockRssi = constrain(value.substring(thirdComma + 1).toInt(), -100, -20);
    saveConfig();
    sendResponse("OK", reqId, "CONFIG_KEYLESS", "SAVED");
    return;
  }
  if (normalizedCommand == "PING") {
    sendResponse("OK", reqId, "PING", buildPingStatusMessage());
    return;
  }
  if (normalizedCommand == "STOP_ACTION") {
    stopLongActionRequested = true;
    for (size_t i = 0; i < sizeof(KEY_BUTTON_GPIOS) / sizeof(KEY_BUTTON_GPIOS[0]); i++) digitalWrite(KEY_BUTTON_GPIOS[i], LOW);
    sendResponse("OK", reqId, "STOP_ACTION", "STOPPING");
    return;
  }
  if (normalizedCommand == "DEBUG_ON") {
    if (!isAdmin) { sendResponse("ERR", reqId, "DEBUG_ON", "ADMIN_ONLY"); return; }
    if (!startConfigAp()) {
      sendResponse("ERR", reqId, "DEBUG_ON", "AP_PASSWORD_TOO_SHORT");
      return;
    }
    sendResponse("OK", reqId, "DEBUG_ON", "AP_ON");
    return;
  }
  if (normalizedCommand == "DEBUG_OFF") {
    if (!isAdmin) { sendResponse("ERR", reqId, "DEBUG_OFF", "ADMIN_ONLY"); return; }
    sendResponse("OK", reqId, "DEBUG_OFF", "STOPPING");
    delay(100);
    stopConfigAp();
    return;
  }
  if (normalizedCommand == "RESET_ACTIONS") {
    if (!isAdmin) { sendResponse("ERR", reqId, "RESET_ACTIONS", "ADMIN_ONLY"); return; }
    resetActionDefaults();
    saveConfig();
    sendResponse("OK", reqId, "RESET_ACTIONS", "SAVED");
    return;
  }
  if (normalizedCommand == "REBOOT") {
    if (!isAdmin) { sendResponse("ERR", reqId, "REBOOT", "ADMIN_ONLY"); return; }
    sendResponse("OK", reqId, "REBOOT", "NOW");
    delay(300);
    ESP.restart();
    return;
  }
  if (!findAction(normalizedCommand)) {
    sendResponse("ERR", reqId, normalizedCommand, "UNKNOWN_COMMAND");
    return;
  }
  if (!enqueueAction(reqId, normalizedCommand)) {
    sendResponse("ERR", reqId, normalizedCommand, "QUEUE_FULL");
    return;
  }
  sendResponse("ACK", reqId, normalizedCommand, "RECEIVED");
}

static void handleCommandPayloadV2(const String &payload) {
  String text = trimText(payload);
  String reqId = extractRequestIdFromPayload(text);
  String ackCommand = extractCommandFromPayload(text);
  if (!bleTimeSyncedThisConnection) {
    sendResponse("ERR", reqId, ackCommand, "AUTH_TIME_NOT_SYNCED");
    return;
  }
  if (text.startsWith("A|")) {
    String command;
    if (!parseAdminCommandPayload(text, &reqId, &command)) {
      sendResponse("ERR", reqId, ackCommand, lastAuthError.length() ? lastAuthError : "ADMIN_AUTH_FAILED");
      return;
    }
    processAuthorizedCommand(reqId, command, true);
    return;
  }
  if (text.startsWith("U|")) {
    String command;
    if (!parseTemporaryTokenCommand(text, &reqId, &command)) {
      sendResponse("ERR", reqId, ackCommand, lastAuthError.length() ? lastAuthError : "AUTH_LOCAL_UNKNOWN");
      return;
    }
    processAuthorizedCommand(reqId, command, false);
    return;
  }
  sendResponse("ERR", reqId, ackCommand, "BAD_PAYLOAD");
}

static void htmlHeader(const String &title) {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html; charset=utf-8", "");
  server.sendContent("<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>");
  server.sendContent("<title>" + title + "</title><style>");
  server.sendContent("body{margin:0;background:#0b0b0c;color:#f2f2f2;font-family:-apple-system,BlinkMacSystemFont,Segoe UI,sans-serif}main{max-width:980px;margin:auto;padding:18px}.card{background:#151515;border:1px solid #2a2a2a;border-radius:10px;padding:16px;margin:14px 0}label{display:block;color:#bdbdbd;font-size:13px;margin:10px 0 6px}input{width:100%;box-sizing:border-box;background:#202020;border:1px solid #333;border-radius:8px;color:#fff;padding:10px;font-size:14px}.cmd-card{border:1px solid #2b2b2b;border-radius:8px;padding:12px;margin:12px 0;background:#101010}.cmd-title{display:flex;justify-content:space-between;gap:10px;align-items:center;font-weight:700}.cmd-desc{color:#8f8f8f;font-size:12px}.cmd-grid{display:grid;grid-template-columns:repeat(5,1fr);gap:8px;align-items:end}.checkline{display:flex;gap:8px;align-items:center;color:#bdbdbd;font-size:13px;margin-top:26px}.checkline input{width:auto}.btn{display:inline-flex;align-items:center;justify-content:center;min-height:42px;border:0;border-radius:8px;background:#2f6bff;color:#fff;text-decoration:none;padding:0 16px;font-weight:700}.danger{background:#242424;color:#ff7777;border:1px solid #5a3030}.muted{color:#8f8f8f;font-size:13px;line-height:1.5}.top{display:flex;gap:10px;flex-wrap:wrap}@media(max-width:760px){.cmd-grid{grid-template-columns:1fr 1fr}.checkline{margin-top:8px}}");
  server.sendContent("</style></head><body><main><h2>" + title + "</h2>");
}

static void htmlFooter() {
  server.sendContent("</main></body></html>");
}

static void handleRoot() {
  htmlHeader("智慧钥匙调试配置");
  server.sendContent("<div class='top'><a class='btn' href='/ota'>OTA 固件升级</a><a class='btn' href='/reset-actions'>恢复默认动作</a><a class='btn danger' href='/reboot'>重启设备</a></div>");
  server.sendContent("<form method='post' action='/save'>");
  server.sendContent("<div class='card'><h3>基础配置</h3>");
  server.sendContent("<p class='muted'>当前时间：" + formatChinaTime(nowEpochMs()) + "</p>");
  server.sendContent("<p class='muted'>本机 MAC：" + localMacText() + "</p>");
  server.sendContent("<label>蓝牙设备名称</label><input name='bleName' maxlength='31' value='" + htmlEscape(bleDeviceName) + "'>");
  server.sendContent("<label>管理员密码</label><input name='admin' value='" + htmlEscape(adminPassword) + "'>");
  server.sendContent("<label>GPIO16 钥匙供电提前时间（毫秒）</label><input name='preMs' type='number' min='100' max='5000' value='" + String(prePowerMs) + "'>");
  server.sendContent("<label>锁车后断电延时（秒）</label><input name='lockOffSec' type='number' min='0' max='30' value='" + String(lockPowerOffDelaySeconds) + "'>");
  server.sendContent("<label>无感解锁 RSSI 阈值</label><input name='keylessRssi' type='number' min='-100' max='-20' value='" + String(keylessUnlockRssi) + "'>");
  server.sendContent("<label><input style='width:auto' type='checkbox' name='keylessEn' value='1' ");
  if (keylessUnlockEnabled) server.sendContent("checked");
  server.sendContent("> 启用无感解锁</label>");
  server.sendContent("<label><input style='width:auto' type='checkbox' name='awayEn' value='1' ");
  if (awayLockEnabled) server.sendContent("checked");
  server.sendContent("> 启用智慧钥匙离车自动锁车</label>");
  server.sendContent("<label><input style='width:auto' type='checkbox' name='awayPowerEn' value='1' ");
  if (awayPowerOffEnabled) server.sendContent("checked");
  server.sendContent("> 启用离车钥匙断电</label>");
  server.sendContent("<p class='muted'>管理员密码由小程序签名使用。WiFi AP 密码与管理员密码一致，至少 8 位。保存后设备会自动重启。</p></div>");

  server.sendContent("<div class='card'><h3>WiFi AP 车辆控制</h3><p class='muted'>这些按钮直接执行 GPIO 动作，仅用于调试或应急。</p><div class='top'>");
  server.sendContent("<a class='btn' href='/cmd?c=开锁'>解锁车辆</a><a class='btn' href='/cmd?c=锁车'>锁定车辆</a><a class='btn' href='/cmd?c=开后备箱'>开后备箱</a><a class='btn' href='/cmd?c=开窗'>开窗</a><a class='btn' href='/cmd?c=寻车'>寻车</a><a class='btn danger' href='/cmd?c=DEBUG_OFF'>关闭 AP</a>");
  server.sendContent("</div></div>");

  server.sendContent("<div class='card'><h3>无感解锁参数</h3><form method='post' action='/save-keyless'>");
  server.sendContent("<label><input style='width:auto' type='checkbox' name='keylessEn' value='1' ");
  if (keylessUnlockEnabled) server.sendContent("checked");
  server.sendContent("> 启用无感解锁</label>");
  server.sendContent("<label><input style='width:auto' type='checkbox' name='awayEn' value='1' ");
  if (awayLockEnabled) server.sendContent("checked");
  server.sendContent("> 启用无感锁车</label>");
  server.sendContent("<label><input style='width:auto' type='checkbox' name='awayPowerEn' value='1' ");
  if (awayPowerOffEnabled) server.sendContent("checked");
  server.sendContent("> 启用离车钥匙断电</label>");
  server.sendContent("<label>解锁 RSSI 阈值<input name='keylessRssi' type='number' min='-100' max='-20' value='" + String(keylessUnlockRssi) + "'></label>");
  server.sendContent("<button class='btn' type='submit'>保存无感参数</button></form></div>");

  server.sendContent("<div class='card'><h3>蓝牙调试信息</h3>");
  server.sendContent("<p class='muted'>设备名称：" + htmlEscape(bleDeviceName) + "</p>");
  server.sendContent("<p class='muted'>控制服务 UUID：<b>" + String(SERVICE_UUID) + "</b>，写入特征：<b>" + String(WRITE_CHAR_UUID) + "</b>，通知特征：<b>" + String(NOTIFY_CHAR_UUID) + "</b>。</p>");
  server.sendContent("<p class='muted'>配置服务 UUID：<b>" + String(CONFIG_SERVICE_UUID) + "</b>，设备信息特征：<b>" + String(DEVICE_INFO_CHAR_UUID) + "</b>，无感参数特征：<b>" + String(KEYLESS_CONFIG_CHAR_UUID) + "</b>。</p>");
  server.sendContent("<p class='muted'>管理员指令格式：A|命令|管理员密码。临时用车仅允许 开锁、锁车、PING。</p></div>");

  server.sendContent("<div class='card'><h3>指令动作配置</h3>");
  for (size_t i = 0; i < ACTION_COUNT; i++) {
    String index = String(i);
    String command = String(actions[i].command);
    server.sendContent("<div class='cmd-card'><div class='cmd-title'><span class='cmd-name'>" + commandTitle(command) + "</span><span class='cmd-desc'>指令：" + command + "</span></div>");
    server.sendContent("<div class='cmd-grid'>");
    server.sendContent("<label>输出 GPIO<input name='g" + index + "' type='number' value='" + String(actions[i].gpio) + "'></label>");
    server.sendContent("<label>高电平时间 ms<input name='m" + index + "' type='number' min='50' max='15000' value='" + String(actions[i].pulseMs) + "'></label>");
    server.sendContent("<label>输出次数<input name='r" + index + "' type='number' min='1' max='5' value='" + String(actions[i].repeats) + "'></label>");
    server.sendContent("<label>间隔 ms<input name='gap" + index + "' type='number' min='0' max='5000' value='" + String(actions[i].gapMs) + "'></label>");
    server.sendContent("<label class='checkline'><input type='checkbox' name='po" + index + "' value='1' ");
    if (actions[i].powerOffAfter) server.sendContent("checked");
    server.sendContent("> 执行后钥匙断电</label></div></div>");
  }
  server.sendContent("</div><button class='btn' type='submit'>保存并重启</button></form>");
  htmlFooter();
}

static void handleSaveConfig() {
  if (server.hasArg("bleName")) bleDeviceName = normalizeBleName(server.arg("bleName"));
  if (server.hasArg("admin")) adminPassword = trimText(server.arg("admin"));
  if (server.hasArg("preMs")) prePowerMs = constrain((uint32_t)server.arg("preMs").toInt(), 100UL, 5000UL);
  if (server.hasArg("lockOffSec")) lockPowerOffDelaySeconds = constrain((uint32_t)server.arg("lockOffSec").toInt(), 0UL, 30UL);
  if (server.hasArg("keylessRssi")) keylessUnlockRssi = constrain(server.arg("keylessRssi").toInt(), -100, -20);
  keylessUnlockEnabled = server.hasArg("keylessEn");
  awayLockEnabled = server.hasArg("awayEn");
  awayPowerOffEnabled = server.hasArg("awayPowerEn");
  for (size_t i = 0; i < ACTION_COUNT; i++) {
    String index = String(i);
    if (server.hasArg("g" + index)) actions[i].gpio = server.arg("g" + index).toInt();
    if (server.hasArg("m" + index)) actions[i].pulseMs = constrain((uint32_t)server.arg("m" + index).toInt(), 50UL, 15000UL);
    if (server.hasArg("r" + index)) actions[i].repeats = constrain(server.arg("r" + index).toInt(), 1, 5);
    if (server.hasArg("gap" + index)) actions[i].gapMs = constrain((uint32_t)server.arg("gap" + index).toInt(), 0UL, 5000UL);
    actions[i].powerOffAfter = server.hasArg("po" + index);
  }
  saveConfig();
  server.send(200, "text/html; charset=utf-8", "<meta charset='utf-8'>已保存，设备正在重启...");
  delay(700);
  ESP.restart();
}

static void handleSaveKeyless() {
  keylessUnlockEnabled = server.hasArg("keylessEn");
  awayLockEnabled = server.hasArg("awayEn");
  awayPowerOffEnabled = server.hasArg("awayPowerEn");
  if (server.hasArg("keylessRssi")) keylessUnlockRssi = constrain(server.arg("keylessRssi").toInt(), -100, -20);
  saveConfig();
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

static void handleWebCommand() {
  String command = normalizeCommandAlias(server.arg("c"));
  if (command == "DEBUG_OFF") {
    server.send(200, "text/plain", "AP closing");
    delay(100);
    stopConfigAp();
    return;
  }
  if (!findAction(command)) {
    server.send(400, "text/plain", "Unknown command");
    return;
  }
  enqueueAction("WEB", command);
  server.send(200, "text/plain", "OK " + command);
}

static void handleOtaPage() {
  htmlHeader("智慧钥匙 OTA 固件升级");
  server.sendContent("<div class='card'><form method='post' action='/update' enctype='multipart/form-data'><label>固件 .bin 文件</label><input type='file' name='update'><p></p><button class='btn' type='submit'>上传固件</button></form><p class='muted'>请选择 PlatformIO 生成的 .pio/build/.../firmware.bin。</p></div>");
  htmlFooter();
}

static void handleUpdateUpload() {
  HTTPUpload &upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    Update.begin(UPDATE_SIZE_UNKNOWN);
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    Update.write(upload.buf, upload.currentSize);
  } else if (upload.status == UPLOAD_FILE_END) {
    Update.end(true);
  }
}

static bool startConfigAp() {
  if (apStarted) return true;
  if (adminPassword.length() < WIFI_AP_PASSWORD_MIN_LEN) {
    Serial.println("Config AP start rejected: admin password too short");
    return false;
  }
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, adminPassword.c_str());
  server.on("/", HTTP_GET, handleRoot);
  server.on("/save", HTTP_POST, handleSaveConfig);
  server.on("/save-keyless", HTTP_POST, handleSaveKeyless);
  server.on("/cmd", HTTP_GET, handleWebCommand);
  server.on("/ota", HTTP_GET, handleOtaPage);
  server.on("/reset-actions", HTTP_GET, []() {
    resetActionDefaults();
    saveConfig();
    server.send(200, "text/html; charset=utf-8", "<meta charset='utf-8'>动作配置已恢复默认，设备正在重启...");
    delay(700);
    ESP.restart();
  });
  server.on("/reboot", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8", "<meta charset='utf-8'>设备正在重启...");
    delay(500);
    ESP.restart();
  });
  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(200, "text/html; charset=utf-8", ok ? "<meta charset='utf-8'>OTA 成功，设备正在重启..." : "<meta charset='utf-8'>OTA 失败。");
    if (ok) { delay(700); ESP.restart(); }
  }, handleUpdateUpload);
  server.begin();
  apStarted = true;
  Serial.println("Config AP started: " + WiFi.softAPIP().toString());
  return true;
}

static void stopConfigAp() {
  if (!apStarted) return;
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  apStarted = false;
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    bleConnected = true;
    bleTimeSyncedThisConnection = false;
    bleConnectedAtMs = millis();
    bleConnId = 0;
    blePeerAddressValid = false;
    latestPeerRssi = -127;
    resetKeylessRssiSamples();
    rssiReadPending = false;
    lastRssiPollAtMs = 0;
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
    awayThresholdHitCount = 0;
    lastPresenceMs = millis();
    if (keylessUnlockEnabled) sendEvent("KEYLESS_READY");
  }
  void onConnect(BLEServer *server, esp_ble_gatts_cb_param_t *param) override {
    bleConnected = true;
    bleTimeSyncedThisConnection = false;
    bleConnectedAtMs = millis();
    bleConnId = param ? param->connect.conn_id : 0;
    if (param) memcpy(blePeerAddress, param->connect.remote_bda, sizeof(esp_bd_addr_t));
    blePeerAddressValid = param != nullptr;
    latestPeerRssi = -127;
    resetKeylessRssiSamples();
    rssiReadPending = false;
    lastRssiPollAtMs = 0;
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
    awayThresholdHitCount = 0;
    lastPresenceMs = millis();
    if (keylessUnlockEnabled) sendEvent("KEYLESS_READY");
  }
  void onDisconnect(BLEServer *server) override {
    bleConnected = false;
    bleTimeSyncedThisConnection = false;
    bleConnectedAtMs = 0;
    bleConnId = 0;
    blePeerAddressValid = false;
    resetKeylessRssiSamples();
    rssiReadPending = false;
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
    awayThresholdHitCount = 0;
    if (keylessSessionActive) triggerAwayAction("BLE_DISCONNECT");
    BLEDevice::startAdvertising();
  }
  void onDisconnect(BLEServer *server, esp_ble_gatts_cb_param_t *param) override {
    bleConnected = false;
    bleTimeSyncedThisConnection = false;
    bleConnectedAtMs = 0;
    bleConnId = 0;
    blePeerAddressValid = false;
    resetKeylessRssiSamples();
    rssiReadPending = false;
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
    awayThresholdHitCount = 0;
    if (keylessSessionActive) triggerAwayAction("BLE_DISCONNECT");
    BLEDevice::startAdvertising();
  }
};

static void handleGapEvent(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  if (event != ESP_GAP_BLE_READ_RSSI_COMPLETE_EVT || !param) return;
  rssiReadPending = false;
  if (param->read_rssi_cmpl.status != ESP_BT_STATUS_SUCCESS) return;
  latestPeerRssi = param->read_rssi_cmpl.rssi;
  pushKeylessRssiSample(latestPeerRssi);
}

class WriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    std::string value = characteristic->getValue();
    if (value.empty()) return;
    String payload;
    payload.reserve(value.size());
    for (size_t i = 0; i < value.size(); i++) payload += (char)value[i];
    payload.trim();
    Serial.println("RX: " + payload);
    blinkStatusLed();
    handleCommandPayloadV2(payload);
  }
};

class TimeWriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    std::string value = characteristic->getValue();
    if (value.empty()) return;
    String payload;
    payload.reserve(value.size());
    for (size_t i = 0; i < value.size(); i++) payload += (char)value[i];
    payload.trim();
    blinkStatusLed();
    uint64_t epoch = parseEpochText(payload);
    if (epoch == 0) return;
    if (lastSyncedEpochMs > 0 && epoch + 300000ULL < lastSyncedEpochMs) return;
    setDeviceEpochMs(epoch);
    Serial.println("TIME OK: " + formatChinaTime(epoch));
  }
};

static void setupBle() {
  BLEDevice::init(bleDeviceName.c_str());
  BLEDevice::setCustomGapHandler(handleGapEvent);
  BLEDevice::setMTU(185);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());
  BLEService *service = bleServer->createService(SERVICE_UUID);
  BLEService *timeService = bleServer->createService(TIME_SERVICE_UUID);
  BLEService *configService = bleServer->createService(CONFIG_SERVICE_UUID);

  writeNotifyCharacteristic = service->createCharacteristic(
    WRITE_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE |
      BLECharacteristic::PROPERTY_WRITE_NR |
      BLECharacteristic::PROPERTY_READ |
      BLECharacteristic::PROPERTY_NOTIFY
  );
  writeNotifyCharacteristic->addDescriptor(new BLE2902());
  writeNotifyCharacteristic->setValue(std::string("READY"));
  writeNotifyCharacteristic->setCallbacks(new WriteCallbacks());

  notifyCharacteristic = service->createCharacteristic(NOTIFY_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  notifyCharacteristic->addDescriptor(new BLE2902());
  notifyCharacteristic->setValue(std::string("READY"));

  BLECharacteristic *timeWriteCharacteristic = timeService->createCharacteristic(TIME_WRITE_CHAR_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR | BLECharacteristic::PROPERTY_READ);
  timeWriteCharacteristic->setCallbacks(new TimeWriteCallbacks());
  timeWriteCharacteristic->setValue(std::string("0"));

  deviceInfoCharacteristic = configService->createCharacteristic(DEVICE_INFO_CHAR_UUID, BLECharacteristic::PROPERTY_READ);
  keylessConfigCharacteristic = configService->createCharacteristic(KEYLESS_CONFIG_CHAR_UUID, BLECharacteristic::PROPERTY_READ);
  updateConfigCharacteristics();

  service->start();
  timeService->start();
  configService->start();
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->addServiceUUID(TIME_SERVICE_UUID);
  advertising->addServiceUUID(CONFIG_SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->setMinPreferred(0x06);
  advertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();
  Serial.println("SmartKey BLE ready: " + bleDeviceName);
}

static void actionTask(void *param) {
  (void)param;
  QueuedAction item;
  while (true) {
    if (xQueueReceive(actionQueue, &item, portMAX_DELAY) == pdPASS) executeActionByCommand(item);
  }
}

static void checkAwayLock() {
  if ((!awayLockEnabled && !awayPowerOffEnabled) || !vehicleUnlocked || !keylessSessionActive || keylessAutoLockPending) return;
  if (lastPresenceMs == 0) return;
  if (millis() - lastPresenceMs < KEYLESS_PRESENCE_TIMEOUT_MS) return;
  triggerAwayAction("HEARTBEAT_TIMEOUT");
}

static void triggerAwayAction(const String &reason) {
  if (!keylessSessionActive || keylessAutoLockPending) return;
  keylessAutoLockPending = true;
  Serial.println("Keyless away action: " + reason);
  if (awayLockEnabled) {
    if (!enqueueAction("AUTO_LOCK", "无感解锁锁车")) {
      keylessAutoLockPending = false;
    }
    return;
  }
  if (awayPowerOffEnabled) {
    setKeyPower(false);
    sendEvent("KEYLESS_STATUS", "POWER_OFF");
  }
  vehicleUnlocked = false;
  keylessSessionActive = false;
  keylessAuthPending = false;
  unlockThresholdHitCount = 0;
  awayThresholdHitCount = 0;
}

static String buildPingStatusMessage() {
  String payload = "ALIVE";
  payload += ",RSSI=" + String(latestPeerRssi);
  payload += ",RSSI_MID=" + String(filteredKeylessRssi());
  payload += ",TIME=" + formatChinaTime(nowEpochMs());
  payload += ",SESSION=" + String(keylessSessionActive ? 1 : 0);
  payload += ",POWER=" + String(keyPowerOn ? 1 : 0);
  payload += ",UNLOCKED=" + String(vehicleUnlocked ? 1 : 0);
  payload += ",UNLOCK_TH=" + String(keylessUnlockThreshold());
  payload += ",LOCK_TH=" + String(keylessAwayThreshold());
  return payload;
}

static void pollPeerRssi() {
  if (!bleConnected || !blePeerAddressValid || rssiReadPending) return;
  if (millis() - lastRssiPollAtMs < KEYLESS_RSSI_POLL_INTERVAL_MS) return;
  lastRssiPollAtMs = millis();
  if (esp_ble_gap_read_rssi(blePeerAddress) == ESP_OK) rssiReadPending = true;
}

static void checkKeylessState() {
  if (!bleConnected || !blePeerAddressValid || !keylessUnlockEnabled) return;
  if (keylessAuthPending && millis() - keylessAuthRequestedAtMs > KEYLESS_AUTH_REQUEST_TIMEOUT_MS) {
    keylessAuthPending = false;
    unlockThresholdHitCount = 0;
  }
  if (latestPeerRssi <= -127) return;
  int currentRssi = filteredKeylessRssi();
  int unlockThreshold = keylessUnlockThreshold();
  int awayThreshold = keylessAwayThreshold();
  if (!keylessSessionActive) {
    awayThresholdHitCount = 0;
    if (currentRssi >= unlockThreshold) {
      if (unlockThresholdHitCount < KEYLESS_TRIGGER_HIT_TARGET) unlockThresholdHitCount++;
    } else {
      unlockThresholdHitCount = 0;
    }
    if (unlockThresholdHitCount >= KEYLESS_TRIGGER_HIT_TARGET && !keylessAuthPending) {
      keylessAuthPending = true;
      keylessAuthRequestedAtMs = millis();
      sendEvent("KEYLESS_AUTH_REQUEST", "UNLOCK");
    }
    return;
  }
  unlockThresholdHitCount = 0;
  if (currentRssi <= awayThreshold) {
    if (awayThresholdHitCount < KEYLESS_TRIGGER_HIT_TARGET) awayThresholdHitCount++;
  } else {
    awayThresholdHitCount = 0;
  }
  if (awayThresholdHitCount >= KEYLESS_TRIGGER_HIT_TARGET) triggerAwayAction("RSSI_LOW");
}

static void checkKeyPowerAutoOff() {
  if (!keyPowerOn || keyPowerOffAtMs == 0 || actionRunning) return;
  if ((int32_t)(millis() - keyPowerOffAtMs) < 0) return;
  setKeyPower(false);
}

static void checkBleTimeGuard() {
  if (!bleConnected || bleTimeSyncedThisConnection || bleConnectedAtMs == 0) return;
  if (millis() - bleConnectedAtMs < 5000UL) return;
  Serial.println("BLE disconnect: missing time sync");
  if (bleServer) bleServer->disconnect(bleConnId);
  bleConnected = false;
  bleConnectedAtMs = 0;
  bleConnId = 0;
  BLEDevice::startAdvertising();
}

static void updateStatusLed() {
  if (!statusLedOn) return;
  if ((int32_t)(millis() - ledOffAtMs) >= 0) {
    digitalWrite(STATUS_LED_GPIO, LOW);
    statusLedOn = false;
  }
}

static void factoryResetAndReboot() {
  prefs.clear();
  sendAck("OK|FACTORY_RESET|REBOOT");
  delay(300);
  ESP.restart();
}

static void checkFactoryButton() {
  if (millis() < 3000UL) return;
  uint32_t now = millis();
  bool pressed = digitalRead(FACTORY_BUTTON_GPIO) == LOW;
  if (pressed != factoryButtonLastPressed) {
    if (now - factoryButtonLastChangeMs < 35UL) return;
    factoryButtonLastChangeMs = now;
    factoryButtonLastPressed = pressed;
    if (pressed) {
      factoryButtonDownAtMs = now;
      factoryResetArmed = true;
      return;
    }
    uint32_t pressMs = factoryButtonDownAtMs == 0 ? 0 : now - factoryButtonDownAtMs;
    factoryButtonDownAtMs = 0;
    if (pressMs > 60UL && pressMs < 1200UL) {
      if (factoryButtonClickCount == 0 || now - factoryButtonFirstClickMs > 700UL) {
        factoryButtonFirstClickMs = now;
        factoryButtonClickCount = 1;
      } else {
        factoryButtonClickCount++;
      }
      if (factoryButtonClickCount >= 2) {
        factoryButtonClickCount = 0;
        sendAck("OK|REBOOT|BUTTON_DOUBLE_CLICK");
        delay(250);
        ESP.restart();
      }
    }
    factoryResetArmed = false;
    return;
  }
  if (!pressed && factoryButtonClickCount > 0 && now - factoryButtonFirstClickMs > 700UL) {
    if (factoryButtonClickCount == 1) {
      if (startConfigAp()) sendAck("OK|DEBUG_ON|AP_ON");
      else sendAck("ERR|DEBUG_ON|AP_PASSWORD_TOO_SHORT");
    }
    factoryButtonClickCount = 0;
  }
  if (factoryResetArmed && now - factoryButtonDownAtMs >= 5000UL) {
    factoryResetArmed = false;
    factoryButtonClickCount = 0;
    factoryResetAndReboot();
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  loadConfig();
  initPins();
  blinkStartupLed();
  lastPresenceMs = millis();
  actionQueue = xQueueCreate(8, sizeof(QueuedAction));
  xTaskCreatePinnedToCore(actionTask, "actionTask", 4096, nullptr, 1, nullptr, 1);
  setupBle();
  Serial.println(isAdminConfigured() ? "Admin password configured" : "Admin password not configured");
}

void loop() {
  if (apStarted) server.handleClient();
  forceIdleOutputsLow();
  checkBleTimeGuard();
  pollPeerRssi();
  checkKeylessState();
  checkAwayLock();
  checkKeyPowerAutoOff();
  updateStatusLed();
  checkFactoryButton();
  delay(5);
}
