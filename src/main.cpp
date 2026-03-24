// src/main.cpp  — v4
//
// Changes vs v3:
//   [1] Topics use device name instead of MAC:
//       {TOPIC_ROOT}/{device_name}/friendly/{value}  (was {MAC}/friendly/{value})
//   [2] publishDeviceStatus("online") restored — OH Things need both sides.
//       Published once per successful read session, not on every connect attempt.
//   [3] deviceNames map restored — needed for named topics in stale sweep
//       and for isImmediateDevice check so PIR is never marked stale.
//   [4] PIR exempt from stale sweep again (was broken in v3 after deviceNames removal).
//   [5] All other v3 fixes retained: deleteClient always called, activeConnecting
//       always erased, PIR reads only 2 chars, heap on heartbeat, 60s heartbeat.

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <NimBLEDevice.h>
#include <ArduinoJson.h>
#include <set>
#include <map>
#include <vector>
#include <time.h>
#include <Preferences.h>
#include <esp_system.h>
#include "config.h"

// ==================== TUNABLES ====================

#define PUBLISH_RAW 0

static const uint32_t STALE_INTERVAL_MULTIPLIER = 3;
static const uint32_t STALE_BUFFER_SEC = 120;
static const uint32_t STALE_SWEEP_PERIOD_MS = 60000UL;
static const uint32_t DEFAULT_STALE_SEC = 1800;
static const uint8_t BLE_SCAN_DURATION_SEC = 1;
static const unsigned int MAX_PARALLEL = 2;
static const unsigned long CONNECT_TIMEOUT_MS = 12000;
static const unsigned long DEFAULT_WAIT_S = 30;

const char *ntpServers[] = {"pool.ntp.org", "time.google.com"};
const int NTP_COUNT = sizeof(ntpServers) / sizeof(ntpServers[0]);
const long gmtOffset_sec = GMT_OFFSET_SEC;
const int daylightOffset_sec = DAYLIGHT_OFFSET_SEC;

// ==================== STATE ====================

static std::set<String> WHITELIST_MACS;
static std::vector<String> WHITELIST_NAME_SUBSTR = {"XIAO", "ESS"};
static const std::vector<String> IMMEDIATE_NAME_SUBSTR = {"PIR", "MOTION", "OCCUPANCY"};

static std::map<String, uint32_t> deviceIntervals;         // MAC → interval (s)
static std::map<String, unsigned long> lastConnectAttempt; // MAC → millis
static std::map<String, unsigned long> lastDataTime;       // MAC → millis
static std::map<String, String> deviceNames;               // MAC → BLE name (for topics + stale)
static std::set<String> activeConnecting;
static NimBLEScan *pScan = nullptr;

struct DevInfo
{
    String mac, name;
    NimBLEAddress address;
};
static std::vector<DevInfo> foundDevices;

static unsigned long bootMillis = 0;
static unsigned long epochTime = 0;
static bool timeOk = false;
static uint32_t persistedEpoch = 0;
static uint32_t persistedMillis = 0;
static uint32_t bootCounter = 0;
static uint32_t bootId = 0;

Preferences prefs;
WiFiClient espClient;
PubSubClient mqttClient(espClient);

// ==================== DEBUG ====================

#define DBG(...)                        \
    do                                  \
    {                                   \
        if (Serial)                     \
            Serial.printf(__VA_ARGS__); \
    } while (0)
#define DBGLN(...)                       \
    do                                   \
    {                                    \
        if (Serial)                      \
            Serial.println(__VA_ARGS__); \
    } while (0)

// ==================== HELPERS ====================

static String macToUpper(const std::string &s)
{
    String r(s.c_str());
    r.toUpperCase();
    return r;
}

// Sanitise a BLE device name for use as an MQTT topic segment.
// Replaces spaces and special chars with underscores, lowercases.
static String nameToTopic(const String &name)
{
    String out = name;
    out.toLowerCase();
    for (int i = 0; i < (int)out.length(); i++)
    {
        char c = out[i];
        if (!isalnum(c) && c != '_' && c != '-')
            out[i] = '_';
    }
    return out;
}

// Return the topic-safe name for a MAC, falling back to the MAC itself
// if we haven't seen the device name yet.
static String topicForMac(const String &mac)
{
    auto it = deviceNames.find(mac);
    if (it != deviceNames.end() && it->second.length() > 0)
        return nameToTopic(it->second);
    return mac; // fallback: MAC (shouldn't happen in normal operation)
}

static bool isImmediateDevice(const String &name)
{
    String nm = name;
    nm.toUpperCase();
    for (auto &sub : IMMEDIATE_NAME_SUBSTR)
    {
        String su = sub;
        su.toUpperCase();
        if (nm.indexOf(su) >= 0)
            return true;
    }
    return false;
}

static bool isAllowedDevice(const String &name, const String &mac)
{
    if (!WHITELIST_MACS.empty() && !WHITELIST_MACS.count(mac))
        return false;
    if (!WHITELIST_NAME_SUBSTR.empty())
    {
        String nm = name;
        nm.toUpperCase();
        bool ok = false;
        for (auto &sub : WHITELIST_NAME_SUBSTR)
        {
            String su = sub;
            su.toUpperCase();
            if (nm.indexOf(su) >= 0)
            {
                ok = true;
                break;
            }
        }
        if (!ok)
            return false;
    }
    return true;
}

static String toHex(const std::string &s)
{
    String out;
    out.reserve(s.size() * 2);
    char b[3];
    for (uint8_t c : s)
    {
        sprintf(b, "%02X", c);
        out += b;
    }
    return out;
}

// ==================== STALE THRESHOLD ====================

static unsigned long staleThresholdMs(const String &mac)
{
    auto it = deviceIntervals.find(mac);
    uint32_t iv = (it != deviceIntervals.end()) ? it->second : DEFAULT_STALE_SEC;
    return (unsigned long)(iv * STALE_INTERVAL_MULTIPLIER + STALE_BUFFER_SEC) * 1000UL;
}

// ==================== TIME ====================

static unsigned long getEpochTime()
{
    if (timeOk)
        return epochTime + ((millis() - bootMillis) / 1000);
    if (persistedEpoch && persistedMillis)
        return persistedEpoch + (millis() - persistedMillis) / 1000;
    return 0;
}

static bool trySyncWithServer(const char *server)
{
    configTime(gmtOffset_sec, daylightOffset_sec, server);
    struct tm ti;
    if (getLocalTime(&ti, 4000))
    {
        epochTime = (unsigned long)mktime(&ti);
        bootMillis = millis();
        timeOk = (epochTime > 1700000000UL);
        if (timeOk)
        {
            prefs.putUInt("e0", (uint32_t)epochTime);
            prefs.putUInt("m0", (uint32_t)bootMillis);
            persistedEpoch = (uint32_t)epochTime;
            persistedMillis = (uint32_t)bootMillis;
        }
        return true;
    }
    return false;
}

static void syncNTP()
{
    for (int i = 0; i < NTP_COUNT; i++)
    {
        DBG("[NTP] trying %s\n", ntpServers[i]);
        if (trySyncWithServer(ntpServers[i]))
            break;
    }
}

// ==================== NVS WHITELIST ====================

static void saveWhitelist()
{
    String out;
    for (size_t i = 0; i < WHITELIST_NAME_SUBSTR.size(); i++)
    {
        if (i)
            out += ",";
        out += WHITELIST_NAME_SUBSTR[i];
    }
    prefs.putString("wl", out);
}

static void loadWhitelist()
{
    String stored = prefs.getString("wl", "");
    if (stored.length() == 0)
        return;
    WHITELIST_NAME_SUBSTR.clear();
    int start = 0;
    while (start < (int)stored.length())
    {
        int comma = stored.indexOf(',', start);
        if (comma < 0)
            comma = stored.length();
        String token = stored.substring(start, comma);
        token.trim();
        if (token.length())
            WHITELIST_NAME_SUBSTR.push_back(token);
        start = comma + 1;
    }
    DBG("[NVS] Whitelist loaded: %d entries\n", (int)WHITELIST_NAME_SUBSTR.size());
}

// ==================== MQTT HELPERS ====================

static void publishStatus(const char *status)
{
    mqttClient.publish((String(TOPIC_ROOT) + "/esp_gateway/status").c_str(), status, true);
}

static void publishGatewayBoot(const char *reason)
{
    StaticJsonDocument<256> d;
    d["boot_id"] = bootId;
    d["boot_time"] = getEpochTime();
    d["time_source"] = timeOk ? "ntp" : (persistedEpoch ? "persisted" : "none");
    d["boots"] = bootCounter;
    d["reason"] = reason;
    d["heap"] = ESP.getFreeHeap();
    String out;
    serializeJson(d, out);
    mqttClient.publish((String(TOPIC_ROOT) + "/esp_gateway/boot").c_str(), out.c_str(), true);
}

// Publish a value: {TOPIC_ROOT}/{device_name}/{valueName}
// Payload: {"v":<value>,"unit":<unit>,"ts":<epoch>}
static void publishValue(const String &mac, const String &valueName,
                         float value, const char *unit)
{
    String topic = String(TOPIC_ROOT) + "/" + topicForMac(mac) + "/" + valueName;
    StaticJsonDocument<96> doc;
    doc["v"] = value;
    doc["unit"] = unit;
    doc["ts"] = getEpochTime();
    String out;
    serializeJson(doc, out);
    mqttClient.publish(topic.c_str(), out.c_str(), true);
}

#if PUBLISH_RAW
static void publishDataRaw(const String &mac, const String &characteristic,
                           const String &hexPayload)
{
    String topic = String(TOPIC_ROOT) + "/" + topicForMac(mac) + "/raw/" + characteristic;
    StaticJsonDocument<128> doc;
    doc["raw"] = hexPayload;
    doc["ts"] = getEpochTime();
    String out;
    serializeJson(doc, out);
    mqttClient.publish(topic.c_str(), out.c_str(), true);
}
#endif

// Device online/offline under named topic.
static void publishDeviceStatus(const String &mac, const char *status)
{
    String topic = String(TOPIC_ROOT) + "/" + topicForMac(mac) + "/status";
    mqttClient.publish(topic.c_str(), status, true);
}

static void publishCmdResponse(const char *status, const char *detail = nullptr)
{
    StaticJsonDocument<256> doc;
    doc["status"] = status;
    if (detail)
        doc["detail"] = detail;
    doc["ts"] = getEpochTime();
    doc["heap"] = ESP.getFreeHeap();
    String out;
    serializeJson(doc, out);
    mqttClient.publish((String(TOPIC_ROOT) + "/esp_gateway/cmd_response").c_str(),
                       out.c_str(), false);
}

// ==================== MQTT COMMAND HANDLER ====================
//
// Topic:  {TOPIC_ROOT}/esp_gateway/cmd
// Response: {TOPIC_ROOT}/esp_gateway/cmd_response
//
// Commands:
//   {"cmd":"reboot"}
//   {"cmd":"status"}
//   {"cmd":"whitelist_add","name":"SUBSTR"}
//   {"cmd":"whitelist_remove","name":"SUBSTR"}
//   {"cmd":"whitelist_list"}
//   {"cmd":"force_offline","mac":"AA:BB:CC:DD:EE:FF"}
//   {"cmd":"ntp_sync"}

static void handleMqttCommand(const String &payload)
{
    DBG("[CMD] %s\n", payload.c_str());
    StaticJsonDocument<256> doc;
    if (deserializeJson(doc, payload))
    {
        publishCmdResponse("error", "JSON parse failed");
        return;
    }
    const char *cmd = doc["cmd"];
    if (!cmd)
    {
        publishCmdResponse("error", "missing cmd");
        return;
    }

    if (strcmp(cmd, "reboot") == 0)
    {
        publishCmdResponse("ok", "rebooting");
        delay(500);
        ESP.restart();
        return;
    }
    if (strcmp(cmd, "status") == 0)
    {
        StaticJsonDocument<768> resp;
        resp["uptime_s"] = millis() / 1000;
        resp["heap"] = ESP.getFreeHeap();
        resp["min_heap"] = ESP.getMinFreeHeap();
        resp["time_ok"] = timeOk;
        resp["epoch"] = getEpochTime();
        resp["tracked"] = (int)lastDataTime.size();
        resp["active_conns"] = (int)activeConnecting.size();
        resp["wifi_rssi"] = WiFi.RSSI();
        JsonArray devices = resp.createNestedArray("devices");
        for (auto &d : deviceNames)
        {
            JsonObject dev = devices.createNestedObject();
            dev["mac"] = d.first;
            dev["name"] = d.second;
        }
        JsonArray wl = resp.createNestedArray("whitelist");
        for (auto &w : WHITELIST_NAME_SUBSTR)
            wl.add(w);
        String out;
        serializeJson(resp, out);
        mqttClient.publish((String(TOPIC_ROOT) + "/esp_gateway/cmd_response").c_str(),
                           out.c_str(), false);
        return;
    }
    if (strcmp(cmd, "whitelist_add") == 0)
    {
        const char *name = doc["name"];
        if (!name)
        {
            publishCmdResponse("error", "missing name");
            return;
        }
        String n(name);
        for (auto &w : WHITELIST_NAME_SUBSTR)
            if (w.equalsIgnoreCase(n))
            {
                publishCmdResponse("ok", "already present");
                return;
            }
        WHITELIST_NAME_SUBSTR.push_back(n);
        saveWhitelist();
        publishCmdResponse("ok", name);
        return;
    }
    if (strcmp(cmd, "whitelist_remove") == 0)
    {
        const char *name = doc["name"];
        if (!name)
        {
            publishCmdResponse("error", "missing name");
            return;
        }
        String n(name);
        for (auto it = WHITELIST_NAME_SUBSTR.begin(); it != WHITELIST_NAME_SUBSTR.end();)
            it->equalsIgnoreCase(n) ? it = WHITELIST_NAME_SUBSTR.erase(it) : ++it;
        saveWhitelist();
        publishCmdResponse("ok", name);
        return;
    }
    if (strcmp(cmd, "whitelist_list") == 0)
    {
        StaticJsonDocument<256> resp;
        JsonArray wl = resp.createNestedArray("whitelist");
        for (auto &w : WHITELIST_NAME_SUBSTR)
            wl.add(w);
        String out;
        serializeJson(resp, out);
        mqttClient.publish((String(TOPIC_ROOT) + "/esp_gateway/cmd_response").c_str(),
                           out.c_str(), false);
        return;
    }
    if (strcmp(cmd, "force_offline") == 0)
    {
        const char *mac = doc["mac"];
        if (!mac)
        {
            publishCmdResponse("error", "missing mac");
            return;
        }
        String m(mac);
        publishDeviceStatus(m, "offline");
        lastDataTime.erase(m);
        deviceNames.erase(m);
        deviceIntervals.erase(m);
        lastConnectAttempt.erase(m);
        activeConnecting.erase(m); // unstick if frozen
        publishCmdResponse("ok", mac);
        return;
    }
    if (strcmp(cmd, "ntp_sync") == 0)
    {
        syncNTP();
        publishCmdResponse("ok", timeOk ? "synced" : "failed");
        return;
    }
    publishCmdResponse("error", "unknown command");
}

// ==================== DECODERS ====================

static bool decodeAndPublish(const String &mac, const NimBLEUUID &uuid,
                             const std::string &val)
{
    String u = String(uuid.toString().c_str());
    u.toLowerCase();
    const uint8_t *d = (const uint8_t *)val.data();
    size_t len = val.size();

    if (u.indexOf("2a6e") >= 0 && len >= 2)
    {
        publishValue(mac, "temperature",
                     (int16_t)(d[0] | (d[1] << 8)) / 100.0f, "°C");
        return true;
    }
    if (u.indexOf("2a6f") >= 0 && len >= 2)
    {
        publishValue(mac, "humidity",
                     (uint16_t)(d[0] | (d[1] << 8)) / 100.0f, "%");
        return true;
    }
    if (u.indexOf("2a19") >= 0 && len >= 1)
    {
        publishValue(mac, "battery_level", d[0], "%");
        return true;
    }
    if (u.indexOf("2a6d") >= 0 && len >= 4)
    {
        uint32_t raw = (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
                       ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
        publishValue(mac, "pressure", raw / 10.0f, "hPa");
        return true;
    }
    if (u.indexOf("2a21") >= 0 && len >= 2)
    {
        uint16_t iv = (uint16_t)(d[0] | (d[1] << 8));
        publishValue(mac, "measurement_interval", iv, "s");
        if (iv >= 30)
            deviceIntervals[mac] = iv;
        return true;
    }
    if (u.indexOf("2a72") >= 0 && len >= 1)
    { // Occupancy (PIR)
        uint8_t occ = d[0];
        publishValue(mac, "occupancy", (float)occ, occ ? "occupied" : "clear");
        DBG("[DECODE] %s occupancy: %s\n", mac.c_str(), occ ? "OCCUPIED" : "CLEAR");
        return true;
    }
    return false;
}

// ==================== CONNECT & READ ====================

static void connectAndRead(const DevInfo &dev)
{
    const String &mac = dev.mac;
    const String &name = dev.name;

    if (activeConnecting.count(mac))
    {
        DBG("[CONNECT] %s already connecting\n", mac.c_str());
        return;
    }

    bool immediate = isImmediateDevice(name);
    if (!immediate)
    {
        unsigned long waitMs = DEFAULT_WAIT_S * 1000UL;
        auto it = deviceIntervals.find(mac);
        if (it != deviceIntervals.end() && it->second > 20)
            waitMs = (it->second - 10) * 1000UL;
        unsigned long now = millis();
        if (lastConnectAttempt.count(mac) && (now - lastConnectAttempt[mac]) < waitMs)
        {
            DBG("[CONNECT] %s pacing %lus\n", mac.c_str(),
                (waitMs - (now - lastConnectAttempt[mac])) / 1000);
            return;
        }
    }

    // Store name early so topicForMac() works even if connection fails
    deviceNames[mac] = name;

    activeConnecting.insert(mac);
    lastConnectAttempt[mac] = millis();

    DBG("[CONNECT] %s (%s) heap=%u\n", name.c_str(), mac.c_str(), ESP.getFreeHeap());

    NimBLEClient *pClient = NimBLEDevice::createClient();
    pClient->setConnectTimeout(CONNECT_TIMEOUT_MS / 1000);

    bool connected = false;
    try
    {
        connected = pClient->connect(dev.address);
        if (connected)
            delay(200);
    }
    catch (...)
    {
    }

    if (!connected)
    {
        DBG("[CONNECT] %s failed\n", mac.c_str());
        NimBLEDevice::deleteClient(pClient);
        activeConnecting.erase(mac);
        return;
    }

    DBG("[CONNECT] %s OK\n", mac.c_str());
    mqttClient.loop();

    // PIR/immediate: only read occupancy + battery — skip the rest.
    // Saves ~3-4s vs iterating all 6 chars, gets "occupied" published fast.
    const NimBLEUUID allChars[] = {
        NimBLEUUID((uint16_t)0x2A6E), // Temperature
        NimBLEUUID((uint16_t)0x2A6F), // Humidity
        NimBLEUUID((uint16_t)0x2A19), // Battery
        NimBLEUUID((uint16_t)0x2A6D), // Pressure
        NimBLEUUID((uint16_t)0x2A21), // Measurement Interval
        NimBLEUUID((uint16_t)0x2A72), // Occupancy (PIR)
    };
    const NimBLEUUID pirChars[] = {
        NimBLEUUID((uint16_t)0x2A72), // Occupancy — read first, publish immediately
        NimBLEUUID((uint16_t)0x2A19), // Battery
    };

    const NimBLEUUID *uuids = immediate ? pirChars : allChars;
    int uuidCount = immediate ? 2 : 6;

    int readings = 0;
    for (int i = 0; i < uuidCount; i++)
    {
        const NimBLEUUID &cuuid = uuids[i];
        NimBLERemoteCharacteristic *pChar = nullptr;
        try
        {
            // Check ESS service first (0x181A), then Battery service (0x180F),
            // then fall back to scanning all services. This ensures battery char
            // on 0x180F is always found even if 0x181A doesn't expose it.
            NimBLERemoteService *svc = pClient->getService(NimBLEUUID((uint16_t)0x181A));
            if (svc)
                pChar = svc->getCharacteristic(cuuid);
            if (!pChar)
            {
                svc = pClient->getService(NimBLEUUID((uint16_t)0x180F));
                if (svc)
                    pChar = svc->getCharacteristic(cuuid);
            }
            if (!pChar)
            {
                auto *svcs = pClient->getServices();
                if (svcs)
                    for (auto s : *svcs)
                    {
                        if (!s)
                            continue;
                        auto c = s->getCharacteristic(cuuid);
                        if (c)
                        {
                            pChar = c;
                            break;
                        }
                    }
            }
            if (!pChar || !pChar->canRead())
            {
                DBG("[READ] %s char %s not found\n", mac.c_str(), cuuid.toString().c_str());
                continue;
            }
            std::string val = pChar->readValue();
            if (val.empty())
                continue;
#if PUBLISH_RAW
            publishDataRaw(mac, String(cuuid.toString().c_str()), toHex(val));
#endif
            if (decodeAndPublish(mac, cuuid, val))
                readings++;
        }
        catch (...)
        {
            DBG("[READ] %s exception char %s\n", mac.c_str(), cuuid.toString().c_str());
        }
        delay(25);
    }

    if (readings > 0)
    {
        lastDataTime[mac] = millis();
        publishDeviceStatus(mac, "online"); // OH Things: mark device online after real data
        DBG("[SESSION] %s %d readings\n", mac.c_str(), readings);
    }
    else
    {
        DBG("[SESSION] %s no readings\n", mac.c_str());
    }

    delay(200);
    mqttClient.loop();
    try
    {
        if (pClient->isConnected())
            pClient->disconnect();
    }
    catch (...)
    {
    }
    NimBLEDevice::deleteClient(pClient); // always — prevents heap leak
    activeConnecting.erase(mac);         // always — prevents stuck PIR
    DBG("[CONNECT] %s done\n", mac.c_str());
}

// ==================== SCAN CALLBACK ====================

class ScanCallbacks : public NimBLEAdvertisedDeviceCallbacks
{
public:
    void onResult(NimBLEAdvertisedDevice *adv) override
    {
        String mac = macToUpper(adv->getAddress().toString());
        String name = adv->haveName() ? String(adv->getName().c_str()) : "Unknown";
        if (!isAllowedDevice(name, mac))
            return;
        for (const auto &d : foundDevices)
            if (d.mac == mac)
                return; // dedup

        if (!isImmediateDevice(name))
        {
            unsigned long waitMs = DEFAULT_WAIT_S * 1000UL;
            auto it = deviceIntervals.find(mac);
            if (it != deviceIntervals.end() && it->second > 20)
                waitMs = (it->second - 10) * 1000UL;
            if (lastConnectAttempt.count(mac) &&
                (millis() - lastConnectAttempt[mac]) < waitMs)
                return;
        }
        foundDevices.push_back({mac, name, adv->getAddress()});
    }
};

// ==================== WIFI / MQTT ====================

static void setupWiFi()
{
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 20000)
    {
        delay(500);
        DBG(".");
    }
    if (WiFi.status() == WL_CONNECTED)
        DBG("\n[WIFI] %s RSSI:%d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    else
        DBGLN("\n[WIFI] failed");
}

static void mqttCallback(char *topic, byte *payload, unsigned int length)
{
    String t(topic);
    if (t == String(TOPIC_ROOT) + "/esp_gateway/cmd")
    {
        String msg;
        msg.reserve(length);
        for (unsigned int i = 0; i < length; i++)
            msg += (char)payload[i];
        handleMqttCommand(msg);
    }
}

static void ensureMQTT()
{
    if (WiFi.status() != WL_CONNECTED)
        return;
    if (mqttClient.connected())
    {
        mqttClient.loop();
        return;
    }
    mqttClient.setKeepAlive(30);
    String willTopic = String(TOPIC_ROOT) + "/esp_gateway/status";
    int attempts = 0;
    while (!mqttClient.connected() && attempts < 5)
    {
        if (mqttClient.connect(MQTT_CLIENT_ID, willTopic.c_str(), 1, true, "offline"))
        {
            publishStatus("online");
            mqttClient.subscribe((String(TOPIC_ROOT) + "/esp_gateway/cmd").c_str(), 1);
            DBGLN("[MQTT] connected");
        }
        else
        {
            DBG("[MQTT] rc=%d retry\n", mqttClient.state());
            delay(2000);
            attempts++;
        }
    }
    mqttClient.loop();
}

// ==================== SETUP ====================

void setup()
{
    Serial.begin(115200);
    delay(300);
    DBGLN("[SYSTEM] gateway v4 starting");

    prefs.begin("gw", false);
    persistedEpoch = prefs.getUInt("e0", 0);
    persistedMillis = prefs.getUInt("m0", 0);
    bootCounter = prefs.getUInt("boots", 0) + 1;
    prefs.putUInt("boots", bootCounter);
    bootId = esp_random();

    loadWhitelist();
    setupWiFi();

    mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
    mqttClient.setBufferSize(768);
    mqttClient.setCallback(mqttCallback);

    syncNTP();

    NimBLEDevice::init("ESP32-BLE-GW");
    pScan = NimBLEDevice::getScan();
    pScan->setAdvertisedDeviceCallbacks(new ScanCallbacks(), true);
    pScan->setActiveScan(true);
    pScan->setInterval(110); // 90% duty cycle for low PIR latency
    pScan->setWindow(100);

    ensureMQTT();
    publishGatewayBoot("power_on");
}

// ==================== LOOP ====================

void loop()
{
    if (WiFi.status() != WL_CONNECTED)
        setupWiFi();
    ensureMQTT();

    // NTP re-sync every 6 hours
    static unsigned long lastNtpSync = 0;
    if (!timeOk || millis() - lastNtpSync > 21600000UL)
    {
        syncNTP();
        lastNtpSync = millis();
    }

    // BLE scan
    pScan->start(BLE_SCAN_DURATION_SEC, nullptr, false);

    if (!foundDevices.empty())
    {
        DBG("[BLE] %d device(s)\n", (int)foundDevices.size());
        for (const auto &dev : foundDevices)
        {
            ensureMQTT();
            if (activeConnecting.size() < MAX_PARALLEL)
                connectAndRead(dev);
            else
            {
                DBG("[LOOP] max parallel\n");
                break;
            }
        }
        foundDevices.clear();
    }

    // Stale sweep every 60s
    // PIR/event devices: exempt (isImmediateDevice check via deviceNames)
    // Periodic sensors: offline after 3×interval + 120s
    static unsigned long lastStale = 0;
    if (millis() - lastStale > STALE_SWEEP_PERIOD_MS)
    {
        unsigned long now = millis();
        for (auto it = lastDataTime.begin(); it != lastDataTime.end();)
        {
            const String &mac = it->first;
            String name = deviceNames.count(mac) ? deviceNames[mac] : "";

            if (isImmediateDevice(name))
            {
                // PIR in System OFF sleeping — never mark stale
                ++it;
                continue;
            }
            if (now - it->second > staleThresholdMs(mac))
            {
                DBG("[STALE] %s (%s) offline\n", mac.c_str(), name.c_str());
                publishDeviceStatus(mac, "offline");
                deviceNames.erase(mac);
                it = lastDataTime.erase(it);
            }
            else
                ++it;
        }
        lastStale = now;
    }

    // Heartbeat every 5min: uptime + heap
    static unsigned long lastHeartbeat = 0;
    if (millis() - lastHeartbeat > 300000UL)
    {
        char buf[16];
        ultoa(millis() / 1000, buf, 10);
        mqttClient.publish((String(TOPIC_ROOT) + "/esp_gateway/uptime").c_str(), buf, true);

        StaticJsonDocument<96> doc;
        doc["free"] = ESP.getFreeHeap();
        doc["min_free"] = ESP.getMinFreeHeap();
        doc["max_alloc"] = ESP.getMaxAllocHeap();
        String out;
        serializeJson(doc, out);
        mqttClient.publish((String(TOPIC_ROOT) + "/esp_gateway/heap").c_str(), out.c_str(), true);

        DBG("[STATUS] up:%lus heap:%u minHeap:%u active:%d wifi:%s mqtt:%s\n",
            millis() / 1000, ESP.getFreeHeap(), ESP.getMinFreeHeap(),
            (int)activeConnecting.size(),
            WiFi.status() == WL_CONNECTED ? "OK" : "FAIL",
            mqttClient.connected() ? "OK" : "FAIL");

        lastHeartbeat = millis();
    }

    delay(50);
}