# ESP32 BLE→MQTT Gateway

Scans for XIAO nRF52840 BLE sensor nodes, reads their GATT
characteristics, and publishes to MQTT. Replaces OpenHAB's native
BlueZ BLE integration which had a ghost-connection failure mode on
sensor reconnect.

---

## What it does

Runs a continuous 1s BLE scan. When a known sensor is found it
connects, reads all ESS characteristics, publishes to MQTT, then
disconnects. The sensor side never initiates the disconnect — the
gateway owns the full connection lifecycle to avoid crashing the
NimBLE stack mid-read.

MQTT topics: `{TOPIC_ROOT}/{device_name}/{measurement}`  
Payload: `{"v": 21.45, "unit": "°C", "ts": 1711234567}` (retained)

Periodic sensors (BME280, SI7021) are throttled — one read per
measurement interval. PIR occupancy sensors bypass throttle and
are never marked stale between events.

---

## Configuration

Copy `include/config.h.example` to `include/config.h` and fill in:

```cpp
#define WIFI_SSID      "your_ssid"
#define WIFI_PASSWORD  "your_password"
#define MQTT_SERVER    "192.168.x.x"
#define MQTT_PORT      1883
#define MQTT_CLIENT_ID "esp32-ble-gateway"
#define TOPIC_ROOT     "homeautomation/sensors"
```

---

## Command interface

Publish JSON to `{TOPIC_ROOT}/esp_gateway/cmd`:

| Command                                      | Effect                                               |
| -------------------------------------------- | ---------------------------------------------------- |
| `{"cmd":"reboot"}`                           | Restart the ESP32                                    |
| `{"cmd":"status"}`                           | Publish uptime, heap, tracked devices and their MACs |
| `{"cmd":"ntp_sync"}`                         | Force NTP resync                                     |
| `{"cmd":"whitelist_add","name":"SUBSTR"}`    | Add BLE name filter                                  |
| `{"cmd":"whitelist_remove","name":"SUBSTR"}` | Remove BLE name filter                               |
| `{"cmd":"force_offline","mac":"AA:BB:..."}`  | Mark device offline (get MAC from status response)   |

Response on `{TOPIC_ROOT}/esp_gateway/cmd_response`.

---

## Requirements

- PlatformIO in VS Code
- Any ESP32 board

---

## Related

Sensor firmware: [xiao-nrf52840-ble-sensors](https://github.com/dertobias/xiao-nrf52840-ble-sensors)

---

## License

MIT
