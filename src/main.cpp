/*
 * Zwift Click V2 -> ESP32-C3 -> OpenBikeControl (MyWhoosh)
 * Arduino / PlatformIO / NimBLE-Arduino 2.x
 *
 * BLE central: Zwift Click (FC82, RideOn, 0x23 key bitmap)
 * BLE peripheral: OpenBikeControl (GATT notifications)
 * Wi-Fi: _openbikecontrol._tcp mDNS, TCP port 36867
 *
 * This reproduces the previously tested OBC 3-byte button packets.
 * SHIFT_UP_R / SHIFT_DN_R -> OBC shift up/down.
 * Other keys are logged, not mapped to unverified power commands.
 */
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <cstring>

// ---------------- USER CONFIG ----------------
static const char* WIFI_SSID = "ap";
static const char* WIFI_PASSWORD = "tapeWAREc182545";
static constexpr uint16_t OBC_TCP_PORT = 36867;
static constexpr uint32_t CLICK_KEEPALIVE_MS = 5000;
static constexpr uint32_t CLICK_RIDEON_MS = 30000;
static constexpr uint32_t WIFI_RETRY_MS = 10000;
static constexpr uint32_t SCAN_RETRY_MS = 3000;

static const NimBLEUUID CLICK_SERVICE_NEW((uint16_t)0xFC82);
static const NimBLEUUID CLICK_SERVICE_OLD("00000001-19ca-4651-86e5-fa29dcdd09d1");
static const NimBLEUUID CLICK_MEAS_OLD("00000002-19ca-4651-86e5-fa29dcdd09d1");
static const NimBLEUUID CLICK_CTRL_OLD("00000003-19ca-4651-86e5-fa29dcdd09d1");
static const NimBLEUUID CLICK_RESP_OLD("00000004-19ca-4651-86e5-fa29dcdd09d1");

static const NimBLEUUID OBC_SERVICE("d273f680-d548-419d-b9d1-fa0472345229");
static const NimBLEUUID OBC_BUTTON("d273f681-d548-419d-b9d1-fa0472345229");
static const NimBLEUUID OBC_HAPTIC("d273f682-d548-419d-b9d1-fa0472345229");
static const NimBLEUUID OBC_APPINFO("d273f683-d548-419d-b9d1-fa0472345229");

static constexpr uint8_t MSG_BUTTON_STATE = 0x01;
static constexpr uint8_t SHIFT_UP = 0x01;
static constexpr uint8_t SHIFT_DOWN = 0x02;
static constexpr uint32_t CLICK_SHIFT_UP_R = 0x00002000;
static constexpr uint32_t CLICK_SHIFT_DOWN_R = 0x00004000;
static constexpr uint32_t CLICK_ALL_RELEASED = 0xFFFFFFFF;

static NimBLEServer* obcServer = nullptr;
static NimBLECharacteristic* obcButton = nullptr;
static bool obcConnected = false;
static WiFiServer tcpServer(OBC_TCP_PORT);
static WiFiClient tcpClient;
static bool tcpStarted = false;
static bool mdnsStarted = false;
static uint32_t lastWifiAttempt = 0;

static NimBLEClient* clickClient = nullptr;
static NimBLERemoteCharacteristic* clickCtrl = nullptr;
static NimBLERemoteCharacteristic* clickMeas = nullptr;
static NimBLERemoteCharacteristic* clickResp = nullptr;
static NimBLEAdvertisedDevice* clickCandidate = nullptr;
static volatile bool connectPending = false;
static volatile bool clickDisconnected = false;
static bool clickReady = false;
static bool scanning = false;
static uint32_t lastScanAttempt = 0;
static uint32_t lastKeepalive = 0;
static uint32_t lastRideOn = 0;
static uint32_t previousButtons = CLICK_ALL_RELEASED;

struct Btn { uint32_t mask; const char* name; };
static const Btn kButtons[] = {
  { 0x00000001, "LEFT" },   
  { 0x00000002, "UP" },     
  { 0x00000004, "RIGHT" },  
  { 0x00000008, "DOWN" },
  { 0x00000010, "A" },      
  { 0x00000020, "B" },      
  { 0x00000040, "Y" },      
  { 0x00000080, "Z" },  
  { 0x00000200, "SHFT_UP_L" }, 
  { 0x00000400, "SHFT_DN_L" },
  { 0x00000800, "POWERUP_L" }, 
  { 0x00001000, "ONOFF_L" },
  { 0x00002000, "SHFT_UP_R" }, 
  { 0x00004000, "SHFT_DN_R" },
  { 0x00010000, "POWERUP_R" }, 
  { 0x00020000, "ONOFF_R" },
};
static const size_t kNumButtons = sizeof(kButtons) / sizeof(kButtons[0]);

// BLE callbacks must not block: enqueue key transitions for the Arduino loop.
struct KeyEvent { uint8_t id; uint8_t state; };
static QueueHandle_t keyQueue = nullptr;

static void queueKey(uint8_t id, uint8_t state) {
    if (!keyQueue) return;
    KeyEvent event{id, state};
    if (xQueueSend(keyQueue, &event, 0) != pdTRUE)
        Serial.println("[OBC] key queue full");
}

static void processButtonMap(uint32_t bitmap) {
    const uint32_t changed = previousButtons ^ bitmap;
    if (changed & CLICK_SHIFT_UP_R)
        queueKey(SHIFT_UP, (bitmap & CLICK_SHIFT_UP_R) ? 0 : 1);
    if (changed & CLICK_SHIFT_DOWN_R)
        queueKey(SHIFT_DOWN, (bitmap & CLICK_SHIFT_DOWN_R) ? 0 : 1);
    previousButtons = bitmap;
}

static bool readVarint(const uint8_t* data, size_t len, size_t& pos, uint32_t& value) {
    value = 0;
    uint32_t shift = 0;
    while (pos < len && shift <= 28) {
        const uint8_t b = data[pos++];
        value |= (uint32_t)(b & 0x7F) << shift;
        if (!(b & 0x80)) return true;
        shift += 7;
    }
    return false;
}

static bool decodeClickMap(const uint8_t* data, size_t len, uint32_t& bitmap) {
    if (len < 2 || data[0] != 0x23) return false;
    size_t pos = 1;
    while (pos < len) {
        uint32_t tag;
        if (!readVarint(data, len, pos, tag)) break;
        const uint32_t field = tag >> 3;
        const uint32_t wire = tag & 7;
        if (wire == 0) {
            uint32_t value;
            if (!readVarint(data, len, pos, value)) break;
            if (field == 1) { bitmap = value; return true; }
        } else if (wire == 2) {
            uint32_t size;
            if (!readVarint(data, len, pos, size) || size > len - pos) break;
            pos += size;
        } else break;
    }
    // Keep original project's fallback for firmware with raw LE bitmap.
    if (len >= 5) {
        bitmap = uint32_t(data[1]) | (uint32_t(data[2]) << 8) |
                 (uint32_t(data[3]) << 16) | (uint32_t(data[4]) << 24);
        return true;
    }
    return false;
}

static void onClickNotify(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
    if (!len) return;
    if (data[0] != 0x23) return;
    uint32_t bitmap;
    if (!decodeClickMap(data, len, bitmap)) return;
    Serial.printf("[CLICK] buttons=0x%08lX\n", (unsigned long)bitmap);
    processButtonMap(bitmap);
}

static void onClickResponse(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
    Serial.print("[CLICK] response: ");
    for (size_t i = 0; i < len; ++i) Serial.write(data[i]);
    Serial.println();
}

class ClickClientCallbacks : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient*) override { Serial.println("[CLICK] connected"); }
    void onDisconnect(NimBLEClient*, int reason) override {
        Serial.printf("[CLICK] disconnected, reason=%d\n", reason);
        clickReady = false;
        clickDisconnected = true;
        clickCtrl = nullptr;
        clickMeas = nullptr;
        clickResp = nullptr;
        previousButtons = CLICK_ALL_RELEASED;
    }
};

class ClickScanCallbacks : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* device) override {
        Serial.printf("[SCAN] %s RSSI=%d\n", device->getName().c_str(), device->getRSSI());
        if (connectPending || clickReady) return;
        if (device->getName() != "Zwift Click") return;
        // Only right Click, manufacturer ID 0x094A, device ID 7.
        uint8_t deviceId = 0;
        if (device->getManufacturerDataCount() > 0) {
            std::string mfg = device->getManufacturerData(0);
            if (mfg.size() >= 3 && uint8_t(mfg[0]) == 0x4A && uint8_t(mfg[1]) == 0x09)
                deviceId = uint8_t(mfg[2]);
        }
        Serial.printf("[CLICK] name=%s deviceId=%u\n", device->getName().c_str(), deviceId );
        // if (deviceId == 8) return;
        // if (deviceId != 7 && deviceId != 0) return;
        clickCandidate = new NimBLEAdvertisedDevice(*device);
        connectPending = true;
        NimBLEDevice::getScan()->stop();
        Serial.printf("[CLICK] candidate %s (id=%u)\n", device->getAddress().toString().c_str(), deviceId);
    }
};

class ObcServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer*, NimBLEConnInfo&) override {
        obcConnected = true;
        Serial.println("[OBC] BLE connected");
    }
    void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int reason) override {
        obcConnected = false;
        Serial.printf("[OBC] BLE disconnected, reason=%d\n", reason);
        NimBLEDevice::startAdvertising();
    }
};

class ObcWriteCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* chr, NimBLEConnInfo&) override {
        Serial.printf("[OBC] write %s, %u bytes\n",
                      chr->getUUID().toString().c_str(), (unsigned)chr->getValue().size());
    }
};

static void startObcBle() {
    obcServer = NimBLEDevice::createServer();
    obcServer->setCallbacks(new ObcServerCallbacks());
    NimBLEService* service = obcServer->createService(OBC_SERVICE);
    obcButton = service->createCharacteristic(OBC_BUTTON, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
    const uint8_t initial[3] = {MSG_BUTTON_STATE, 0, 0};
    obcButton->setValue(initial, sizeof(initial));
    auto* haptic = service->createCharacteristic(OBC_HAPTIC,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    auto* appinfo = service->createCharacteristic(OBC_APPINFO,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    haptic->setCallbacks(new ObcWriteCallbacks());
    appinfo->setCallbacks(new ObcWriteCallbacks());
    service->start();

    NimBLEService* dis = obcServer->createService("180A");
    dis->createCharacteristic("2A24", NIMBLE_PROPERTY::READ)->setValue("ESP32-C3");
    dis->createCharacteristic("2A25", NIMBLE_PROPERTY::READ)->setValue("ESP32-Click-OBC");
    dis->createCharacteristic("2A26", NIMBLE_PROPERTY::READ)->setValue("1.0.0");
    dis->createCharacteristic("2A27", NIMBLE_PROPERTY::READ)->setValue("ESP32-C3-DevKitM-1");
    dis->createCharacteristic("2A29", NIMBLE_PROPERTY::READ)->setValue("OpenBikeControl");
    dis->start();

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->addServiceUUID(OBC_SERVICE);
    adv->setName("ESP32 BikeControl");
    adv->start();
    Serial.println("[OBC] BLE advertising started");
}

static void startObcNetwork() {
    if (WiFi.status() != WL_CONNECTED) return;
    if (!mdnsStarted) {
        if (MDNS.begin("esp32-bikecontrol")) {
            MDNS.addService("openbikecontrol", "tcp", OBC_TCP_PORT);
            MDNS.addServiceTxt("openbikecontrol", "tcp", "id", "1337");
            MDNS.addServiceTxt("openbikecontrol", "tcp", "manufacturer", "ESP32");
            MDNS.addServiceTxt("openbikecontrol", "tcp", "model", "BikeControl");
            MDNS.addServiceTxt("openbikecontrol", "tcp", "name", "ESP32 BikeControl");
            MDNS.addServiceTxt("openbikecontrol", "tcp", "service-uuids",
                               "d273f680-d548-419d-b9d1-fa0472345229");
            MDNS.addServiceTxt("openbikecontrol", "tcp", "version", "0x01");
            mdnsStarted = true;
            Serial.println("[OBC] mDNS _openbikecontrol._tcp ready");
        } else Serial.println("[OBC] mDNS init failed");
    }
    if (!tcpStarted) {
        tcpServer.begin();
        tcpStarted = true;
        Serial.printf("[OBC] TCP port %u ready\n", OBC_TCP_PORT);
    }
}

static void serviceWifi() {
    if (WiFi.status() == WL_CONNECTED) {
        startObcNetwork();
        return;
    }
    if (mdnsStarted) { MDNS.end(); mdnsStarted = false; }
    if (millis() - lastWifiAttempt >= WIFI_RETRY_MS) {
        lastWifiAttempt = millis();
        Serial.println("[WiFi] reconnecting...");
        WiFi.reconnect();
    }
}

static void serviceTcp() {
    if (!tcpStarted || WiFi.status() != WL_CONNECTED) return;
    if (!tcpClient || !tcpClient.connected()) {
        if (tcpClient) { tcpClient.stop(); Serial.println("[OBC] TCP disconnected"); }
        WiFiClient incoming = tcpServer.available();
        if (incoming) {
            tcpClient = incoming;
            Serial.println("[OBC] TCP connected");
            const uint8_t status[3] = {0x02, 0xFF, 0x01};
            tcpClient.write(status, sizeof(status));
        }
    }
    while (tcpClient && tcpClient.available()) {
        uint8_t buf[64];
        int count = tcpClient.read(buf, sizeof(buf));
        Serial.printf("[OBC] TCP RX %d bytes\n", count);
    }
}

static void sendObcButton(uint8_t id, uint8_t state) {
    const uint8_t packet[3] = {MSG_BUTTON_STATE, id, state};
    if (obcButton) {
        obcButton->setValue(packet, sizeof(packet));
        if (obcConnected) obcButton->notify();
    }
    if (tcpClient && tcpClient.connected()) {
        size_t written = tcpClient.write(packet, sizeof(packet));
        if (written != sizeof(packet)) Serial.println("[OBC] TCP short write");
    }
    Serial.printf("[OBC] button %s id=%u BLE=%d TCP=%d\n",
                  state ? "DOWN" : "UP", id, obcConnected,
                  bool(tcpClient && tcpClient.connected()));
}

static bool selectClickCharacteristics(NimBLERemoteService* service) {
    clickMeas = service->getCharacteristic(CLICK_MEAS_OLD);
    clickCtrl = service->getCharacteristic(CLICK_CTRL_OLD);
    clickResp = service->getCharacteristic(CLICK_RESP_OLD);
    auto chars = service->getCharacteristics(true);
    for (auto* chr : chars) {
        if (!clickMeas && chr->canNotify()) clickMeas = chr;
        if (!clickCtrl && (chr->canWrite() || chr->canWriteNoResponse())) clickCtrl = chr;
        if (!clickResp && chr->canIndicate()) clickResp = chr;
    }
    return clickMeas && clickCtrl && clickResp;
}

static bool writeClick(const uint8_t* data, size_t len) {
    return clickCtrl && clickCtrl->writeValue(data, len, true);
}

static void connectClick() {
    if (!clickCandidate) return;
    if (!clickClient) {
        clickClient = NimBLEDevice::createClient();
        clickClient->setClientCallbacks(new ClickClientCallbacks(), false);
        clickClient->setConnectionParams(12, 24, 0, 200);
    }
    Serial.println("[CLICK] connecting...");
    bool ok = clickClient->connect(clickCandidate);
    delete clickCandidate;
    clickCandidate = nullptr;
    if (!ok) { Serial.println("[CLICK] connect failed"); return; }
    NimBLERemoteService* svc = clickClient->getService(CLICK_SERVICE_NEW);
    if (!svc) svc = clickClient->getService(CLICK_SERVICE_OLD);
    if (!svc || !selectClickCharacteristics(svc)) {
        Serial.println("[CLICK] GATT service/characteristics not found");
        clickClient->disconnect();
        return;
    }
    if (clickResp->canIndicate()) clickResp->subscribe(true, onClickResponse);
    static const uint8_t rideOn[] = {'R','i','d','e','O','n'};
    if (!writeClick(rideOn, sizeof(rideOn))) {
        Serial.println("[CLICK] RideOn failed");
        clickClient->disconnect();
        return;
    }
    delay(400);
    static const uint8_t info[] = {0x00, 0x08, 0x00};
    writeClick(info, sizeof(info));
    delay(200);
    if (!clickMeas->subscribe(true, onClickNotify)) {
        Serial.println("[CLICK] notify subscribe failed");
        clickClient->disconnect();
        return;
    }
    previousButtons = CLICK_ALL_RELEASED;
    lastKeepalive = lastRideOn = millis();
    clickReady = true;
    Serial.println("[CLICK] ready, buttons -> OBC");
}

static void serviceClick() {
    if (clickDisconnected) {
        clickDisconnected = false;
        clickReady = false;
        // In case a key was held when the connection dropped, release both.
        queueKey(SHIFT_UP, 0);
        queueKey(SHIFT_DOWN, 0);
    }
    if (connectPending) {
        connectPending = false;
        scanning = false;
        connectClick();
        lastScanAttempt = millis();
    }
    if (clickReady && clickClient && clickClient->isConnected()) {
        const uint32_t now = millis();
        static const uint8_t info[] = {0x00, 0x08, 0x00};
        static const uint8_t rideOn[] = {'R','i','d','e','O','n'};
        if (now - lastKeepalive >= CLICK_KEEPALIVE_MS) {
            lastKeepalive = now;
            if (!writeClick(info, sizeof(info))) Serial.println("[CLICK] keepalive failed");
        }
        if (now - lastRideOn >= CLICK_RIDEON_MS) {
            lastRideOn = now;
            if (!writeClick(rideOn, sizeof(rideOn))) Serial.println("[CLICK] RideOn refresh failed");
        }
        return;
    }
    if (scanning && !NimBLEDevice::getScan()->isScanning()) scanning = false;
    if (!scanning && millis() - lastScanAttempt >= SCAN_RETRY_MS) {
        lastScanAttempt = millis();
        scanning = true;
        NimBLEDevice::getScan()->start(5000, false);
        Serial.println("[CLICK] scanning...");
    }
}

void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.println("\n=== Zwift Click -> OpenBikeControl / ESP32-C3 ===");
    keyQueue = xQueueCreate(32, sizeof(KeyEvent));
    if (!keyQueue) { Serial.println("FATAL: key queue allocation failed"); return; }

    NimBLEDevice::init("ESP32 BikeControl");
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
    startObcBle();

    NimBLEScan* scan = NimBLEDevice::getScan();
    scan->setScanCallbacks(new ClickScanCallbacks());
    scan->setActiveScan(true);
    scan->setInterval(97);
    scan->setWindow(67);

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    lastWifiAttempt = millis();
    Serial.printf("[WiFi] connecting to %s\n", WIFI_SSID);
    lastScanAttempt = millis() - SCAN_RETRY_MS;
}

void loop() {
    serviceWifi();
    serviceTcp();
    serviceClick();
    KeyEvent event;
    while (keyQueue && xQueueReceive(keyQueue, &event, 0) == pdTRUE)
        sendObcButton(event.id, event.state);
    static bool wifiReported = false;
    if (WiFi.status() == WL_CONNECTED && !wifiReported) {
        Serial.printf("[WiFi] IP %s\n", WiFi.localIP().toString().c_str());
        wifiReported = true;
    }
    if (WiFi.status() != WL_CONNECTED) wifiReported = false;
    delay(10);
}