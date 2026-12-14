

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <WiFi.h>
#include <string.h>
#include <ESPmDNS.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// =============================
// OpenBikeControl / Wi-Fi CONFIG
// =============================
// Enter test network credentials.
// Later you only need to change these two values.
static const char* WIFI_SSID = "ap";
static const char* WIFI_PASSWORD = "tapeWAREc182545";
static const uint16_t OBC_TCP_PORT = 36867;

static const char* OBC_DEVICE_NAME = "ESP32 BikeControl";
static const char* OBC_MDNS_HOST = "esp32-bikecontrol";

// =============================
// CONFIG
// =============================

// Zwift Click:
// left (device 8) = arrows
// right (device 7) = Y/Z/B/A +

/*
 * USE_DUAL_CONNECTION
 *
 * 1 = connect to both Zwift Click controllers (8 + 7)
 * 0 = connect to a single controller only
 *
 * Normally controller 8 is preferred.
 * If no button events are received, fallback to controller 7.
 */

static std::string targetName = "Zwift Click";   // Ride/SF2: "Zwift SF2"
static const uint16_t ZWIFT_MFG_ID = 0x094A;    // Zwift manufacturer ID
static const uint8_t ZWIFT_DEVICE_LEFT = 8;      // left (arrows)
static const uint8_t ZWIFT_DEVICE_RIGHT = 7;     // right (YZBA+)
static const uint32_t SCAN_WAIT_MS = 5000;       // scan 5s 
static const uint32_t SCAN_DUAL_WAIT_MS = 8000;  // dual scan 8s 
static const uint32_t NO_EVENT_TIMEOUT_MS = 8000; // 
// Keep-alive:
// Send Info Request (00 08 00) to the Control Point.
//
// Zwift Click enters standby after about 1 minute
// (LEDs turn off and notifications stop).
//
// The keep-alive interval must therefore be significantly
// shorter than the standby timeout.


static const uint32_t KEEPALIVE_INTERVAL_MS = 2000;   
// Additionally send "RideOn" every 30 seconds.
// This may help keep the session active.
// Set to 0 to disable.
static const uint32_t RIDEON_KEEPALIVE_MS = 3000;

#define USE_DUAL_CONNECTION  0

// Logging:
// 0 = only button events and short EVT messages
// 1 = dump every notification as hex (debug)

#define DEBUG_NOTIFY_RAW  0
#if DEBUG_NOTIFY_RAW
  #define DEBUG_NOTIFY_MAX_BYTES  48
#endif
// Compact button log output:
// Example:
//   KEY: LEFT
//   KEY: A,UP
#define LOG_COMPACT  1
#define LOG_EVT_ALWAYS  1

// Service UUIDs: old vs new (Jan 2025 change) :contentReference[oaicite:5]{index=5}
static const NimBLEUUID RC_SERVICE_OLD("00000001-19ca-4651-86e5-fa29dcdd09d1");
static const NimBLEUUID RC_SERVICE_NEW((uint16_t)0xFC82);

// Known characteristic UUIDs for the *old* RC service (Play article) :contentReference[oaicite:6]{index=6}
static const NimBLEUUID RC_MEAS_CHAR_OLD("00000002-19ca-4651-86e5-fa29dcdd09d1"); // Notify
static const NimBLEUUID RC_CTRL_CHAR_OLD("00000003-19ca-4651-86e5-fa29dcdd09d1"); // Write
static const NimBLEUUID RC_RESP_CHAR_OLD("00000004-19ca-4651-86e5-fa29dcdd09d1"); // Indicate/Read

// Some firmwares might keep 128-bit chars even with FC82 service. If not, we'll auto-detect by properties.

// =============================
// GLOBALS
// =============================
NimBLEAdvertisedDevice* pDevice = nullptr;
NimBLEClient* pClient = nullptr;
bool doConnect = false;

// Scan logic:
// Prefer controller 8 first.
// If controller 8 never produces button events,
// try controller 7 on the next scan.
static NimBLEAdvertisedDevice* pDeviceCandidate = nullptr;
static uint32_t scanStartTime = 0;
static bool onlyRightNextScan = false;   // true = only 8 without events → only 7
static uint8_t connectedDeviceId = 0;    
static uint32_t connectionTime = 0;      
static uint32_t lastKeypressTime = 0;    

// Dual-controller mode:
//
// First connect to the left controller (8)
// and perform the Ride handshake.
//
// This signals the right controller.
//
// After that search for and connect to
// the right controller (7).
static NimBLEAdvertisedDevice* pDeviceLeft = nullptr;
static NimBLEAdvertisedDevice* pDeviceRight = nullptr;
static NimBLEClient* pClientLeft = nullptr;
static NimBLEClient* pClientRight = nullptr;
static NimBLERemoteCharacteristic* pDualLeftMeas = nullptr;
static NimBLERemoteCharacteristic* pDualRightMeas = nullptr;
static NimBLERemoteCharacteristic* pDualLeftCtrl = nullptr;
static NimBLERemoteCharacteristic* pDualRightCtrl = nullptr;
static bool doConnectDual = false;
static uint32_t lastKeepaliveTime = 0;
static uint32_t lastRideOnKeepaliveTime = 0;
static uint8_t dualState = 0;  // 0=idle, 1=connect left, 2=left ok, scan for right, 3=connect right, 4=both ok

NimBLERemoteService* pRcSvc = nullptr;
NimBLERemoteCharacteristic* pMeas = nullptr; // Notify
NimBLERemoteCharacteristic* pCtrl = nullptr; // Write
NimBLERemoteCharacteristic* pResp = nullptr; // Indicate/Read

// =============================
// OpenBikeControl BLE GATT + TCP
// =============================
static const NimBLEUUID OBC_SERVICE_UUID("d273f680-d548-419d-b9d1-fa0472345229");
static const NimBLEUUID OBC_BUTTON_UUID("d273f681-d548-419d-b9d1-fa0472345229");
static const NimBLEUUID OBC_HAPTIC_UUID("d273f682-d548-419d-b9d1-fa0472345229");
static const NimBLEUUID OBC_APP_INFO_UUID("d273f683-d548-419d-b9d1-fa0472345229");
static const uint8_t OBC_MSG_BUTTON_STATE = 0x01;
static const uint8_t OBC_SHIFT_UP       = 0x01;   //key Z
static const uint8_t OBC_SHIFT_DOWN     = 0x02;   //key A
static const uint8_t OBC_INC_DIFFICULTY = 0X30;   //key Y
static const uint8_t OBC_DEC_DIFFICULTY = 0X31;   //key B
static const uint8_t OBC_PAUSE          = 0x33;   //key +  switch sekwence
static const uint8_t OBC_RESUME         = 0x34;   //key +  switch  sequence
static const uint8_t OBC_LEFT           = 0x18;
static const uint8_t OBC_RIGHT          = 0x19;
static const uint8_t OBC_SKIP           = 0x32;
static const uint8_t OBC_PREV           = 0x36;
static const uint32_t OBC_BUTTON_RELEASE_MS = 50;

static NimBLEServer* obcServer = nullptr;
static NimBLECharacteristic* obcButtonCharacteristic = nullptr;
static NimBLEAdvertising* obcAdvertising = nullptr;
static QueueHandle_t shiftQueue = nullptr;
static bool obcShiftActive = false;
static uint8_t obcActiveShiftId = 0;
static uint32_t obcShiftPressAt = 0;

static WiFiServer obcTcpServer(OBC_TCP_PORT);
static WiFiClient obcTcpClient;
static bool obcTcpStarted = false;
static bool obcMdnsStarted = false;


// =============================
// Helpers: protobuf varint decode
// =============================
static bool readVarint(const uint8_t* data, size_t len, size_t& i, uint32_t& out) {
  out = 0;
  uint32_t shift = 0;
  while (i < len && shift <= 28) {
    uint8_t b = data[i++];
    out |= (uint32_t)(b & 0x7F) << shift;
    if ((b & 0x80) == 0) return true;
    shift += 7;
  }
  return false;
}

// Button masks from Makinolo Zwift Ride protocol.
//
// Bit logic is inverted:
// bit = 0 -> button pressed
// bit = 1 -> button released
//
// https://www.makinolo.com/blog/2024/07/26/zwift-ride-protocol/
struct Btn { uint32_t mask; const char* name; };
static const Btn kButtons[] = {
  { 0x00000001, "LEFT" },   
  { 0x00000002, "UP" },     
  { 0x00000004, "RIGHT" },  
  { 0x00000008, "DOWN" },
  { 0x00000010, "A" },      
  { 0x00000020, "B" },      
  { 0x00000040, "Y" },      
<<<<<<< HEAD
  { 0x00000080, "Z" },  // Z = 0x100 according to .proto
=======
  { 0x00000100, "Z" },  // Z = 0x100 according to .proto
>>>>>>> fb281bf (keys A, Z, Y, B, + added')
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

static void printPressedButtons(uint32_t buttonMap, const char* prefix = nullptr) {
    static uint32_t previousLeftMap  = 0xFFFFFFFFUL;
    static uint32_t previousRightMap = 0xFFFFFFFFUL;
    static bool workoutPaused = false;

    const bool fromLeft = prefix && strcmp(prefix, "[L] ") == 0;
    const bool fromRight = prefix && strcmp(prefix, "[R] ") == 0;
    uint32_t* previousMap = fromRight ? &previousRightMap : &previousLeftMap;

    auto pressed = [buttonMap](uint32_t mask) -> bool {
      return (buttonMap & mask) == 0;
    };

    auto justPressed = [buttonMap, previousMap](uint32_t mask) -> bool {
        return ((buttonMap & mask) == 0) &&
               ((*previousMap & mask) != 0);
    };

    auto sendOBC = [](uint8_t id) -> bool {
        return shiftQueue &&
               xQueueSend(shiftQueue, &id, 0) == pdTRUE;
    };

    // Wypisywanie nazw przycisków z kButtons[]
    if (prefix) Serial.print(prefix);
    Serial.print("KEY: ");
    bool first = true;

    for (size_t i = 0; i < kNumButtons; i++) {
        if (pressed(kButtons[i].mask)) {
            if (!first) Serial.print(", ");
            Serial.print(kButtons[i].name);
            first = false;
        }
    }

    if (first) 
      Serial.print("(none)");
    Serial.println();

    // Mapowanie przycisków na komendy OBC
    if (fromRight) {
        for (size_t i = 0; i < kNumButtons; i++) {
            const Btn& btn = kButtons[i];
            if (!justPressed(btn.mask))
                continue;
            uint8_t command = 0;
            if (strcmp(btn.name, "Z") == 0) {
                command = OBC_SHIFT_UP;
            }
            else if (strcmp(btn.name, "A") == 0) {
                command = OBC_SHIFT_DOWN;
            }
            else if (strcmp(btn.name, "Y") == 0) {
                command = OBC_INC_DIFFICULTY;
            }
            else if (strcmp(btn.name, "B") == 0) {
                command = OBC_DEC_DIFFICULTY;
            }
            else if (strcmp(btn.name, "POWERUP_R") == 0) {
                command = workoutPaused ? OBC_RESUME : OBC_PAUSE;
                if (sendOBC(command)) {
                    workoutPaused = !workoutPaused;
                    Serial.printf(
                        "[OBC] %s\n",
                        workoutPaused ? "PAUSE" : "RESUME"
                    );
                }
                continue;
            }
            if (command != 0 && sendOBC(command)) {
                Serial.printf(
                    "[OBC] %s -> 0x%02X\n",
                    btn.name,
                    command
                );
            }
        }
    }
    *previousMap = buttonMap;
}



// static void printPressedButtons(uint32_t buttonMap, const char* prefix = nullptr) {
//   auto pressed = [&](uint32_t mask) -> bool { return (buttonMap & mask) == 0; };
//   if (prefix) Serial.print(prefix);
// // Zwift Click: inverted logic (0 = pressed)

//   static uint32_t previousLeftMap  = 0xFFFFFFFFUL;
//   static uint32_t previousRightMap = 0xFFFFFFFFUL;
//   // + działa naprzemiennie: PAUSE / RESUME
//   static bool workoutPaused = false;
//   const bool fromLeft = (prefix != nullptr && strcmp(prefix, "[L] ") == 0);
//   const bool fromRight = (prefix != nullptr && strcmp(prefix, "[R] ") == 0);
//   uint32_t* previousMap = fromRight ? &previousRightMap : &previousLeftMap;

//   if (fromLeft || fromRight) {
//       // Wysyłamy tylko nowe naciśnięcia
//       auto justPressed = [&](uint32_t mask) -> bool {
//           return ((buttonMap & mask) == 0) &&
//                 ((*previousMap & mask) != 0);
//       };
//       auto sendOBC = [&](uint8_t id) {
//           if (shiftQueue) {
//               xQueueSend(shiftQueue, &id, 0);
//           }
//       };
//       // SHIFT - osobne maski lewego i prawego Clicka
//       const uint32_t upMask =
//           fromLeft ? 0x00000200UL : 0x00002000UL;
//       const uint32_t downMask =
//           fromLeft ? 0x00000400UL : 0x00004000UL;
//       if (justPressed(upMask)) {
//           sendOBC(OBC_SHIFT_UP);
//           Serial.println("[OBC] SHIFT UP");
//       }
//       if (justPressed(downMask)) {
//           sendOBC(OBC_SHIFT_DOWN);
//           Serial.println("[OBC] SHIFT DOWN");
//       }
//       // Pozostałe przyciski prawego Clicka
//       if (fromRight) {
//           // Y -> moc +
//           if (justPressed(0x00000040UL)) {
//               sendOBC(OBC_INC_DIFFICULTY);
//               Serial.println("[OBC] POWER +");
//           }
//           // B -> moc -
//           if (justPressed(0x00000020UL)) {
//               sendOBC(OBC_DEC_DIFFICULTY);
//               Serial.println("[OBC] POWER -");
//           }
//           // + -> PAUSE / RESUME naprzemiennie
//           // Uwaga: maska + wymaga potwierdzenia z logów
//           constexpr uint32_t PLUS_MASK = 0x00010000UL;
//           if (justPressed(PLUS_MASK)) {
//               const uint8_t command =
//                   workoutPaused ? OBC_RESUME : OBC_PAUSE;
//               if (shiftQueue &&
//                   xQueueSend(shiftQueue, &command, 0) == pdTRUE) {
//                   workoutPaused = !workoutPaused;
//                   Serial.printf("[OBC] %s\n", workoutPaused ? "PAUSE" : "RESUME"
//                   );
//               }
//           }
//       }
//       *previousMap = buttonMap;
// }



/**  
  // Zwift Click uses inverted bit logic: 0 = pressed.
  // Each Click has a separate set of SHIFT bits, so we track edges individually.
<<<<<<< HEAD
  static uint32_t previousLeftMap = 0xFFFFFFFFUL;
  static uint32_t previousRightMap = 0xFFFFFFFFUL;
  const bool fromLeft = (prefix != nullptr && strcmp(prefix, "[L] ") == 0);
  const bool fromRight = (prefix != nullptr && strcmp(prefix, "[R] ") == 0);
  uint32_t* previousMap = fromRight ? &previousRightMap : &previousLeftMap;
  if (fromLeft || fromRight) {
    const uint32_t upMask = fromLeft ? 0x00000200UL : 0x00002000UL;
    const uint32_t downMask = fromLeft ? 0x00000400UL : 0x00004000UL;
    if ((buttonMap & upMask) == 0 && (*previousMap & upMask) != 0) {
      const uint8_t id = OBC_SHIFT_UP;
      if (shiftQueue) xQueueSend(shiftQueue, &id, 0);
    }
    if ((buttonMap & downMask) == 0 && (*previousMap & downMask) != 0) {
      const uint8_t id = OBC_SHIFT_DOWN;
      if (shiftQueue) xQueueSend(shiftQueue, &id, 0);
    }
  */

// SHIFT mapping:
  // Z = SHIFT UP
  // A = SHIFT DOWN
  // Button logic inverted: 0 = pressed

    static uint32_t previousLeftMap  = 0xFFFFFFFFUL;
    static uint32_t previousRightMap = 0xFFFFFFFFUL;
    static uint32_t previousSingleMap = 0xFFFFFFFFUL;

    const bool fromLeft  = (prefix != nullptr && strcmp(prefix, "[L] ") == 0);
    const bool fromRight = (prefix != nullptr && strcmp(prefix, "[R] ") == 0);

    uint32_t* previousMap = nullptr;
    uint32_t upMask = 0;
    uint32_t downMask = 0;

    if (fromLeft) {
        previousMap = &previousLeftMap;
        upMask = 0x00000200UL;
        downMask = 0x00000400UL;
    }
    else if (fromRight) {
        previousMap = &previousRightMap;
        upMask = 0x00002000UL;
        downMask = 0x00004000UL;
    }
    else {
        // Single connection:
        // Z = SHIFT UP
        // A = SHIFT DOWN
        previousMap = &previousSingleMap;
        upMask = 0x00000080UL;
        downMask = 0x00000010UL;
    }

    if ((buttonMap & upMask) == 0 && (*previousMap & upMask) != 0) {
        const uint8_t id = OBC_SHIFT_UP;
        if (shiftQueue) xQueueSend(shiftQueue, &id, 0);
    }

    if ((buttonMap & downMask) == 0 && (*previousMap & downMask) != 0) {
        const uint8_t id = OBC_SHIFT_DOWN;
        if (shiftQueue) xQueueSend(shiftQueue, &id, 0);
    }


    *previousMap = buttonMap;
  
=======
  // static uint32_t previousLeftMap = 0xFFFFFFFFUL;
  // static uint32_t previousRightMap = 0xFFFFFFFFUL;
  // const bool fromLeft = (prefix != nullptr && strcmp(prefix, "[L] ") == 0);
  // const bool fromRight = (prefix != nullptr && strcmp(prefix, "[R] ") == 0);
  // uint32_t* previousMap = fromRight ? &previousRightMap : &previousLeftMap;
  // if (fromLeft || fromRight) {
  //   const uint32_t upMask = fromLeft ? 0x00000200UL : 0x00002000UL;
  //   const uint32_t downMask = fromLeft ? 0x00000400UL : 0x00004000UL;
  //   if ((buttonMap & upMask) == 0 && (*previousMap & upMask) != 0) {
  //     const uint8_t id = OBC_SHIFT_UP;
  //     if (shiftQueue) xQueueSend(shiftQueue, &id, 0);
  //   }
  //   if ((buttonMap & downMask) == 0 && (*previousMap & downMask) != 0) {
  //     const uint8_t id = OBC_SHIFT_DOWN;
  //     if (shiftQueue) xQueueSend(shiftQueue, &id, 0);
  //   }
  //   *previousMap = buttonMap;
  // }
>>>>>>> fb281bf (keys A, Z, Y, B, + added')

#if LOG_COMPACT
// One-line compact output:
// Example:
//   KEY: LEFT
//   [L] KEY: LEFT
  Serial.print("KEY: ");
  bool first = true;
  for (size_t i = 0; i < kNumButtons; i++) {
    if (pressed(kButtons[i].mask)) {
      if (!first) Serial.print(", ");
      Serial.print(kButtons[i].name);
      first = false;
    }
  }
  if (first) Serial.print("(none)");
  Serial.println();
#else
  // Detailed output: each button on a separate line
  for (size_t i = 0; i < kNumButtons; i++) {
    if (pressed(kButtons[i].mask)) Serial.printf("  - %s\n", kButtons[i].name);
  }
#endif
}

// =============================
// OpenBikeControl helpers
// =============================
class OBCServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) override {
    Serial.println("[OBC] BLE GATT client connected");
  }
  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connInfo, int reason) override {
    Serial.printf("[OBC] BLE GATT client disconnected, reason=%d; restarting advertising\n", reason);
    NimBLEDevice::startAdvertising();
  }
};

class ButtonCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(
        NimBLECharacteristic* c,
        NimBLEConnInfo& connInfo,
        uint16_t subValue) override
    {
        Serial.printf(
            "[OBC] subscribe value=%u\n",
            subValue);
    }
};


static void initOBCGattServer() {
  obcServer = NimBLEDevice::createServer();
  obcServer->setCallbacks(new OBCServerCallbacks(), false);
  NimBLEService* service = obcServer->createService(OBC_SERVICE_UUID);

  obcButtonCharacteristic = service->createCharacteristic(
      OBC_BUTTON_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  const uint8_t initialState[3] = { OBC_MSG_BUTTON_STATE, 0x00, 0x00 };
  obcButtonCharacteristic->setValue(initialState, sizeof(initialState));

obcButtonCharacteristic->setCallbacks(
    new ButtonCallbacks());

  service->createCharacteristic(
      OBC_HAPTIC_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  service->createCharacteristic(
      OBC_APP_INFO_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  service->start();

  obcAdvertising = NimBLEDevice::getAdvertising();
  obcAdvertising->addServiceUUID(OBC_SERVICE_UUID);
  obcAdvertising->start();
  Serial.println("[OBC] GATT service and advertising started");
  Serial.println("[OBC] Service UUID: d273f680-d548-419d-b9d1-fa0472345229");
}

static void obcSendButton(uint8_t buttonId, uint8_t state) {
  uint8_t msg[3] = { OBC_MSG_BUTTON_STATE, buttonId, state };
  bool rc = false;
  // bool rc = obcButtonCharacteristic->notify();
  if (obcButtonCharacteristic) {
    obcButtonCharacteristic->setValue(msg, sizeof(msg));
    rc = obcButtonCharacteristic->notify();
  }
  if (obcTcpClient && obcTcpClient.connected()) {
    size_t sent = obcTcpClient.write(msg, sizeof(msg));
    if (sent != sizeof(msg)) Serial.println("[OBC] TCP button packet send incomplete");
  }
  Serial.printf("[OBC] notify rc=%d [%02X %02X %02X]\n", rc, msg[0], msg[1], msg[2]);
  Serial.printf("[OBC] SHIFT id=0x%02X state=%u\n", buttonId, state);
}


static void processOBCShiftQueue() {
  const uint32_t now = millis();
  if (obcShiftActive) {
    if (now - obcShiftPressAt >= OBC_BUTTON_RELEASE_MS) {
      obcSendButton(obcActiveShiftId, 0x00);
      obcShiftActive = false;
    }
    return;
  }
  uint8_t nextShift = 0;
  if (shiftQueue && xQueueReceive(shiftQueue, &nextShift, 0) == pdTRUE) {
    obcActiveShiftId = nextShift;
    obcSendButton(obcActiveShiftId, 0x01);
    obcShiftPressAt = now;
    obcShiftActive = true;
  }
}

static void startOBCNetworkServices() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!obcMdnsStarted) {
    if (MDNS.begin(OBC_MDNS_HOST)) {
      MDNS.setInstanceName(OBC_DEVICE_NAME);
      MDNS.addService("openbikecontrol", "tcp", OBC_TCP_PORT);
      MDNS.addServiceTxt("openbikecontrol", "tcp", "id", "1337");
      MDNS.addServiceTxt("openbikecontrol", "tcp", "manufacturer", "ESP32");
      MDNS.addServiceTxt("openbikecontrol", "tcp", "model", "BikeControl");
      MDNS.addServiceTxt("openbikecontrol", "tcp", "name", OBC_DEVICE_NAME);
      MDNS.addServiceTxt("openbikecontrol", "tcp", "service-uuids", "d273f680-d548-419d-b9d1-fa0472345229");
      MDNS.addServiceTxt("openbikecontrol", "tcp", "version", "0x01");
      obcMdnsStarted = true;
      Serial.println("[OBC] mDNS _openbikecontrol._tcp registered");
    } else {
      Serial.println("[OBC] mDNS start failed; will retry");
    }
  }
  if (!obcTcpStarted) {
    obcTcpServer.begin();
    obcTcpServer.setNoDelay(true);
    obcTcpStarted = true;
    Serial.printf("[OBC] TCP server listening on %u\n", OBC_TCP_PORT);
  }
}

static void processOBCTcp() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!obcTcpClient || !obcTcpClient.connected()) {
    WiFiClient incoming = obcTcpServer.accept();
    if (incoming) {
      obcTcpClient = incoming;
      obcTcpClient.setNoDelay(true);
      const uint8_t statusMsg[3] = { 0x02, 0xFF, 0x01 };
      obcTcpClient.write(statusMsg, sizeof(statusMsg));
      Serial.println("[OBC] TCP client connected; status packet sent");
    }
  } else {
    // Original OpenBikeControl server receives data,
    // but currently we do not interpret it.
    while (obcTcpClient.available()) (void)obcTcpClient.read();
  }
}



static void initOBCWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[WiFi] Connecting to SSID: %s\n", WIFI_SSID);
}

// =============================
// NOTIFY / INDICATE callbacks
// =============================
void onMeasNotify(NimBLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
  if (length == 0) return;

  uint8_t msgId = pData[0];

#if DEBUG_NOTIFY_RAW
  Serial.printf("[NOTIFY] len=%u msgId=0x%02X hex:", (unsigned)length, (unsigned)msgId);
  for (size_t i = 0; i < length && i < (size_t)DEBUG_NOTIFY_MAX_BYTES; i++)
    Serial.printf(" %02X", pData[i]);
  if (length > (size_t)DEBUG_NOTIFY_MAX_BYTES) Serial.print(" ...");
  Serial.println();
#elif LOG_EVT_ALWAYS
  if (msgId != 0x23)
    Serial.printf("EVT msgId=0x%02X len=%u\n", (unsigned)msgId, (unsigned)length);
#endif

  if (msgId == 0x23) lastKeypressTime = millis();

// Ride button event message.
//
// Message ID 0x23 contains a protobuf
// RideKeyPadStatus structure.
//
// Field 1 = ButtonMap
  if (msgId == 0x23) {
    // After 0x23 follows protobuf RideKeyPadStatus: field 1 = ButtonMap (tag 0x08, varint)
    size_t i = 1;
    uint32_t buttonMap = 0xFFFFFFFF;
    bool parsed = false;

    while (i < length) {
      uint32_t tag = 0;
      if (!readVarint(pData, length, i, tag)) break;
      uint32_t fieldNum = tag >> 3;
      uint32_t wireType = tag & 0x07;

      if (fieldNum == 1 && wireType == 0) { // varint
        uint32_t v = 0;
        if (!readVarint(pData, length, i, v)) break;
        buttonMap = v;
        parsed = true;
        break;
      } else {
        if (wireType == 0) {
          uint32_t tmp;
          if (!readVarint(pData, length, i, tmp)) break;
        } else if (wireType == 2) {
          uint32_t l;
          if (!readVarint(pData, length, i, l)) break;
          i += l;
          if (i > length) break;
        } else {
          break;
        }
      }
    }

  // Some firmware versions place the bitmap
// directly after 0x23 as a 32-bit little-endian value.
    if (!parsed && length >= 5) {
      buttonMap = (uint32_t)pData[1] | ((uint32_t)pData[2] << 8) | ((uint32_t)pData[3] << 16) | ((uint32_t)pData[4] << 24);
    }

#if DEBUG_NOTIFY_RAW
    Serial.printf("🎮 Keypress msg 0x23, ButtonMap=0x%08lX\n", (unsigned long)buttonMap);
#endif
    const char* sidePrefix = nullptr;
    if (pDualLeftMeas && pChar == pDualLeftMeas) sidePrefix = "[L] ";
    else if (pDualRightMeas && pChar == pDualRightMeas) sidePrefix = "[R] ";
    printPressedButtons(buttonMap, sidePrefix);
  } else if (DEBUG_NOTIFY_RAW) {
   // Idle events such as 0x19 / 0x15.
    Serial.printf("… msgId=0x%02X (len=%u) RAW:", msgId, (unsigned)length);
    for (size_t i = 0; i < length && i < 32; i++) Serial.printf(" %02X", pData[i]);
    if (length > 32) Serial.print(" ...");
    Serial.println();
  }
}

void onRespIndicate(NimBLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
  // For Ride handshake, controller replies with "RideOn" via indication :contentReference[oaicite:11]{index=11}
  Serial.print("⬅️ INDICATE: ");
  for (size_t i = 0; i < length; i++) Serial.write(pData[i]);
  Serial.println();
}

// =============================
// CLIENT callbacks
// =============================
class MyClientCallback : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* pclient) override {
    Serial.println("✅ Connected!");
  }

  void onDisconnect(NimBLEClient* pclient, int reason) override {
    Serial.printf("❌ Disconnected (code: %d). Rescan...\n", reason);
     Serial.printf(
        "DISCONNECT client=%p left=%p right=%p reason=%d\n",
        pclient,
        pClientLeft,
        pClientRight,
        reason);
    pRcSvc = nullptr; pMeas = nullptr; pCtrl = nullptr; pResp = nullptr;
    if (pDeviceCandidate) { delete pDeviceCandidate; pDeviceCandidate = nullptr; }
    scanStartTime = millis();
    NimBLEDevice::getScan()->start(0, false);
  }
};

#if USE_DUAL_CONNECTION
// Dual-controller disconnect callback:
//
// If either controller disconnects,
// drop both connections and restart discovery.
class DualClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* pclient) override {}
  void onDisconnect(NimBLEClient* pclient, int reason) override {
    Serial.printf("❌ Dual: controller disconnected (code: %d). Rescan...\n", reason);
    if (pclient == pClientLeft) pClientLeft = nullptr;
    else if (pclient == pClientRight) pClientRight = nullptr;
    pDualLeftMeas = nullptr; pDualRightMeas = nullptr;
    pDualLeftCtrl = nullptr; pDualRightCtrl = nullptr;
    if (pClientLeft) { pClientLeft->disconnect(); pClientLeft = nullptr; }
    if (pClientRight) { pClientRight->disconnect(); pClientRight = nullptr; }
    if (pDeviceLeft) { delete pDeviceLeft; pDeviceLeft = nullptr; }
    if (pDeviceRight) { delete pDeviceRight; pDeviceRight = nullptr; }
    scanStartTime = millis();
    dualState = 0;  // search for the left controller (8) again first
    NimBLEDevice::getScan()->start(0, false);
  }
};
#endif

// =============================
// SCAN callbacks
// =============================
class MyScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
    std::string name = advertisedDevice->getName();
    if (!name.empty()) {
      Serial.printf("Found: %s %s (RSSI: %d)\n", name.c_str(), advertisedDevice->getAddress().toString().c_str(), advertisedDevice->getRSSI());
    }

    if (name != targetName) return;

    uint8_t devId = 0;  // 0 = unknown
    if (advertisedDevice->getManufacturerDataCount() > 0) {
      std::string mfg = advertisedDevice->getManufacturerData(0);
      if (mfg.length() >= 3) {
        uint16_t mfgId = (uint16_t)(uint8_t)mfg[0] | ((uint16_t)(uint8_t)mfg[1] << 8);
        if (mfgId == ZWIFT_MFG_ID) devId = (uint8_t)mfg[2];
      }
      Serial.printf(
    "MFG devId=%u\n",
    devId);
    }

#if USE_DUAL_CONNECTION
   // Name fallback:
//
// Some firmware versions advertise a shortened name.
//
// Treat any device containing "Zwift Click"
// as a valid controller candidate.
    bool isZwiftClick = (name == targetName) || (name.find("Zwift Click") != std::string::npos);
    bool asLeft  = (devId == ZWIFT_DEVICE_LEFT) || (devId == 0 && isZwiftClick);
    bool asRight = (devId == ZWIFT_DEVICE_RIGHT) || (devId == 0 && isZwiftClick);
    if (dualState == 0 && asLeft) {
      Serial.printf("📱 Left (8) controller found at %s – connect to it first (handshake = signal to right controller).\n", advertisedDevice->getAddress().toString().c_str());
      pDeviceLeft = new NimBLEAdvertisedDevice(*advertisedDevice);
      NimBLEDevice::getScan()->stop();
      doConnectDual = true;
      dualState = 1;
    } else if (dualState == 2 && (asRight || isZwiftClick)) {
     // Right controller:
     // Ignore the same device address,
     // otherwise the same controller could be connected twice.
      if (pDeviceLeft && advertisedDevice->getAddress() == pDeviceLeft->getAddress())
        return;
      Serial.printf("📱 Right (7) controller found at %s – connecting now.\n", advertisedDevice->getAddress().toString().c_str());
      pDeviceRight = new NimBLEAdvertisedDevice(*advertisedDevice);
      NimBLEDevice::getScan()->stop();
      dualState = 3;
    }
    return;
#endif

    // If controller 8 produced no events,
    // ignore it and connect only to controller 7.

    if (onlyRightNextScan) {
      if (devId == ZWIFT_DEVICE_LEFT) return;  
      if (devId == ZWIFT_DEVICE_RIGHT) {
        Serial.printf("🎯 Right controller (7) %s – connect (7 only after timeout).\n", advertisedDevice->getAddress().toString().c_str());
        if (pDeviceCandidate) { delete pDeviceCandidate; pDeviceCandidate = nullptr; }
        pDevice = new NimBLEAdvertisedDevice(*advertisedDevice);
        connectedDeviceId = ZWIFT_DEVICE_RIGHT;
        NimBLEDevice::getScan()->stop();
        doConnect = true;
        return;
      }
    }

    // Default behavior:
    // Try controller 8 first (arrows + YZBA),
    // then controller 7 (YZBA).
    if (devId == ZWIFT_DEVICE_LEFT) {
      Serial.printf("🎯 Left controller (8) %s – connect (arrows+YZBA?).\n", advertisedDevice->getAddress().toString().c_str());
      if (pDeviceCandidate) { delete pDeviceCandidate; pDeviceCandidate = nullptr; }
      pDevice = new NimBLEAdvertisedDevice(*advertisedDevice);
      connectedDeviceId = ZWIFT_DEVICE_LEFT;
      NimBLEDevice::getScan()->stop();
      doConnect = true;
      return;
    }
    if (devId == ZWIFT_DEVICE_RIGHT) {
      Serial.printf("⏳ Right controller (7) %s – waiting for left (8)...\n", advertisedDevice->getAddress().toString().c_str());
      if (pDeviceCandidate) delete pDeviceCandidate;
      pDeviceCandidate = new NimBLEAdvertisedDevice(*advertisedDevice);
      return;
    }
    // no 7 nor 8
    Serial.println("🎯 Connecting (device ID unknown)...");
    pDevice = new NimBLEAdvertisedDevice(*advertisedDevice);
    connectedDeviceId = 0;
    NimBLEDevice::getScan()->stop();
    doConnect = true;
  }
};

// =============================
// Find RC service + characteristics
// =============================
static bool pickCharacteristicsByProperties(NimBLERemoteService* svc) {
  // 1) Try known UUIDs (old characteristic UUIDs) first :contentReference[oaicite:12]{index=12}
  pMeas = svc->getCharacteristic(RC_MEAS_CHAR_OLD);
  pCtrl = svc->getCharacteristic(RC_CTRL_CHAR_OLD);
  pResp = svc->getCharacteristic(RC_RESP_CHAR_OLD);



  // if (pMeas && pCtrl && pResp) return true;
// Otherwise inspect all characteristics
// and infer their role from properties:
//
// notify  -> Measurement
// write   -> Control Point
// indicate -> Response
  auto chars = svc->getCharacteristics(true);


for (auto* c : chars) {

    Serial.printf(
        "CHAR %s  R=%d W=%d WNR=%d N=%d I=%d\n",
        c->getUUID().toString().c_str(),
        c->canRead(),
        c->canWrite(),
        c->canWriteNoResponse(),
        c->canNotify(),
        c->canIndicate()
    );
}


  for (auto* c : chars) {
    if (!pMeas && c->canNotify()) pMeas = c;
    if (!pCtrl && (c->canWrite() || c->canWriteNoResponse())) pCtrl = c;
    if (!pResp && c->canIndicate()) pResp = c;
  }

  return (pMeas && pCtrl && pResp);
}

static bool setupRideSession() {
  // Subscribe to indications on the response characteristic.
  Serial.printf(
    "Resp canRead=%d canNotify=%d canIndicate=%d\n",
    pResp->canRead(),
    pResp->canNotify(),
    pResp->canIndicate());
  if (pResp->canIndicate()) {
    if (!pResp->subscribe(true, onRespIndicate)) {
      Serial.println("⚠️ Could not subscribe to indications (Resp).");
    }
  }

  // Ride handshake:
//
// Send ASCII string "RideOn" to the Control Point.
//
// A valid controller should answer with
// "RideOn" through the response characteristic.
  const char* rideOn = "RideOn";
  Serial.println("➡️ Sending handshake: RideOn");
  bool ok = pCtrl->writeValue((uint8_t*)rideOn, strlen(rideOn), false);
  if (!ok) {
    Serial.println("❌ RideOn write failed.");
    return false;
  }
  delay(400);   // Wait for indication

// Optional Info Request.
//
// Some firmware versions react to this command
// and announce/pair the secondary controller.
//
// See Makinolo Ride protocol documentation.
  const uint8_t infoRequest[] = { 0x00, 0x08, 0x00 };
  Serial.println("➡️ Sending Info Request (pairing second controller?)");
  pCtrl->writeValue((uint8_t*)infoRequest, sizeof(infoRequest), false);
  delay(200);

  // Subscribe notifications for measurement
  Serial.println("📡 Subscribe Measurement notifications...");
  if (!pMeas->subscribe(true, onMeasNotify)) {
    Serial.println("❌ Failed to subscribe to Measurement notifications.");
    return false;
  }

  connectionTime = millis();
  lastKeypressTime = millis();
  lastKeepaliveTime = millis();
  lastRideOnKeepaliveTime = millis();
  Serial.println("✅ Ready: waiting for button events...");
  return true;
}

// Send Info Request (00 08 00)
// as wake-up / keep-alive packet.
static void sendKeepalive(NimBLERemoteCharacteristic* ctrl) {
  if (!ctrl) return;
  const uint8_t infoRequest[] = { 0x00, 0x08, 0x00 };
  bool rc = ctrl->writeValue((uint8_t*)infoRequest, sizeof(infoRequest), false);
      Serial.printf(
        "[KEEPALIVE] sent rc=%d\n",
        rc);
}
static void sendRideOnKeepalive(NimBLERemoteCharacteristic* ctrl) {
  if (!ctrl) return;
  const char* rideOn = "RideOn";
  bool rc = ctrl->writeValue((uint8_t*)rideOn, strlen(rideOn), false);
      Serial.printf(
        "[RIDEON] sent rc=%d\n",
        rc);
}

// =============================
// SETUP
// =============================
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("Starting ESP32-C3 (Zwift Click + OpenBikeControl)...");
  onlyRightNextScan = false;
#if USE_DUAL_CONNECTION
  pDeviceLeft = nullptr; pDeviceRight = nullptr;
  dualState = 0;
  Serial.printf("Searching: '%s' – Dual: left (8) first, handshake, then right (7)\n", targetName.c_str());
#else
  Serial.printf("Searching: '%s' (left 8 first, otherwise right 7)\n", targetName.c_str());
#endif

  NimBLEDevice::init(OBC_DEVICE_NAME);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);

  shiftQueue = xQueueCreate(12, sizeof(uint8_t));
  if (!shiftQueue) Serial.println("[OBC] ERROR: shift queue allocation failed");

  // Run GATT Server (MyWhoosh/OpenBikeControl)
  // and central scanning/pairing with Zwift Click.
  initOBCGattServer();
  initOBCWiFi();

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(new MyScanCallbacks());
  scan->setActiveScan(true);
  scan->setInterval(97);
  scan->setWindow(67);

  scanStartTime = millis();
  scan->start(0, false);
}

// =============================
// LOOP
// =============================
void loop() {
  processOBCShiftQueue();
  startOBCNetworkServices();
  processOBCTcp();

  static uint32_t lastWifiLog = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastWifiLog > 10000) {
    lastWifiLog = millis();
    Serial.printf("[WiFi] Waiting for connection, status=%d\n", (int)WiFi.status());
  }

#if USE_DUAL_CONNECTION
  // Phase 0: timeout without left controller (8) -> Phase 2: search for right controller (7)
  if (dualState == 0 && (millis() - scanStartTime >= SCAN_DUAL_WAIT_MS)) {
    Serial.println("⏱️ No left (8) controller – searching for right (7)...");
    dualState = 2;  // sofort, damit Callbacks Phase 2 sehen
    NimBLEDevice::getScan()->stop();
    delay(100);  // Scan sauber beenden
    scanStartTime = millis();
    NimBLEDevice::getScan()->start(0, false);
  }
  // Phase 2: Timeout only right (7) found → only connect to left (8) next time
  if (dualState == 2 && (millis() - scanStartTime >= SCAN_DUAL_WAIT_MS)) {
    Serial.println("⏱️ Right (7) controller not found – left (8) only.");
    NimBLEDevice::getScan()->stop();
    dualState = 4;
  }
#else
  // Timeout: only 7 found → connect to 7
  if (pDeviceCandidate && (millis() - scanStartTime >= SCAN_WAIT_MS)) {
    Serial.println("⏱️ No left (8) controller found – connecting to right (7).");
    pDevice = pDeviceCandidate;
    pDeviceCandidate = nullptr;
    connectedDeviceId = ZWIFT_DEVICE_RIGHT;
    NimBLEDevice::getScan()->stop();
    doConnect = true;
  }
#endif

#if !USE_DUAL_CONNECTION
  // Connected to left (8), but no button press for 8 seconds -> disconnect and try right (7) next time
  if (pClient && pClient->isConnected() && connectedDeviceId == ZWIFT_DEVICE_LEFT &&
      (millis() - connectionTime >= NO_EVENT_TIMEOUT_MS) &&
      (millis() - lastKeypressTime >= NO_EVENT_TIMEOUT_MS)) {
    Serial.println("⏱️ Left (8) controller sends no events – switching to right (7).");
    onlyRightNextScan = true;
    connectedDeviceId = 0;
    pClient->disconnect();
  }
#endif

#if USE_DUAL_CONNECTION
  // Phase 1: connect only to left (8) controller + handshake ("signal"), then scan for right
  if (doConnectDual && dualState == 1 && pDeviceLeft) {
    doConnectDual = false;
    Serial.println("🔗 Connecting to left (8) controller...");
    pClient = NimBLEDevice::createClient();
    pClient->setConnectionParams(12, 24, 0, 200);
    pClient->setClientCallbacks(new DualClientCallbacks(), false);
    if (!pClient->connect(pDeviceLeft)) {
      Serial.println("❌ Left (8) controller connection failed.");
      delete pDeviceLeft; pDeviceLeft = nullptr;
      NimBLEDevice::deleteClient(pClient); pClient = nullptr;
      dualState = 0; scanStartTime = millis();
      NimBLEDevice::getScan()->start(0, false);
      delay(200);
      return;
    }
    pRcSvc = pClient->getService(RC_SERVICE_NEW);
    if (!pRcSvc) pRcSvc = pClient->getService(RC_SERVICE_OLD);
    if (!pRcSvc || !pickCharacteristicsByProperties(pRcSvc)) {
      Serial.println("❌ Left (8): failed to find service/characteristics.");
      pClient->disconnect();
      NimBLEDevice::deleteClient(pClient); pClient = nullptr;
      delete pDeviceLeft; pDeviceLeft = nullptr;
      dualState = 0; scanStartTime = millis();
      NimBLEDevice::getScan()->start(0, false);
      delay(200);
      return;
    }
    if (!setupRideSession()) {
      Serial.println("❌ Left (8): handshake failed.");
      pClient->disconnect();
      NimBLEDevice::deleteClient(pClient); pClient = nullptr;
      delete pDeviceLeft; pDeviceLeft = nullptr;
      dualState = 0; scanStartTime = millis();
      NimBLEDevice::getScan()->start(0, false);
      delay(200);
      return;
    }
    pClientLeft = pClient; pDualLeftMeas = pMeas; pDualLeftCtrl = pCtrl; pClient = nullptr;
    Serial.println("✅ Left (8) ready (handshake = signal). Searching for right (7)...");
    dualState = 2;
    scanStartTime = millis();
    NimBLEDevice::getScan()->start(0, false);
    delay(200);
    return;
  }

  // Phase 3: connect to right (7) controller (second client)
  if (dualState == 3 && pDeviceRight) {
    Serial.println("🔗 Connecting to right (7) controller...");
    pClient = NimBLEDevice::createClient();
    pClient->setConnectionParams(12, 24, 0, 200);
    pClient->setClientCallbacks(new DualClientCallbacks(), false);
    if (!pClient->connect(pDeviceRight)) {
      Serial.println("❌ Right (7) controller connection failed.");
      if (pClientLeft) { pClientLeft->disconnect(); NimBLEDevice::deleteClient(pClientLeft); pClientLeft = nullptr; }
      pDualLeftMeas = nullptr;
      NimBLEDevice::deleteClient(pClient); pClient = nullptr;
      delete pDeviceLeft; pDeviceLeft = nullptr; delete pDeviceRight; pDeviceRight = nullptr;
      dualState = 0; scanStartTime = millis();
      NimBLEDevice::getScan()->start(0, false);
      delay(200);
      return;
    }
    pRcSvc = pClient->getService(RC_SERVICE_NEW);
    if (!pRcSvc) pRcSvc = pClient->getService(RC_SERVICE_OLD);
    if (!pRcSvc || !pickCharacteristicsByProperties(pRcSvc)) {
      Serial.println("❌ Right (7): failed to find service/characteristics.");
      pClient->disconnect();
      if (pClientLeft) { pClientLeft->disconnect(); NimBLEDevice::deleteClient(pClientLeft); pClientLeft = nullptr; }
      NimBLEDevice::deleteClient(pClient); pClient = nullptr;
      pDualLeftMeas = nullptr;
      delete pDeviceLeft; pDeviceLeft = nullptr; delete pDeviceRight; pDeviceRight = nullptr;
      dualState = 0; scanStartTime = millis();
      NimBLEDevice::getScan()->start(0, false);
      delay(200);
      return;
    }
    if (!setupRideSession()) {
      Serial.println("❌ Right (7): handshake failed.");
      pClient->disconnect();
      if (pClientLeft) { pClientLeft->disconnect(); NimBLEDevice::deleteClient(pClientLeft); pClientLeft = nullptr; }
      NimBLEDevice::deleteClient(pClient); pClient = nullptr;
      pDualLeftMeas = nullptr;
      delete pDeviceLeft; pDeviceLeft = nullptr; delete pDeviceRight; pDeviceRight = nullptr;
      dualState = 0; scanStartTime = millis();
      NimBLEDevice::getScan()->start(0, false);
      delay(200);
      return;
    }
    pClientRight = pClient; pDualRightMeas = pMeas; pDualRightCtrl = pCtrl; pClient = nullptr;
    Serial.println("✅ Both controllers connected. [L]=arrows, [R]=YZBA+");
    dualState = 4;
    delay(200);
    return;
  }
#endif

  // Keep-alive:
//
// Send Info Request every 5 seconds.
//
// Optionally send RideOn every 30 seconds.
//
// Zwift Click enters standby after approximately 1 minute.
  if (KEEPALIVE_INTERVAL_MS > 0 || RIDEON_KEEPALIVE_MS > 0) {
    uint32_t now = millis();
#if USE_DUAL_CONNECTION
    if (dualState == 4) {
      if (KEEPALIVE_INTERVAL_MS > 0 && (now - lastKeepaliveTime >= KEEPALIVE_INTERVAL_MS)) {
        lastKeepaliveTime = now;
        if (pDualLeftCtrl)  sendKeepalive(pDualLeftCtrl);
        if (pDualRightCtrl) sendKeepalive(pDualRightCtrl);
      }
      if (RIDEON_KEEPALIVE_MS > 0 && (now - lastRideOnKeepaliveTime >= RIDEON_KEEPALIVE_MS)) {
        lastRideOnKeepaliveTime = now;
        if (pDualLeftCtrl)  sendRideOnKeepalive(pDualLeftCtrl);
        if (pDualRightCtrl) sendRideOnKeepalive(pDualRightCtrl);
      }
    }
#else
    if (pClient && pClient->isConnected() && pCtrl) {
      if (KEEPALIVE_INTERVAL_MS > 0 && (now - lastKeepaliveTime >= KEEPALIVE_INTERVAL_MS)) {
        lastKeepaliveTime = now;
        sendKeepalive(pCtrl);
      }
      if (RIDEON_KEEPALIVE_MS > 0 && (now - lastRideOnKeepaliveTime >= RIDEON_KEEPALIVE_MS)) {
        lastRideOnKeepaliveTime = now;
        sendRideOnKeepalive(pCtrl);
      }
    }
#endif
  }

  if (doConnect) {
    doConnect = false;

    Serial.println("🔗 Connecting...");

    if (pClient == nullptr) {
      pClient = NimBLEDevice::createClient();
      pClient->setConnectionParams(12, 24, 0, 600);
      pClient->setClientCallbacks(new MyClientCallback(), false);
    }

    if (!pClient->connect(pDevice)) {
      Serial.println("❌ Connection failed.");
      NimBLEDevice::deleteClient(pClient); pClient = nullptr;
      if (pDeviceCandidate) { delete pDeviceCandidate; pDeviceCandidate = nullptr; }
      scanStartTime = millis();
      NimBLEDevice::getScan()->start(0, false);
      delay(200);
      return;
    }

    // Get RC service: prefer NEW FC82, fallback OLD 128-bit :contentReference[oaicite:14]{index=14}
    pRcSvc = pClient->getService(RC_SERVICE_NEW);
    if (!pRcSvc) pRcSvc = pClient->getService(RC_SERVICE_OLD);

    if (!pRcSvc) {
      Serial.println("❌ RC service not found (neither FC82 nor 00000001...).");
      pClient->disconnect();
      return;
    }
    Serial.println("✅ RC service found.");

    if (!pickCharacteristicsByProperties(pRcSvc)) {
      Serial.println("❌ Could not determine RC characteristics correctly.");
      pClient->disconnect();
      return;
    }

    Serial.printf("✅ MEAS UUID: %s\n", pMeas->getUUID().toString().c_str());
    Serial.printf("✅ CTRL UUID: %s\n", pCtrl->getUUID().toString().c_str());
    Serial.printf("✅ RESP UUID: %s\n", pResp->getUUID().toString().c_str());

    if (!setupRideSession()) {
      Serial.println("❌ Setup session failed. Disconnecting...");
      pClient->disconnect();
      return;
    }
  }

  delay(200);
}