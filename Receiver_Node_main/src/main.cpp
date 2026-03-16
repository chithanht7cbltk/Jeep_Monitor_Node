/* Node 2: Receiver + Push to Firestore (update sensorData.faults)
   - Nhận CAN (MCP2515)
   - Khi có value distance mới -> in Serial + update nodes/node_abs_sensor.sensorData.faults
   - Fallback polling nếu interrupt không kích hoạt
*/

#include <Arduino.h>
#include <SPI.h>
#include "mcp2515.h"

// Firebase ESP Client
#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include "addons/TokenHelper.h" // ensure Firebase-ESP-Client lib installed
#include "addons/RTDBHelper.h"  // optional

#include <time.h>

// ------------- CẤU HÌNH MẠNG VÀ FIREBASE -------------
#define WIFI_SSID     "H3-908"
#define WIFI_PASSWORD "66668888"

#define API_KEY       "AIzaSyA-97bzeqkSk5sCPuJGN7oTPja6sytkm2I"
#define USER_EMAIL    "thisun34@gmail.com"
#define USER_PASSWORD "chithanht7cbltk"
#define PROJECT_ID    "jeep-h3t---hcmut"  

// Firestore objects
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// ------------- CẤU HÌNH CAN/MCP2515 -------------
#define SPI_CS_PIN 5
#define CAN_INT_PIN 4
#define CAN_ID_ULTRASONIC 0x100

MCP2515 mcp2515(SPI_CS_PIN);
struct can_frame canMsg;
volatile bool mcp2515_interrupt_fired = false;

// Rate limit / de-dup for Firestore
int last_published_distance = INT32_MIN;
unsigned long lastPublishMs = 0;
const unsigned long publishIntervalMs = 500; // 1 lần/500 ms max

// Pending upload: when a new CAN distance is received we store it here
volatile int pending_distance = INT32_MIN;

// Fallback polling interval if no interrupt seen
unsigned long lastInterruptSeenMs = 0;
const unsigned long interruptTimeoutMs = 2000; // 2s: nếu không có ISR -> bật polling

// =================== WiFi connect ===================
void wifiConnect() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.printf("Connecting to WiFi: %s\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    Serial.print(".");
    delay(500);
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("WiFi connected, IP: %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("WiFi connect FAILED");
  }
}

// =================== ISR ===================
void IRAM_ATTR can_isr() {
  mcp2515_interrupt_fired = true;
  lastInterruptSeenMs = millis();
}

// =================== Firestore update: write sensorData.faults = distance_cm ===================
bool updateFirestore_faults_with_distance(int distance_cm) {
  if (!Firebase.ready()) {
    Serial.println("Firebase not ready.");
    return false;
  }

  String documentPath = "nodes/node_abs_sensor";

  FirebaseJson json;
  // Build Firestore typed JSON to set sensorData.faults
  String keyFaults = "fields/sensorData/mapValue/fields/faults/integerValue";
  json.set(keyFaults.c_str(), distance_cm);

  // lastUpdated as unix seconds
  unsigned long now = millis() / 1000UL;
  String keyNow = "fields/sensorData/mapValue/fields/lastUpdated/integerValue";
  json.set(keyNow.c_str(), now);

  Serial.printf("Patching Firestore: %s -> sensorData.faults = %d\n", documentPath.c_str(), distance_cm);

  // Use patchDocument with updateMask specifying nested field
  // Note: update mask parameter may accept comma-separated fields; here we pass the nested path
  if (Firebase.Firestore.patchDocument(&fbdo, PROJECT_ID, "", documentPath.c_str(), json.raw(), "sensorData.faults")) {
    Serial.println("Firestore patch OK");
    Serial.printf("HTTP code: %d\n", fbdo.httpCode());
    if (fbdo.payload().length()) Serial.printf("Payload: %s\n", fbdo.payload().c_str());
    return true;
  } else {
    Serial.printf("Firestore patch failed: %s\n", fbdo.errorReason().c_str());
    Serial.printf("HTTP code: %d\n", fbdo.httpCode());
    if (fbdo.payload().length()) Serial.printf("Payload: %s\n", fbdo.payload().c_str());
    return false;
  }
}

// =================== Helper: try reading one CAN message (returns true if read ok) ===================
bool tryReadOneCan(int &out_distance_cm) {
  if (mcp2515.readMessage(&canMsg) == MCP2515::ERROR_OK) {
    // debug: print raw id and data
    Serial.printf("CAN read id=0x%03X dlc=%d data=[", canMsg.can_id, canMsg.can_dlc);
    for (uint8_t i = 0; i < canMsg.can_dlc; ++i) {
      Serial.printf("%02X", canMsg.data[i]);
      if (i + 1 < canMsg.can_dlc) Serial.print(' ');
    }
    Serial.println("]");
    if (canMsg.can_id == CAN_ID_ULTRASONIC && canMsg.can_dlc >= 2) {
      out_distance_cm = ((int)canMsg.data[0] << 8) | (int)canMsg.data[1];
      return true;
    } else {
      // ignore other IDs
      return false;
    }
  }
  return false;
}

// =================== CAN receive task ===================
void vTaskCanReceive(void *pvParameters) {
  int received_distance_cm = 0;

  for (;;) {
    bool haveNew = false;

    // If ISR flagged -> drain all messages
    if (mcp2515_interrupt_fired) {
      mcp2515_interrupt_fired = false;
      // drain receive buffer
      while (mcp2515.readMessage(&canMsg) == MCP2515::ERROR_OK) {
        if (canMsg.can_id == CAN_ID_ULTRASONIC && canMsg.can_dlc >= 2) {
          received_distance_cm = ((int)canMsg.data[0] << 8) | (int)canMsg.data[1];
          haveNew = true;
          break; // process latest one; you can process all if needed
        }
      }
    }

    // Fallback: if we haven't seen an interrupt for a while, poll the chip
    if (!haveNew && (millis() - lastInterruptSeenMs > interruptTimeoutMs)) {
      // try to read a message directly (poll)
      int tmp;
      if (tryReadOneCan(tmp)) {
        received_distance_cm = tmp;
        haveNew = true;
      }
    }

    if (haveNew) {
      Serial.printf("Node 2 - Nhận được khoảng cách: %d cm\n", received_distance_cm);

      // Enqueue for upload; uploader task will attempt upload and handle retries.
      pending_distance = received_distance_cm;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// =================== Setup / loop ===================
void setup() {
  Serial.begin(115200);
  delay(100);

  // WiFi: attempt to connect (blocking short time) and wait until connected
  wifiConnect();

  unsigned long wifiWaitStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiWaitStart < 30000) {
    Serial.print(".");
    delay(500);
  }
  Serial.println();

  // Firebase config / auth
  config.api_key = API_KEY;
  auth.user.email = USER_EMAIL;
  auth.user.password = USER_PASSWORD;

  // Token status callback disabled to avoid noisy periodic logs.
  // If you want to debug token refresh issues, uncomment and adjust to log only errors.
  // config.token_status_callback = [](TokenInfo info){
  //   if (info.status != 0) // log only non-zero (error) statuses
  //     Serial.printf("Token status: type=%d, status=%d\n", info.type, info.status);
  // };

  if (WiFi.status() == WL_CONNECTED) {
    // Sync time via NTP before initiating Firebase/TLS
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    Serial.print("Waiting for NTP time sync");
    time_t now = time(nullptr);
    unsigned long tstart = millis();
    while (now < 1600000000UL && (millis() - tstart) < 20000) { // year 2020 epoch guard
      Serial.print('.');
      delay(500);
      now = time(nullptr);
    }
    Serial.println();
    if (now >= 1600000000UL) {
      struct tm timeinfo;
      gmtime_r(&now, &timeinfo);
      Serial.printf("Time synced: %s", asctime(&timeinfo));
    } else {
      Serial.println("Warning: NTP time not synced; TLS may fail");
    }

    Firebase.begin(&config, &auth);
    Firebase.reconnectWiFi(true);

    unsigned long fbWaitStart = millis();
    while (!Firebase.ready() && millis() - fbWaitStart < 20000) {
      Serial.print(".");
      delay(500);
    }
    Serial.println();
    if (Firebase.ready()) {
      Serial.println("Firebase ready");
    } else {
      Serial.println("Warning: Firebase not ready after timeout");
    }
  } else {
    Serial.println("Warning: WiFi not connected — Firebase disabled until network available");
  }

  // Init SPI & MCP2515
  SPI.begin();
  mcp2515.reset();
  mcp2515.setBitrate(CAN_125KBPS, MCP_8MHZ);
  mcp2515.setFilterMask(MCP2515::MASK0, false, 0x7FF);
  mcp2515.setFilter(MCP2515::RXF0, false, CAN_ID_ULTRASONIC);
  mcp2515.setNormalMode();

  // Attach interrupt pin
  pinMode(CAN_INT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(CAN_INT_PIN), can_isr, FALLING);

  Serial.println("Node 2 (Receiver) started...");
  lastInterruptSeenMs = millis();

  // Create task pinned to core 1 (match typical design)
  xTaskCreatePinnedToCore(
    vTaskCanReceive,
    "CanReceive",
    4096,
    NULL,
    2,
    NULL,
    1
  );

  // Create Firestore uploader task: it will try to upload pending_distance when set
  xTaskCreatePinnedToCore(
    [](void *pvParameters){
      (void)pvParameters;
      for(;;) {
        if (pending_distance != INT32_MIN && pending_distance != last_published_distance) {
          int toSend = pending_distance;
          // Respect rate limit
          if (millis() - lastPublishMs < publishIntervalMs) {
            vTaskDelay(pdMS_TO_TICKS(publishIntervalMs));
            continue;
          }

          // Try up to 3 times with brief delay
          bool sent = false;
          for (int attempt = 1; attempt <= 3; ++attempt) {
            if (!Firebase.ready()) {
              Serial.println("Firebase not ready, waiting before upload...");
              vTaskDelay(pdMS_TO_TICKS(1000));
              continue;
            }

            Serial.printf("Attempting Firestore patch (attempt %d) for %d\n", attempt, toSend);
            if (updateFirestore_faults_with_distance(toSend)) {
              sent = true;
              last_published_distance = toSend;
              lastPublishMs = millis();
              pending_distance = INT32_MIN;
              break;
            } else {
              Serial.printf("Upload attempt %d failed, retrying...\n", attempt);
              vTaskDelay(pdMS_TO_TICKS(500 * attempt));
            }
          }

          if (!sent) {
            Serial.println("All upload attempts failed; will retry later.");
            // leave pending_distance as-is so next loop will retry
            vTaskDelay(pdMS_TO_TICKS(2000));
          }
        } else {
          vTaskDelay(pdMS_TO_TICKS(200));
        }
      }
    },
    "FsUploader",
    4096,
    NULL,
    1,
    NULL,
    1
  );
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}
