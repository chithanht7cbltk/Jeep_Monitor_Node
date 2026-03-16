/*
 * NODE 1: SENDER (Measurement Node)
 * Đọc cảm biến siêu âm bằng interrupt và gửi qua CAN.
 * Tích hợp bù trừ nhiệt độ từ DHT22.
 */

#include <Arduino.h>
#include <SPI.h>
#include "mcp2515.h" // Thư viện từ autowp
#include <DHT.h>     // Thư viện cảm biến DHT

// ----- Cấu hình chân -----
#define SPI_CS_PIN 5
#define CAN_INT_PIN 4 
#define TRIG_PIN 12
#define ECHO_PIN 13
#define DHT_PIN 14       
#define DHT_TYPE DHT22  

// ----- Cấu hình CAN -----
#define CAN_ID_ULTRASONIC 0x100 
MCP2515 mcp2515(SPI_CS_PIN);
struct can_frame canMsg;

// ----- Đối tượng cảm biến -----
DHT dht(DHT_PIN, DHT_TYPE); // Khởi tạo đối tượng DHT

// ----- Biến toàn cục cho Cảm biến -----
volatile long startTime = 0;
volatile long duration = 0;
volatile bool newData = false;
int distance_cm = 0;

// Biến toàn cục cho nhiệt độ 
volatile float currentTemperature = 20.0; // Mặc định 20 độ C
SemaphoreHandle_t temperatureMutex;       // Mutex để bảo vệ biến nhiệt độ

// ----- Task Handles của FreeRTOS -----
TaskHandle_t h_vTaskSensorRead;
TaskHandle_t h_vTaskCanSend;
TaskHandle_t h_vTaskReadDHT; // Handle cho task DHT

// ----- ISR cho chân ECHO -----
void IRAM_ATTR echo_isr() {
  if (digitalRead(ECHO_PIN) == HIGH) {
    startTime = micros(); 
  } else {
    duration = micros() - startTime; 
    newData = true; 
  }
}

// ----- Task 1: Đọc Cảm biến Siêu âm -----
void vTaskSensorRead(void *pvParameters) {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), echo_isr, CHANGE); 

  float localTemp = 20.0; // Biến tạm lưu nhiệt độ
  float speedOfSound_m_s = 343.0;
  float speedOfSound_cm_us = 0.0343;

  for (;;) {
    // 1. Kích hoạt cảm biến 
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2); 
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    // 2. Chờ dữ liệu mới 
    vTaskDelay(pdMS_TO_TICKS(50)); 

    // 3. Xử lý dữ liệu nếu có
    if (newData) {
      newData = false; 
      
      // Tính toán khoảng cách với bù nhiệt
      
      // 3.1: Lấy nhiệt độ hiện tại một cách an toàn
      if (xSemaphoreTake(temperatureMutex, (TickType_t)10) == pdTRUE) {
          localTemp = currentTemperature; // Lấy giá trị global
          xSemaphoreGive(temperatureMutex); // Nhả khóa
      }
      
      // 3.2: Tính vận tốc âm thanh (m/s)
      // Công thức: v = 331.4 + (0.6 * T)
      speedOfSound_m_s = 331.4 + (0.6 * localTemp);
      
      // 3.3: Đổi vận tốc ra cm/micro-giây (cm/us)
      // (m/s) * 100 (cm/m) / 1,000,000 (us/s) = m/s / 10000
      speedOfSound_cm_us = speedOfSound_m_s / 10000.0;

      // 3.4: Tính khoảng cách
      distance_cm = (int)((duration * speedOfSound_cm_us) / 2.0);

    } else {
      distance_cm = -1; // Lỗi timeout
    }
    
    // In ra để debug (thêm nhiệt độ)
    Serial.printf("Node 1 - Temp: %.1f*C, Dist: %d cm\n", localTemp, distance_cm);

    // Chạy lại sau 100ms
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ----- Task 2: Gửi CAN (Giữ nguyên) -----
void vTaskCanSend(void *pvParameters) {
  canMsg.can_id = CAN_ID_ULTRASONIC;
  canMsg.can_dlc = 2; 

  for (;;) {
    canMsg.data[0] = (uint8_t)(distance_cm >> 8); 
    canMsg.data[1] = (uint8_t)(distance_cm & 0xFF); 
    mcp2515.sendMessage(&canMsg);

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ----- MỚI: Task 3: Đọc Cảm biến Nhiệt độ -----
void vTaskReadDHT(void *pvParameters) {
    float temp;
    for (;;) {
        temp = dht.readTemperature();

        if (!isnan(temp)) {
            // Khóa Mutex trước khi ghi vào biến global
            if (xSemaphoreTake(temperatureMutex, (TickType_t)10) == pdTRUE) {
                currentTemperature = temp;
                xSemaphoreGive(temperatureMutex); // Nhả khóa
            }
        } else {
            Serial.println("Lỗi đọc DHT!");
        }

        // Nhiệt độ thay đổi chậm, chỉ cần đọc mỗi 5 giây
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}


// ----- Hàm Setup -----
void setup() {
  Serial.begin(115200);
  SPI.begin(); 
  
  // Khởi tạo DHT
  dht.begin();
  
  // Khởi tạo Mutex
  temperatureMutex = xSemaphoreCreateMutex();

  // Khởi tạo MCP2515
  mcp2515.reset();
  mcp2515.setBitrate(CAN_125KBPS, MCP_8MHZ); 
  mcp2515.setNormalMode();

  Serial.println("Node 1 (Sender) khoi dong...");

  // Tạo các Task và ghim vào Core 1
  xTaskCreatePinnedToCore(
      vTaskSensorRead,    // Hàm task
      "SensorRead",       // Tên task
      2048,               // Kích thước stack
      NULL,               // Tham số
      2,                  // Ưu tiên (Tăng lên 2)
      &h_vTaskSensorRead, // Task handle
      1);                 // Ghim vào Core 1

  xTaskCreatePinnedToCore(
      vTaskCanSend,       // Hàm task
      "CanSend",          // Tên task
      2048,               // Kích thước stack
      NULL,               // Tham số
      1,                  // Ưu tiên (Thấp hơn)
      &h_vTaskCanSend,    // Task handle
      1);                 // Ghim vào Core 1

  // Tạo task đọc DHT
  xTaskCreatePinnedToCore(
      vTaskReadDHT,       // Hàm task
      "ReadDHT",          // Tên task
      2048,               // Kích thước stack
      NULL,               // Tham số
      1,                  // Ưu tiên
      &h_vTaskReadDHT,    // Task handle
      1);                 // Ghim vào Core 1

}

void loop() {
  vTaskDelay(portMAX_DELAY);
}