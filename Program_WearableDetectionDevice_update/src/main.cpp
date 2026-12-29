#include <Arduino.h>
//libraries
#include <MPU6050.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>

// Receiver MAC Address（Drawing Pal） ──────────────────────────
uint8_t receiverAdd[] = {0x38, 0x18, 0x2b, 0xe8, 0xe1, 0x78};

/* assign variable Sensors' Pin to PIN GPIOXX */
// Potentiometers
#define POTENTIO_PIN01  35  // (Wrist - MS24_2)
#define POTENTIO_PIN02  39  // (Pen Lift - MG99S)
// MPU6050
#define SCL_PIN   22
#define SDA_PIN   21

/* Structure to send data */
// Must match the receiver structure
typedef struct {
    int Pot1;
    int Pot2;
    float MPU;
} SensorsData;

// create an object to handle sensor
MPU6050 mpu; // (Arm - MS24_1)
SensorsData dataRead; // hold sensors readings

// store information about the peer
esp_now_peer_info_t peerInfo;
// Low pass filter (低通濾波)
static float smoothData = 0;

/* Callback function: when data is sent */
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Send Data Success" : "Send Data Fail");
}

/* Initializing MPU6050 */
bool initMPU() {
  mpu.initialize();
  mpu.setSleepEnabled(false);
  delay(100);
  uint8_t whoami = mpu.getDeviceID();
  Serial.printf("WHO_AM_I: 0x%02X\n", whoami);
  // Accept 0x34 (=0x68>>1) or 0x38 (=0x70>>1)
  if (whoami == 0x00 || whoami == 0xFF) {
    Serial.println("MPU6050 not found");
    return false;
  }
  Serial.println("MPU6050 ready.");
  return true;
}

void setup() {
  // Initialize serial communication
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(50000);
  Wire.setTimeOut(50);
  Serial.println("=== WDD BOOT OK ===");
  
   if (!initMPU()) {
    Serial.println("MPU6050 init failed at boot");
  }

  /* ESP-NOW Set Up*/
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  // Once ESPNow is successfully initialized, register for Send CB to
  // get the status of Trasnmitted packet
  esp_now_register_send_cb(esp_now_send_cb_t(OnDataSent));
  // Register peer
  memcpy(peerInfo.peer_addr, receiverAdd, 6);
  peerInfo.channel = 0;  
  peerInfo.encrypt = false;
  // Add peer        
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Failed to add peer");
    return;
  } 
  Serial.println("Connection ready.");

}

void loop() {
  /* Get Readings: Potentiometers */
  // potentiometers value 0-4095 for ESP32 12-bit ADC
  dataRead.Pot1 = analogRead(POTENTIO_PIN01);
  dataRead.Pot2 = analogRead(POTENTIO_PIN02);

  /* Get Readings: MPU6050 */
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  //Serial.printf("ax:%6d ay:%6d az:%6d | gx:%6d gy:%6d gz:%6d\n",
  //              ax, ay, az, gx, gy, gz);
  
  // Detect MPU disconnection: all zeros means no response
  if (ax == 0 && ay == 0 && az == 0 && gz == 0) {
    Serial.println("MPU6050 lost - reinitializing...");
    Wire.begin(21, 22);
    Wire.setClock(50000);
    Wire.setTimeOut(50);
    delay(200);
    if (!initMPU()) {
      Serial.println("MPU6050 reconnect failed, retrying...");
      delay(500);
      return;  // Skip this loop, try again next cycle
    }
    smoothData = 0;  // Reset filter after reconnection
    return;
  }

  /* Motion detection threshold */
  // Gyro Z (yaw) axis for arm left/right movement
  float gzRate = gz / 131.0f;
  float gyroThreshold = 10.0f;  // gz is ±2 when still
  // Low pass filter
  float dt = 0.08f;             // correspond to delay 80ms
  if (abs(gzRate) > gyroThreshold) {
    // Moving: integrate gz to get position
    smoothData += gzRate * dt;
    // Constrain to prevent drifting
    smoothData = constrain(smoothData, -60.0f, 60.0f);
  } else {
    // Stationary: slowly decay back toward zero
    smoothData *= 0.95f;
  }
  dataRead.MPU = smoothData;

  /* Mapping to Servo Angle */
  int servo1Angle = map((int)smoothData, -40, 40, 10, 45);
  servo1Angle = constrain(servo1Angle, 10, 40);

  // Sending via ESP-NOW
  esp_err_t result = esp_now_send(receiverAdd, (uint8_t *) &dataRead, sizeof(dataRead));
  if (result == ESP_OK) {
    Serial.println("ESP-NOW Sent Success");
  } else {
    Serial.println("Error ESP-NOW Sent");
  }

  // Debugging
  Serial.printf("Pot1:%4d  Pot2:%4d  gz:%6.1f  fused:%6.1f  servo:%3d  %s\n",
                dataRead.Pot1, dataRead.Pot2,
                gzRate, smoothData, servo1Angle,
                abs(gzRate) > gyroThreshold ? "MOVING" : "STILL");
  delay(80);
}

