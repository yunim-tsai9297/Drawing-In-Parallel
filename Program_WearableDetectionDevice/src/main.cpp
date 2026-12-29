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

/* find ESP32 Mac Address
void readMacAddress(){
  uint8_t baseMac[6];
  esp_err_t ret = esp_wifi_get_mac(WIFI_IF_STA, baseMac);
  if (ret == ESP_OK) {
    Serial.printf("%02x:%02x:%02x:%02x:%02x:%02x\n",
      baseMac[0], baseMac[1], baseMac[2],
      baseMac[3], baseMac[4], baseMac[5]);
  } else {
    Serial.println("Failed to read MAC address");
  }
}*/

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

  /* read & display Mac Address in Serial Monitor
  WiFi.mode(WIFI_STA);
  WiFi.begin();   
  Serial.print("[DEFAULT] ESP32 Board MAC Address: ");
  readMacAddress();
  */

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
  
  // Calculating 3 axis to find suitable value for Servo
  //float pitchXZ = atan2f((float)ax, (float)az) * 180.0f / PI;
  //float pitchYZ = atan2f((float)ay, (float)az) * 180.0f / PI;
  //float pitchXY = atan2f((float)ax, (float)ay) * 180.0f / PI;
  //Serial.printf("XZ:%.1f  YZ:%.1f  XY:%.1f\n", pitchXZ, pitchYZ, pitchXY);
  // Calculatung XZ Value
  float rawValue = atan2f((float)ax, (float)az) * 180.0f / PI;

  /* Motion detection threshold */
  // Accelerometer angle (stable, affected by vibration)
  float accelAngle = atan2f((float)ax, (float)az) * 180.0f / PI;
  // Gyroscope rate - use the axis with largest change 
  // during elbow movement
  float gyroRate = gz / 131.0f;  // convert to deg/s（±250deg/s range）
  // If gyro rate is below threshold → treat as stationary
  float gyroThreshold = 8.0f;  // deg/s


  // Low pass filter
  //smoothData = 0.80f * smoothData + 0.20f * rawValue;
  float dt = 0.08f;  // correspond to delay 80ms
  // 95% Gyroscope + 5% Accelerator
  //smoothData = 0.95f * (smoothData + gyroRate * dt) + 0.05f * accelAngle;
  if (abs(gyroRate) > gyroThreshold) {
  // Moving: use complementary filter (gyro dominant)
    smoothData = 0.95f * (smoothData + gyroRate * dt) + 0.05f * accelAngle;
  } else {
  // Stationary: use accelerometer only to prevent drift
    smoothData = 0.90f * smoothData + 0.10f * accelAngle;
  }
  dataRead.MPU = smoothData;
  

  /* Mapping to Servo Angle */
  int servo1Angle = map((int)smoothData, 5, 23, 10, 45);
  servo1Angle = constrain(servo1Angle, 10, 40);

  // Sending via ESP-NOW
  esp_err_t result = esp_now_send(receiverAdd, (uint8_t *) &dataRead, sizeof(dataRead));
  if (result == ESP_OK) {
    Serial.println("ESP-NOW Sent Success");
  } else {
    Serial.println("Error ESP-NOW Sent");
  }

  // Debugging
  /*Serial.printf("Pot1:%4d  Pot2:%4d  rawMPU:%6.1f smoMPU:%6.1f armServo:%3d\n",
                dataRead.Pot1,
                dataRead.Pot2,
                //rawValue,
                smoothData,
                servo1Angle
                //result == ESP_OK ? "SUCCESS" : "FAIL"
                );
*/
  Serial.printf("Pot1:%4d  Pot2:%4d  accel:%6.1f  gyro:%6.1f  fused:%6.1f  servo:%3d  %s\n",
                dataRead.Pot1, dataRead.Pot2,
                accelAngle, gyroRate, smoothData, servo1Angle,
                abs(gyroRate) > gyroThreshold ? "MOVING" : "STILL");


  delay(80);
}

