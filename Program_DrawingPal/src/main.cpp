#include <Arduino.h>
//libraries
#include <ESP32Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h> 
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>

// Master MAC Address（Wearable Detection Device） ──────────────────────────
uint8_t masterAdd[] = {0x34, 0x5f, 0x45, 0xc5, 0xa0, 0x2c};

/* Servo Set Up */
// assign variable Sensors' Pin to PIN GPIOXX
// ESP32 pin connected to Servo Motor's pin
#define SERVO_PIN01        27 // (Arm - MS24_1)
#define SERVO_PIN02        25 // (Wrist - MS24_2) 
#define SERVO_PIN03        32 // (Pen Lift - MG99S) 

// create Servo objects
Servo Servo01; 
Servo Servo02; 
Servo Servo03; 

// Variables for readings
int servo1Angle = 0, servo2Angle = 0, servo3Angle = 0;  

/* ESP-Now Set Up */
/* Structure to send data */
// Must match the master structure
typedef struct {
    int Pot1;
    int Pot2;
    float MPU;
} SensorsData;

// create an object to handle sensor
SensorsData inData; // hold incoming sensors readings

// store information about the peer
esp_now_peer_info_t peerInfo;

// Connection status
volatile bool connected = false;
unsigned long lastRxTime = 0;

/* Callback function: when data is received */
void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  memcpy(&inData, incomingData, sizeof(inData));
  connected = true;
  lastRxTime = millis();

  // MPU → Servo01
  // ax, az, gz
  servo1Angle = map((int)inData.MPU, -7, 12, 10, 40);
  servo1Angle = constrain(servo1Angle, 10, 40);
  Servo01.write(servo1Angle);

  // Pot1 → Servo02
  servo2Angle = map((int)inData.Pot1, 2050, 2950,135, 175);
  servo2Angle = constrain(servo2Angle, 135, 175);
  Servo02.write(servo2Angle);

  // Pot2 → Servo03
  // Pen Lift Value: on Chair/Bench
  servo3Angle = map((int)inData.Pot2, 2570, 2600, 0, 20);
  // Pen Lift Value: on Field/Floor
  //servo3Angle = map((int)inData.Pot2, 2580, 2710, 0, 35);
  // Pen Lift Value: on Table
  //servo3Angle = map((int)inData.Pot2, 2580, 2710, 0, 35);
  servo3Angle = constrain(servo3Angle, 0, 20);
  Servo03.write(servo3Angle);

  Serial.printf("Recv → Arm:%.1f>%d  Wrist:%d>%d  PenLift:%d>%d\n", 
                inData.MPU, servo1Angle,
                inData.Pot1, servo2Angle,
                inData.Pot2, servo3Angle);
}


/* LCD Set Up */
// set the LCD number of columns and rows
int lcdColumns = 16;
int lcdRows = 2;
// set LCD address, number of columns and rows
// if don't know the display address, run an I2C scanner sketch
LiquidCrystal_I2C lcd(0x27, lcdColumns, lcdRows); 
// set up display texts 
String messageStatic = "Drawing Pal";

// define States of DP with texts
enum DPState_LCD {
  STATE_HELLO,          // Power on: show "Hello"
  STATE_DETECTING,      // detecting ESP-NOW
  STATE_READY,          // Connection ready: "Let's Draw!"
  STATE_FAIL,           // Connection fail: "Try Again"
  STATE_DRAWING         // Data received, servo moves: "Drawing..."
};
DPState_LCD dpState = STATE_HELLO;
unsigned long stateStartTime = 0;

// function to check connection & show states on LCD
void updateLCD() {
  unsigned long now = millis();

  // States Transition
  switch (dpState) {
    case STATE_HELLO:
      // Wait 3s then move to detecting
      if (now - stateStartTime > 3000) {
        dpState = STATE_DETECTING;
        stateStartTime = now;
      }
      break;

    case STATE_DETECTING:
      // Wait 3s then check connection
      if (now - stateStartTime > 3000) {
        if (connected) {
          dpState = STATE_READY;
        } else {
          dpState = STATE_FAIL;
        }
        stateStartTime = now;
      }
      break;

    case STATE_READY:
     // Wait 2s then go to drawing
      if (now - stateStartTime > 2000) {
        dpState = STATE_DRAWING;
        stateStartTime = now;
      }
      break;

    case STATE_FAIL:
      // Wait 3s then go back to detecting
      if (now - stateStartTime > 3000) {
        dpState = STATE_DETECTING;
        stateStartTime = now;
      }
      break;

    case STATE_DRAWING:
      // If no data for 3s → connection lost
      if (now - lastRxTime > 3000) {
        connected = false;
        dpState = STATE_DETECTING;
        stateStartTime = now;
      }
      break;
  }

  // Display 
  lcd.setCursor(2, 0);
  lcd.print(messageStatic);
  lcd.setCursor(0, 1);
  switch (dpState) {
    case STATE_HELLO:
      lcd.print("Hello           ");
      break;
    case STATE_DETECTING:
      lcd.print(connected ? "Connection ON   " : "Connection OFF  ");
      break;
    case STATE_READY:
      lcd.print("Let's Draw!     ");
      break;
    case STATE_FAIL:
      lcd.print("Try Again       ");
      break;
    case STATE_DRAWING:
      // Animation: cycle through 0~2 dots every 500ms
      int dots = (now / 500) % 4;  // 0, 1, 2, 3 cycling
      char drawAnm[17] = "Drawing         ";
      for (int i = 0; i < dots; i++) {
        drawAnm[7 + i] = '.';
      }
      lcd.print(drawAnm);
      break;
  }
  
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
}
*/


void setup() {
  // Initialize serial communication
  Serial.begin(115200);
  Wire.begin(21, 22);
  //delay(100);
  Serial.println("=== DP BOOT OK ===");

  /* Servo Set Up */
  //Initialize Servo
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  Servo01.setPeriodHertz(50);
  Servo02.setPeriodHertz(50);
  Servo03.setPeriodHertz(50);
  // Attach servo to pin
  Servo01.attach(SERVO_PIN01);
  Servo02.attach(SERVO_PIN02);
  Servo03.attach(SERVO_PIN03);
  // Set initial servo position
  Servo01.write(25);    //range: 15-40 (min 0)
  Servo02.write(160);  //range: 145-180 (min 125)
  Servo03.write(0);    //range:0-30

  /* LCD Set Up */
  // initialize LCD
  lcd.init();
  // turn on LCD backlight                      
  lcd.backlight(); 

  
  /* ESP-NOW Set Up*/
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    lcd.setCursor(0, 1);
    lcd.print("ESP-NOW FAIL      ");
    while (1) delay(1000);
  }
  // Register peer
  memcpy(peerInfo.peer_addr, masterAdd, 6);
  peerInfo.channel = 0;  
  peerInfo.encrypt = false;
  // Add peer        
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Failed to add peer");
    return;
  } 
  // Register for a callback function that will be called when data is received
  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
  Serial.println("Connection ready.");

  /* read & display Mac Address in Serial Monitor
  WiFi.mode(WIFI_STA);
  WiFi.begin();   
  Serial.print("[DEFAULT] ESP32 Board MAC Address: ");
  readMacAddress();
  */

  // record start time
  stateStartTime = millis();
}

void loop() {
  // show LCD
  // LCD updates every 500ms
  static unsigned long lastLCD = 0;
  if (millis() - lastLCD > 500) {
    lastLCD = millis();
    updateLCD();
  }

  delay(80);
  
}

