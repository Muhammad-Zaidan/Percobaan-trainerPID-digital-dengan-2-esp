#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// --- KONFIGURASI ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Pin Definisi (Wemos D1 R32)
const int PIN_SP = 36; // A0
const int PIN_KP = 39; // A3
const int PIN_KI = 34; // A6
const int PIN_KD = 35; // A7
const int PIN_BTN = 4; // Tombol Mode

// Variabel
float setpoint, Kp, Ki, Kd;
float pv_feedback = 0.0; 
float control_signal = 0.0;
float error, last_error, integral;
int mode = 0; // 0=OFF, 1=P, 2=PI, 3=PD, 4=PID
String mode_names[] = {"OFF", "P-Only", "PI-Ctrl", "PD-Ctrl", "PID-Full"};
unsigned long last_btn_time = 0;

void setup() {
  Serial.begin(115200); 
  Serial2.begin(115200, SERIAL_8N1, 16, 17); // RX=16, TX=17
  
  pinMode(PIN_BTN, INPUT_PULLUP);
  
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 failed"));
    for(;;);
  }
  display.clearDisplay();
  display.setTextColor(WHITE);
}

void loop() {
  // 1. INPUT USER
  setpoint = map(analogRead(PIN_SP), 0, 4095, 0, 100) / 10.0; 
  Kp = map(analogRead(PIN_KP), 0, 4095, 0, 100) / 10.0;       
  Ki = map(analogRead(PIN_KI), 0, 4095, 0, 100) / 10.0;       
  Kd = map(analogRead(PIN_KD), 0, 4095, 0, 100) / 100.0;      

  // 2. MODE SWITCH
  if (digitalRead(PIN_BTN) == LOW) {
    if (millis() - last_btn_time > 300) {
      mode++;
      if (mode > 4) mode = 0;
      integral = 0;
      last_btn_time = millis();
    }
  }

  // 3. TERIMA FEEDBACK DARI PLANT
  if (Serial2.available()) {
    String inData = Serial2.readStringUntil('\n');
    if (inData.startsWith("PV:")) {
      pv_feedback = inData.substring(3).toFloat();
    }
  }

  // 4. ALGORITMA PID
  error = setpoint - pv_feedback;
  float P = 0, I = 0, D = 0;
  
  if (mode != 0) {
    P = Kp * error;
    if (mode == 2 || mode == 4) { 
      integral += error * 0.05; 
      if (integral > 100) integral = 100; 
      if (integral < -100) integral = -100;
      I = Ki * integral;
    }
    if (mode == 3 || mode == 4) {
      D = Kd * (error - last_error) / 0.05;
    }
    control_signal = P + I + D;
    
    if (control_signal > 10.0) control_signal = 10.0;
    if (control_signal < 0.0) control_signal = 0.0;
  } else {
    control_signal = 0;
    integral = 0; // Reset integral saat OFF
  }
  last_error = error;

  // 5. KIRIM DATA LENGKAP KE PLANT (Ini yang diperbaiki)
  // Format: "SP:5.00,U:3.50"
  Serial2.print("SP:"); Serial2.print(setpoint);
  Serial2.print(",U:"); Serial2.println(control_signal);

  // 6. UPDATE DISPLAY
  static unsigned long last_disp = 0;
  if (millis() - last_disp > 200) {
    updateOLED();
    last_disp = millis();
  }
  delay(50);
}

void updateOLED() {
  display.clearDisplay();
  
  display.setTextSize(1);
  display.setCursor(0,0); display.print(mode_names[mode]); 
  display.setCursor(70,0); display.print("SP:"); display.print(setpoint, 1);
  
  display.setTextSize(2);
  display.setCursor(0,15); display.print("PV:"); display.print(pv_feedback, 2); 
  
  display.setTextSize(1);
  display.setCursor(0,35); display.print("OUT: "); display.print(control_signal, 2);
  
  display.setCursor(0,50);
  display.print("P:"); display.print(Kp,1);
  display.print(" I:"); display.print(Ki,1);
  display.print(" D:"); display.print(Kd,2);
  
  display.display();
}