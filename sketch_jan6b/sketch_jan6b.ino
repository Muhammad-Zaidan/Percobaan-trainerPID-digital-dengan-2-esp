#include <HardwareSerial.h>

// --- PIN DEFINITIONS ---
const int PIN_POT1 = 4;
const int PIN_POT2 = 5;
const int PIN_BTN_CFG = 6;
const int PIN_BTN_DIST = 7;
const int PIN_BTN_START = 15;

// --- UART ---
const int RX_PIN = 18;
const int TX_PIN = 17;
HardwareSerial ControllerSerial(1);

// --- VARIABEL ---
float dt = 0.05; // 50ms
float current_time = 0.0; // Waktu simulasi berjalan
const float STOP_TIME = 10.0; // Stop otomatis di 10 detik

// Sinyal
float Setpoint_Ref = 0.0; // Ini yang garis Biru di Plotter
float U_in = 0.0;         // Sinyal Kontrol (Gas)
float Y_out = 0.0;        // PV (Garis Merah)

// State Physics
float y_node1 = 0.0; 
float y_node2 = 0.0; 
float tau1 = 1.0; 
float tau2 = 1.0; 
float K = 1.0; 

int config_mode = 0; 
bool is_running = false; // Status simulasi
float disturbance = 0.0;

unsigned long last_btn_cfg = 0;
unsigned long last_btn_start = 0;

void setup() {
  Serial.begin(115200); 
  ControllerSerial.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);

  pinMode(PIN_BTN_CFG, INPUT_PULLUP);
  pinMode(PIN_BTN_DIST, INPUT_PULLUP);
  pinMode(PIN_BTN_START, INPUT_PULLUP);
  
  analogReadResolution(12); 
}

void loop() {
  unsigned long start_loop = millis();

  // A. BACA PARAMETER
  tau1 = map(analogRead(PIN_POT1), 0, 4095, 1, 50) / 10.0;
  tau2 = map(analogRead(PIN_POT2), 0, 4095, 1, 50) / 10.0;

  // B. TOMBOL CONFIG
  if (digitalRead(PIN_BTN_CFG) == LOW) {
    if (millis() - last_btn_cfg > 300) {
      config_mode++;
      if (config_mode > 2) config_mode = 0;
      // Reset state tapi JANGAN start
      y_node1 = 0; y_node2 = 0; Y_out = 0; current_time = 0;
      is_running = false;
      Serial.println("Config Changed - System Reset");
      last_btn_cfg = millis();
    }
  }

  // C. TOMBOL START (SIMULINK RUN STYLE)
  if (digitalRead(PIN_BTN_START) == LOW) {
    if (millis() - last_btn_start > 300) {
      // RESET SEGALA HAL UNTUK MULAI DARI 0 DETIK
      y_node1 = 0; 
      y_node2 = 0; 
      Y_out = 0; 
      current_time = 0.0; 
      is_running = true; // Mulai jalan!
      last_btn_start = millis();
    }
  }

  // D. TOMBOL DISTURBANCE
  if (digitalRead(PIN_BTN_DIST) == LOW) disturbance = -3.0;
  else disturbance = 0.0;

  // E. TERIMA DATA DARI KONTROLER (PARSING BARU)
  // Harapan: "SP:5.00,U:2.50"
  if (ControllerSerial.available()) {
    String inData = ControllerSerial.readStringUntil('\n');
    
    // Cari posisi koma
    int commaIndex = inData.indexOf(',');
    
    if (commaIndex > 0) {
      // Pisahkan string
      String partSP = inData.substring(0, commaIndex); // "SP:5.00"
      String partU = inData.substring(commaIndex + 1); // "U:2.50"
      
      if (partSP.startsWith("SP:")) Setpoint_Ref = partSP.substring(3).toFloat();
      if (partU.startsWith("U:")) U_in = partU.substring(2).toFloat();
    }
  }

  // F. LOGIKA SIMULASI (Hanya jalan jika is_running = true)
  if (is_running) {
    
    // 1. Cek Batas Waktu
    if (current_time >= STOP_TIME) {
      is_running = false; // STOP!
      // Opsional: Kirim tanda stop ke serial
    } else {
      current_time += dt; // Tambah waktu
      
      // 2. Fisika
      float input_plant = U_in + disturbance;
      if (input_plant > 10.0) input_plant = 10.0;
      if (input_plant < 0.0) input_plant = 0.0;

      if (config_mode == 0) { // Single
        float dy1 = (dt / tau1) * ((K * input_plant) - y_node1);
        y_node1 += dy1;
        Y_out = y_node1;
      } else if (config_mode == 1) { // Series
        float dy1 = (dt / tau1) * ((K * input_plant) - y_node1);
        y_node1 += dy1;
        float dy2 = (dt / tau2) * (y_node1 - y_node2);
        y_node2 += dy2;
        Y_out = y_node2;
      } else if (config_mode == 2) { // Parallel
        float dy1 = (dt / tau1) * ((0.5 * input_plant) - y_node1);
        y_node1 += dy1;
        float dy2 = (dt / tau2) * ((0.5 * input_plant) - y_node2);
        y_node2 += dy2;
        Y_out = y_node1 + y_node2;
      }
      
      // 3. KIRIM DATA KE LAPTOP (HANYA SAAT RUNNING)
      // Garis Biru sekarang adalah Setpoint, bukan U_in lagi
      Serial.print("Setpoint(SP):"); Serial.print(Setpoint_Ref); 
      Serial.print(",");
      Serial.print("Respon(PV):"); Serial.print(Y_out);
      Serial.print(",");
      Serial.print("Sinyal_Kontrol:"); Serial.println(U_in); // Warna ketiga (misal Hijau)
    }
  }

  // G. KIRIM FEEDBACK KE KONTROLER (SELALU KIRIM)
  // Agar OLED tidak bengong walau simulasi stop
  ControllerSerial.print("PV:");
  ControllerSerial.println(Y_out);

  // Jaga Timing
  while (millis() - start_loop < 50);
}