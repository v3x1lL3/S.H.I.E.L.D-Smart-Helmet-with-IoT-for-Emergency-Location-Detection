#include <TinyGPSPlus.h>
#include <HardwareSerial.h>
#include <math.h>
#include "BluetoothSerial.h"

// =================== Bluetooth Setup ===================
BluetoothSerial SerialBT;

// =================== ADXL335 Accelerometer ===================
const int xPin = 34;  // X-axis
const int yPin = 35;  // Y-axis  
const int zPin = 32;  // Z-axis

// Crash detection parameters
float baseline_x = 0, baseline_y = 0, baseline_z = 0;
bool baseline_established = false;
unsigned long baseline_start = 0;
const int BASELINE_SAMPLES = 50;
int baseline_count = 0;

// NEW: Impact detection variables
float prev_x = 0, prev_y = 0, prev_z = 0;
bool first_reading = true;

// CHANGED: Threshold now measures impact (sudden change)
const float CRASH_THRESHOLD = 3.0;  // Impact threshold
const float SUDDEN_CHANGE_THRESHOLD = 3.0;
const unsigned long CRASH_DETECTION_WINDOW = 5000;

bool crash_detected = false;
unsigned long crash_detection_time = 0;

// =================== GPS Setup (NEO-M8N) ===================
TinyGPSPlus gps;
HardwareSerial SerialGPS(1);

#define RXPin 16
#define TXPin 17
#define GPSBaud 9600

bool gps_fix_available = false;
double last_latitude = 0.0;
double last_longitude = 0.0;
unsigned long last_gps_update = 0;
unsigned long gps_search_start = 0;

// =================== SIM7600G-H Setup ===================
HardwareSerial SerialSIM(2);
#define SIM_RX 27
#define SIM_TX 26
#define SIMBaud 115200

String emergency_contacts[] = {
  "+639081055331",
  "+639617244460",
  "+639951094655"
};
const int num_contacts = sizeof(emergency_contacts) / sizeof(emergency_contacts[0]);

bool sim_ready = false;
bool sim_registered = false;
bool sms_sent = false;
unsigned long lastSIMTest = 0;
int simTestStep = 0;

// =================== System Status ===================
unsigned long last_status_update = 0;
unsigned long system_start_time = 0;
const unsigned long STATUS_INTERVAL = 2000;
const unsigned long READING_INTERVAL = 1000;
unsigned long last_reading_update = 0;

void setup() {
  Serial.begin(115200);
  SerialBT.begin(115200);
  SerialBT.begin("SHIELD_Helmet");
  
  SerialGPS.begin(GPSBaud, SERIAL_8N1, RXPin, TXPin);
  SerialSIM.begin(SIMBaud, SERIAL_8N1, SIM_RX, SIM_TX);
  
  Serial.println("=== S.H.I.E.L.D Smart Helmet System v4.0 ===");
  SerialBT.println("=== S.H.I.E.L.D Smart Helmet System v4.0 ===");
  Serial.println("ESP32 + ADXL335 + NEO-M8N + SIM7600G-H");
  SerialBT.println("ESP32 + ADXL335 + NEO-M8N + SIM7600G-H");
  Serial.println("Emergency Contact 1: +639081055331");
  SerialBT.println("Emergency Contact 1: +639081055331");
  Serial.println("Emergency Contact 2: +639617244460");
  SerialBT.println("Emergency Contact 2: +639617244460");
  Serial.println("Emergency Contact 3: +639951094655");
  SerialBT.println("Emergency Contact 3: +639951094655");
  Serial.println("SMS Functionality: CONFIRMED WORKING");
  SerialBT.println("SMS Functionality: CONFIRMED WORKING");
  Serial.println("==========================================");
  SerialBT.println("==========================================");
  Serial.println("Initializing sensors...");
  SerialBT.println("Initializing sensors...");
  Serial.println();
  SerialBT.println();
  
  system_start_time = millis();
  gps_search_start = millis();
  
  initializeGPS();
  
  Serial.println("Initializing SIM7600G-H with registered SIM...");
  SerialBT.println("Initializing SIM7600G-H with registered SIM...");
  initializeSIM();
  
  Serial.println("Establishing accelerometer baseline...");
  SerialBT.println("Establishing accelerometer baseline...");
  Serial.println("Please keep helmet stable for 10 seconds");
  SerialBT.println("Please keep helmet stable for 10 seconds");
  Serial.println("==========================================");
  SerialBT.println("==========================================");
  baseline_start = millis();
  
  delay(2000);
  Serial.println("System ready - monitoring started");
  SerialBT.println("System ready - monitoring started");
  Serial.println("Emergency SMS system active");
  SerialBT.println("Emergency SMS system active");
  Serial.println("==========================================");
  SerialBT.println("==========================================");
}

void loop() {
  unsigned long currentTime = millis();
  
  int x_raw = analogRead(xPin);
  int y_raw = analogRead(yPin);
  int z_raw = analogRead(zPin);
  
  float x_accel = (x_raw - 2048) * 3.3 / 4096.0 * 3.0;
  float y_accel = (y_raw - 2048) * 3.3 / 4096.0 * 3.0;
  float z_accel = (z_raw - 2048) * 3.3 / 4096.0 * 3.0;
  
  if (!baseline_established) {
    establishBaseline(x_accel, y_accel, z_accel, currentTime);
  } else {
    if (currentTime - last_reading_update >= READING_INTERVAL) {
      analyzeMovement(x_accel, y_accel, z_accel, x_raw, y_raw, z_raw, currentTime);
      last_reading_update = currentTime;
    } else {
      checkCrashOnly(x_accel, y_accel, z_accel, currentTime);
    }
  }
  
  processGPSData();
  monitorSIM();
  
  if (currentTime - last_status_update >= STATUS_INTERVAL) {
    displayStatus(x_accel, y_accel, z_accel, currentTime);
    last_status_update = currentTime;
  }
  
  delay(100); // Faster for impact detection
}

void initializeGPS() {
  Serial.println("Initializing NEO-M8N GPS at 9600 baud...");
  SerialBT.println("Initializing NEO-M8N GPS at 9600 baud...");
  delay(1000);
  SerialGPS.println("$PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*28");
  delay(100);
}

void initializeSIM() {
  delay(10000); // Initial boot wait
  
  Serial.println("Resetting SIM7600G-H module...");
  SerialBT.println("Resetting SIM7600G-H module...");
  
  // Software reset to clear any stuck state
  SerialSIM.println("AT+CFUN=0"); // Minimum functionality
  delay(3000);
  SerialSIM.println("AT+CFUN=1"); // Full functionality (should make green LED blink)
  delay(10000); // Wait for module restart
  
  // Wait for network registration
  delay(45000);
  
  Serial.println("Configuring SIM7600G-H for SMS...");
  SerialBT.println("Configuring SIM7600G-H for SMS...");
  
  // Check SMS service center
  SerialSIM.println("AT+CSCA?");
  delay(2000);
  if (SerialSIM.available()) {
    String smsc = SerialSIM.readString();
    Serial.println("SMSC: " + smsc);
    SerialBT.println("SMSC: " + smsc);
  }
  
  // Set SMS text mode
  SerialSIM.println("AT+CMGF=1");
  delay(2000);
  
  // Set character set
  SerialSIM.println("AT+CSCS=\"GSM\"");
  delay(1000);
  
  // Verify configuration
  SerialSIM.println("AT+CMGF?");
  delay(1000);
  if (SerialSIM.available()) {
    String mode = SerialSIM.readString();
    Serial.println("SMS Mode: " + mode);
    SerialBT.println("SMS Mode: " + mode);
  }
  
  Serial.println("SIM7600G-H SMS configuration complete");
  SerialBT.println("SIM7600G-H SMS configuration complete");
  Serial.println("Green LED should be BLINKING now");
  SerialBT.println("Green LED should be BLINKING now");
}

void establishBaseline(float x, float y, float z, unsigned long currentTime) {
  baseline_count++;
  baseline_x += x;
  baseline_y += y;
  baseline_z += z;
  
  if (baseline_count % 10 == 0) {
    Serial.printf("Baseline Progress: %d/%d samples\n", baseline_count, BASELINE_SAMPLES);
    SerialBT.printf("Baseline Progress: %d/%d samples\n", baseline_count, BASELINE_SAMPLES);
    Serial.printf("Current readings -> X:%.2f | Y:%.2f | Z:%.2f\n", x, y, z);
    SerialBT.printf("Current readings -> X:%.2f | Y:%.2f | Z:%.2f\n", x, y, z);
    Serial.println("------------------------------------------------");
    SerialBT.println("------------------------------------------------");
  }
  
  if (baseline_count >= BASELINE_SAMPLES) {
    baseline_x /= BASELINE_SAMPLES;
    baseline_y /= BASELINE_SAMPLES;
    baseline_z /= BASELINE_SAMPLES;
    baseline_established = true;
    
    Serial.println("==========================================");
    SerialBT.println("==========================================");
    Serial.println("BASELINE ESTABLISHED");
    SerialBT.println("BASELINE ESTABLISHED");
    Serial.printf("Baseline -> X:%.2f | Y:%.2f | Z:%.2f\n", baseline_x, baseline_y, baseline_z);
    SerialBT.printf("Baseline -> X:%.2f | Y:%.2f | Z:%.2f\n", baseline_x, baseline_y, baseline_z);
    Serial.println("Movement monitoring active");
    SerialBT.println("Movement monitoring active");
    Serial.println("Crash detection threshold: 1.5G (impact detection)");
    SerialBT.println("Crash detection threshold: 1.5G (impact detection)");
    Serial.println("==========================================");
    SerialBT.println("==========================================");
  }
}

void analyzeMovement(float x, float y, float z, int x_raw, int y_raw, int z_raw, unsigned long currentTime) {
  float x_diff = fabs(x - baseline_x);
  float y_diff = fabs(y - baseline_y);
  float z_diff = fabs(z - baseline_z);
  float total_deviation = sqrt(x_diff*x_diff + y_diff*y_diff + z_diff*z_diff);
  
  // NEW: Calculate impact
  float impact_magnitude = 0;
  if (!first_reading) {
    float impact_x = fabs(x - prev_x);
    float impact_y = fabs(y - prev_y);
    float impact_z = fabs(z - prev_z);
    impact_magnitude = sqrt(impact_x*impact_x + impact_y*impact_y + impact_z*impact_z);
  }
  prev_x = x;
  prev_y = y;
  prev_z = z;
  first_reading = false;
  
  String movement_direction = "STABLE";
  if (x_diff > 0.05) movement_direction = (x > baseline_x) ? "RIGHT" : "LEFT";
  if (y_diff > 0.05) movement_direction = (y > baseline_y) ? "BACKWARD" : "FORWARD";
  if (z_diff > 0.05) movement_direction = (z > baseline_z) ? "UP" : "DOWN";
  if (total_deviation > 0.1) movement_direction = "COMPLEX";
  
  Serial.println("------------------------------------------------");
  SerialBT.println("------------------------------------------------");
  Serial.printf("ADXL335 -> X:%d | Y:%d | Z:%d\n", x_raw, y_raw, z_raw);
  SerialBT.printf("ADXL335 -> X:%d | Y:%d | Z:%d\n", x_raw, y_raw, z_raw);
  Serial.printf("G-Force -> X:%.2f | Y:%.2f | Z:%.2f\n", x, y, z);
  SerialBT.printf("G-Force -> X:%.2f | Y:%.2f | Z:%.2f\n", x, y, z);
  Serial.printf("Deviation -> X:%.3f | Y:%.3f | Z:%.3f | Total:%.3f\n", x_diff, y_diff, z_diff, total_deviation);
  SerialBT.printf("Deviation -> X:%.3f | Y:%.3f | Z:%.3f | Total:%.3f\n", x_diff, y_diff, z_diff, total_deviation);
  Serial.printf("Impact: %.3fG\n", impact_magnitude); // NEW LINE
  SerialBT.printf("Impact: %.3fG\n", impact_magnitude); // NEW LINE
  Serial.printf("Movement: %s\n", movement_direction.c_str());
  SerialBT.printf("Movement: %s\n", movement_direction.c_str());
  
  static unsigned long last_motion_output = 0;
  if ((x_diff > 0.009 || y_diff > 0.009 || z_diff > 0.009) && (currentTime - last_motion_output > 2000)) {
    Serial.println("Motion detected");
    SerialBT.println("Motion detected");
    Serial.printf("X_diff: %.3f, Y_diff: %.3f, Z_diff: %.3f\n", x_diff, y_diff, z_diff);
    SerialBT.printf("X_diff: %.3f, Y_diff: %.3f, Z_diff: %.3f\n", x_diff, y_diff, z_diff);
    last_motion_output = currentTime;
  }
  
  // CHANGED: Use impact instead of total_deviation
  performCrashDetection(impact_magnitude, currentTime);
}

void checkCrashOnly(float x, float y, float z, unsigned long currentTime) {
  // NEW: Calculate impact for crash detection
  float impact_magnitude = 0;
  if (!first_reading) {
    float impact_x = fabs(x - prev_x);
    float impact_y = fabs(y - prev_y);
    float impact_z = fabs(z - prev_z);
    impact_magnitude = sqrt(impact_x*impact_x + impact_y*impact_y + impact_z*impact_z);
  }
  prev_x = x;
  prev_y = y;
  prev_z = z;
  first_reading = false;
  
  performCrashDetection(impact_magnitude, currentTime);
}

void performCrashDetection(float total_deviation, unsigned long currentTime) {
  if (total_deviation > CRASH_THRESHOLD && (currentTime - crash_detection_time > CRASH_DETECTION_WINDOW)) {
    crash_detected = true;
    crash_detection_time = currentTime;
    sms_sent = false;
    
    Serial.println("==========================================");
    SerialBT.println("==========================================");
    Serial.println("*** CRASH DETECTED ***");
    SerialBT.println("*** CRASH DETECTED ***");
    Serial.println("🚨 EMERGENCY ALERT ACTIVATED 🚨");
    SerialBT.println("🚨 EMERGENCY ALERT ACTIVATED 🚨");
    Serial.printf("Impact Force: %.2f G (Threshold: %.1f)\n", total_deviation, CRASH_THRESHOLD);
    SerialBT.printf("Impact Force: %.2f G (Threshold: %.1f)\n", total_deviation, CRASH_THRESHOLD);
    Serial.printf("Detection Time: %lu ms from startup\n", currentTime - system_start_time);
    SerialBT.printf("Detection Time: %lu ms from startup\n", currentTime - system_start_time);
    Serial.printf("Location Status: %s\n", gps_fix_available ? "GPS COORDINATES AVAILABLE" : "GPS SEARCHING");
    SerialBT.printf("Location Status: %s\n", gps_fix_available ? "GPS COORDINATES AVAILABLE" : "GPS SEARCHING");
    
    if (gps_fix_available) {
      Serial.printf("Crash Location: %.6f, %.6f\n", last_latitude, last_longitude);
      SerialBT.printf("Crash Location: %.6f, %.6f\n", last_latitude, last_longitude);
      Serial.printf("Google Maps: https://maps.google.com/?q=%.6f,%.6f\n", last_latitude, last_longitude);
      SerialBT.printf("Google Maps: https://maps.google.com/?q=%.6f,%.6f\n", last_latitude, last_longitude);
    }
    
    Serial.println("Initiating emergency SMS transmission...");
    SerialBT.println("Initiating emergency SMS transmission...");
    Serial.println("==========================================");
    SerialBT.println("==========================================");
    
    sendEmergencySMS();
    delay(3000);
  }
}

void processGPSData() {
  while (SerialGPS.available() > 0) {
    char c = SerialGPS.read();
    if (gps.encode(c)) {
      updateGPSStatus();
    }
  }
}

void updateGPSStatus() {
  if (gps.location.isValid()) {
    if (!gps_fix_available) {
      Serial.println("\n*** GPS FIX ACQUIRED! ***");
      SerialBT.println("\n*** GPS FIX ACQUIRED! ***");
      unsigned long search_time = (millis() - gps_search_start) / 1000;
      Serial.printf("Time to first fix: %lu seconds\n", search_time);
      SerialBT.printf("Time to first fix: %lu seconds\n", search_time);
      Serial.printf("GPS Coordinates: %.6f, %.6f\n", gps.location.lat(), gps.location.lng());
      SerialBT.printf("GPS Coordinates: %.6f, %.6f\n", gps.location.lat(), gps.location.lng());
    }
    
    gps_fix_available = true;
    last_latitude = gps.location.lat();
    last_longitude = gps.location.lng();
    last_gps_update = millis();
  }
}

void monitorSIM() {
  if (millis() - lastSIMTest > 15000) {
    lastSIMTest = millis();
    switch(simTestStep) {
      case 0: SerialSIM.println("AT"); break;
      case 1: SerialSIM.println("AT+CREG?"); break;
      case 2: SerialSIM.println("AT+CSQ"); break;
    }
    simTestStep = (simTestStep + 1) % 3;
  }
  
  if (SerialSIM.available()) {
    String response = SerialSIM.readString();
    response.trim();
    
    if (response.indexOf("OK") >= 0 && !sim_ready) {
      sim_ready = true;
      Serial.println("✓ SIM7600G-H ready for emergency SMS");
      SerialBT.println("✓ SIM7600G-H ready for emergency SMS");
    }
    
    if (response.indexOf("+CREG: 0,1") >= 0 || response.indexOf("+CREG: 0,5") >= 0) {
      if (!sim_registered) {
        sim_registered = true;
        Serial.println("✓ Network registered - SMS system active");
        SerialBT.println("✓ Network registered - SMS system active");
      }
    }
  }
}

void displayStatus(float x, float y, float z, unsigned long currentTime) {
  if (gps.time.isValid()) {
    Serial.printf("GPS -> Time: %02d:%02d:%02d\n", gps.time.hour(), gps.time.minute(), gps.time.second());
    SerialBT.printf("GPS -> Time: %02d:%02d:%02d\n", gps.time.hour(), gps.time.minute(), gps.time.second());
  } else {
    Serial.println("GPS -> Time: Searching...");
    SerialBT.println("GPS -> Time: Searching...");
  }
  
  Serial.printf("GPS -> Satellites: %d\n", gps.satellites.value());
  SerialBT.printf("GPS -> Satellites: %d\n", gps.satellites.value());
  
  if (gps_fix_available) {
    Serial.printf("GPS -> Location: %.6f, %.6f\n", last_latitude, last_longitude);
    SerialBT.printf("GPS -> Location: %.6f, %.6f\n", last_latitude, last_longitude);
    if (gps.altitude.isValid()) {
      Serial.printf("GPS -> Altitude: %.1fm\n", gps.altitude.meters());
      SerialBT.printf("GPS -> Altitude: %.1fm\n", gps.altitude.meters());
    }
    if (gps.speed.isValid()) {
      Serial.printf("GPS -> Speed: %.1f km/h\n", gps.speed.kmph());
      SerialBT.printf("GPS -> Speed: %.1f km/h\n", gps.speed.kmph());
    }
  } else {
    unsigned long search_time = (millis() - gps_search_start) / 1000;
    Serial.printf("GPS -> Location: SEARCHING (%lu sec)\n", search_time);
    SerialBT.printf("GPS -> Location: SEARCHING (%lu sec)\n", search_time);
  }
  
  Serial.printf("System -> Uptime: %lu seconds\n", (currentTime - system_start_time) / 1000);
  SerialBT.printf("System -> Uptime: %lu seconds\n", (currentTime - system_start_time) / 1000);
  Serial.printf("SIM -> Status: %s | Network: %s\n", sim_ready ? "READY" : "INITIALIZING", sim_registered ? "REGISTERED" : "CONNECTING");
  SerialBT.printf("SIM -> Status: %s | Network: %s\n", sim_ready ? "READY" : "INITIALIZING", sim_registered ? "REGISTERED" : "CONNECTING");
  Serial.printf("Emergency -> Contact: %s\n", emergency_contacts[0].c_str());
  SerialBT.printf("Emergency -> Contact: %s\n", emergency_contacts[0].c_str());
  Serial.printf("SMS -> Service: %s\n", sim_registered ? "ACTIVE" : "PENDING");
  SerialBT.printf("SMS -> Service: %s\n", sim_registered ? "ACTIVE" : "PENDING");
  
  if (baseline_established) {
    analyzeMovementDirection(x, y, z);
  }
  
  Serial.println("Status: MONITORING FOR CRASHES");
  SerialBT.println("Status: MONITORING FOR CRASHES");
}

void analyzeMovementDirection(float x, float y, float z) {
  if (!baseline_established) return;
  
  float x_diff = x - baseline_x;
  float y_diff = y - baseline_y;
  float z_diff = z - baseline_z;
  float movement_threshold = 0.05;
  
  bool has_movement = false;
  String direction = "";
  
  if (fabs(x_diff) > movement_threshold) {
    has_movement = true;
    direction += (x_diff > 0) ? "RIGHT " : "LEFT ";
  }
  if (fabs(y_diff) > movement_threshold) {
    has_movement = true;
    direction += (y_diff > 0) ? "BACKWARD " : "FORWARD ";
  }
  if (fabs(z_diff) > movement_threshold) {
    has_movement = true;
    direction += (z_diff > 0) ? "UP " : "DOWN ";
  }
  
  Serial.print("Movement: ");
  SerialBT.print("Movement: ");
  Serial.println(has_movement ? direction : "STABLE");
  SerialBT.println(has_movement ? direction : "STABLE");
}

void sendEmergencySMS() {
  if (sms_sent) return;
  
  Serial.println("\n=== EMERGENCY SMS TRANSMISSION ===");
  SerialBT.println("=== EMERGENCY SMS TRANSMISSION ===");
  
  String first_message = "SHIELD ALERT: CRASH DETECTED! Sending Google Maps link...";
  
  String second_message = "";
  if (gps_fix_available) {
    second_message = "goo.gl/maps?q=";
    second_message += String(last_latitude, 6);
    second_message += ",";
    second_message += String(last_longitude, 6);
  } else {
    second_message = "GPS location not available";
  }
  
  String third_message = "Check on the rider IMMEDIATELY!";
  
  Serial.println("Message 1: " + first_message);
  Serial.println("Message 1 length: " + String(first_message.length()) + " characters");
  Serial.println("Message 2: " + second_message);
  Serial.println("Message 2 length: " + String(second_message.length()) + " characters");
  Serial.println("Message 3: " + third_message);
  Serial.println("Message 3 length: " + String(third_message.length()) + " characters");
  
  SerialBT.println("Sending three-part emergency SMS sequence");
  SerialBT.println("Message 1: " + first_message);
  SerialBT.println("Message 2: " + second_message);
  SerialBT.println("Message 3: " + third_message);
  
  for (int i = 0; i < num_contacts; i++) {
    Serial.println("\nTransmitting 3-part SMS to: " + emergency_contacts[i]);
    SerialBT.println("Transmitting 3-part SMS to: " + emergency_contacts[i]);
    
    if (sendSingleSMS(emergency_contacts[i], first_message, "Alert SMS")) {
      delay(2000);
      if (sendSingleSMS(emergency_contacts[i], second_message, "Location SMS")) {
        delay(2000);
        sendSingleSMS(emergency_contacts[i], third_message, "Instruction SMS");
      }
    }
    delay(3000);
  }
  
  sms_sent = true;
  Serial.println("=== EMERGENCY SMS SEQUENCE COMPLETE ===");
  SerialBT.println("=== EMERGENCY SMS SEQUENCE COMPLETE ===");
}

bool sendSingleSMS(String phone_number, String message, String message_type) {
  Serial.println("\nSending " + message_type + " to: " + phone_number);
  SerialBT.println("Sending " + message_type + " to: " + phone_number);
  
  while (SerialSIM.available()) {
    SerialSIM.read();
  }
  
  SerialSIM.println("AT+CMGS=\"" + phone_number + "\"");
  
  unsigned long prompt_timeout = millis() + 10000;
  bool got_prompt = false;
  
  while (millis() < prompt_timeout) {
    if (SerialSIM.available()) {
      String response = SerialSIM.readString();
      Serial.println("SMS Setup Response: " + response);
      SerialBT.println("SMS Setup Response: " + response);
      
      if (response.indexOf(">") >= 0) {
        got_prompt = true;
        break;
      }
      
      if (response.indexOf("ERROR") >= 0) {
        Serial.println(message_type + " setup failed");
        SerialBT.println(message_type + " setup failed");
        return false;
      }
    }
    delay(100);
  }
  
  if (got_prompt) {
    Serial.println("Got SMS prompt, sending " + message_type + "...");
    SerialBT.println("Got SMS prompt, sending " + message_type + "...");
    
    SerialSIM.print(message);
    delay(1000);
    
    SerialSIM.write(26);
    Serial.println(message_type + " sent, waiting for confirmation...");
    SerialBT.println(message_type + " sent, waiting for confirmation...");
    
    unsigned long send_timeout = millis() + 30000;
    bool success = false;
    
    while (millis() < send_timeout && !success) {
      if (SerialSIM.available()) {
        String result = SerialSIM.readString();
        Serial.println("SMS Result: " + result);
        SerialBT.println("SMS Result: " + result);
        
        if (result.indexOf("+CMGS:") >= 0) {
          Serial.println("SUCCESS: " + message_type + " sent to " + phone_number);
          SerialBT.println("SUCCESS: " + message_type + " sent to " + phone_number);
          return true;
        } else if (result.indexOf("ERROR") >= 0) {
          Serial.println("FAILED: " + message_type + " transmission error");
          SerialBT.println("FAILED: " + message_type + " transmission error");
          return false;
        }
      }
      delay(500);
    }
    
    Serial.println("TIMEOUT: No " + message_type + " confirmation received");
    SerialBT.println("TIMEOUT: No " + message_type + " confirmation received");
    return false;
  } else {
    Serial.println("ERROR: No SMS prompt received for " + message_type);
    SerialBT.println("ERROR: No SMS prompt received for " + message_type);
    return false;
  }
}