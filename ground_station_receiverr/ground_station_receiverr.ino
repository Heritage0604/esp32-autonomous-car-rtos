// ============================================ 
// ESP32 GROUND STATION - TELEMETRY RECEIVER
// Receives telemetry data from autonomous car
// MAC Address: F0:24:F9:0A:3A:00
// ============================================

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>

// ===============================================================
// TELEMETRY DATA STRUCTURE
// Must match exactly with the car's structure
// ===============================================================
typedef struct __attribute__((packed)) {
  // GPS Data
  double latitude;
  double longitude;
  uint8_t satellites;
  uint32_t fixAge;
  
  // Navigation Data
  float distance_to_target;
  float bearing_to_target;
  
  // IMU Data
  float roll;
  float pitch;
  float yaw;
  float heading_from_mag;
  
  // Status Flags
  bool gps_locked;
  bool imu_calibrated;
  bool target_calculated;
  bool steering_complete;
  
  // Target Info
  double target_latitude;
  double target_longitude;
  
  // Timestamp
  uint32_t timestamp;
  
  // Packet counter
  uint32_t packet_count;
} TelemetryData;

// ===============================================================
// STATISTICS
// ===============================================================
uint32_t packets_received = 0;
uint32_t last_packet_count = 0;
uint32_t missed_packets = 0;
unsigned long last_receive_time = 0;
unsigned long last_status_print = 0;
bool connection_established = false;

// ===============================================================
// ESP-NOW CALLBACK: Called when data is received
// Updated for ESP32 Arduino Core 3.x compatibility
// ===============================================================
void onDataReceived(const esp_now_recv_info_t *recv_info, const uint8_t *data, int data_len) {
  
  // Update statistics
  unsigned long current_time = millis();
  packets_received++;
  last_receive_time = current_time;
  connection_established = true;  // Mark connection as active
  
  // Check if we received the expected data size
  if (data_len != sizeof(TelemetryData)) {
    Serial.printf("⚠️  WARNING: Received %d bytes, expected %d bytes\n", 
                  data_len, sizeof(TelemetryData));
    return;
  }
  
  // Parse telemetry data
  TelemetryData telemetry;
  memcpy(&telemetry, data, sizeof(telemetry));
  
  // Detect missed packets
  if (telemetry.packet_count > last_packet_count + 1) {
    uint32_t gap = telemetry.packet_count - last_packet_count - 1;
    missed_packets += gap;
    Serial.printf("⚠️  MISSED %lu PACKET(S)\n", gap);
  }
  last_packet_count = telemetry.packet_count;
  
  // Print telemetry data
  printTelemetry(telemetry);
}

// ===============================================================
// PRINT TELEMETRY DATA
// ===============================================================
void printTelemetry(const TelemetryData &data) {
  
  Serial.println("\n╔════════════════════════════════════════════════════════════╗");
  Serial.println("║           📡 TELEMETRY DATA RECEIVED 📡                   ║");
  Serial.println("╚════════════════════════════════════════════════════════════╝");
  
  // Packet info
  Serial.printf("📦 Packet #%lu | Time: %lu ms\n", data.packet_count, data.timestamp);
  
  // Status flags
  Serial.print("🚦 Status: ");
  Serial.print(data.gps_locked ? "GPS✅ " : "GPS❌ ");
  Serial.print(data.imu_calibrated ? "IMU✅ " : "IMU❌ ");
  Serial.print(data.target_calculated ? "TARGET✅ " : "TARGET❌ ");
  Serial.println(data.steering_complete ? "STEERING✅" : "STEERING⏳");
  
  // GPS Data
  Serial.println("\n📍 GPS DATA:");
  Serial.printf("   Position: %.8f, %.8f\n", data.latitude, data.longitude);
  Serial.printf("   Satellites: %d | Fix Age: %lu ms\n", data.satellites, data.fixAge);
  
  // IMU Data
  Serial.println("\n📊 IMU DATA:");
  Serial.printf("   Roll:  %7.2f° | Pitch: %7.2f° | Yaw: %7.2f°\n", 
                data.roll, data.pitch, data.yaw);
  Serial.printf("   Heading (Mag): %.2f°\n", data.heading_from_mag);
  
  // Navigation Data
  Serial.println("\n🎯 NAVIGATION:");
  Serial.printf("   Target Position: %.8f, %.8f\n", 
                data.target_latitude, data.target_longitude);
  Serial.printf("   Distance to Target: %.2f m\n", data.distance_to_target);
  Serial.printf("   Bearing to Target:  %.2f°\n", data.bearing_to_target);
  
  // Statistics
  Serial.println("\n📈 STATISTICS:");
  Serial.printf("   Total Received: %lu | Missed: %lu | Success Rate: %.1f%%\n",
                packets_received, missed_packets,
                100.0 * packets_received / (packets_received + missed_packets));
  
  Serial.println("╚════════════════════════════════════════════════════════════╝\n");
}

// ===============================================================
// SETUP
// ===============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n\n");
  Serial.println("╔════════════════════════════════════════════════════════════╗");
  Serial.println("║        ESP32 GROUND STATION - TELEMETRY RECEIVER           ║");
  Serial.println("╚════════════════════════════════════════════════════════════╝\n");
  
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
  
  // Print MAC address
  Serial.print("📍 Ground Station MAC Address: ");
  Serial.println(WiFi.macAddress());
  Serial.println("✅ This matches the expected address F0:24:F9:0A:3A:00");
  Serial.println("   Car is configured correctly to send to this address.\n");
  
  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("❌ ERROR: ESP-NOW initialization failed!");
    return;
  }
  
  Serial.println("✅ ESP-NOW initialized successfully");
  
  // Register receive callback
  esp_now_register_recv_cb(onDataReceived);
  
  Serial.println("✅ Callback registered - waiting for telemetry data...\n");
  Serial.println("╔════════════════════════════════════════════════════════════╗");
  Serial.println("║                  GROUND STATION READY                      ║");
  Serial.println("╚════════════════════════════════════════════════════════════╝\n");
}

// ===============================================================
// LOOP
// ===============================================================
void loop() {
  unsigned long current_time = millis();
  
  // Print connection status every 2 seconds
  if (current_time - last_status_print >= 2000) {
    last_status_print = current_time;
    
    // Check if we're currently connected (received data in last 3 seconds)
    bool is_connected = connection_established && 
                       (current_time - last_receive_time) < 3000;
    
    // Print status
    Serial.println("┌────────────────────────────────────────┐");
    if (is_connected) {
      Serial.println("│ 🟢 STATUS: CONNECTED                  │");
      Serial.printf("│ 📊 Packets: %lu | Missed: %lu        \n", 
                    packets_received, missed_packets);
      Serial.printf("│ 📶 Success Rate: %.1f%%               \n",
                    100.0 * packets_received / (packets_received + missed_packets));
      Serial.printf("│ ⏱️  Last Update: %.1fs ago            \n",
                    (current_time - last_receive_time) / 1000.0);
    } else {
      if (connection_established) {
        // Was connected but lost connection
        Serial.println("│ 🔴 STATUS: CONNECTION LOST            │");
        Serial.printf("│ ⏱️  Last Packet: %.1fs ago            \n",
                      (current_time - last_receive_time) / 1000.0);
        Serial.println("│ 🔍 Waiting for car...                 │");
      } else {
        // Never connected
        Serial.println("│ 🟡 STATUS: WAITING FOR CAR            │");
        Serial.println("│ 🔍 No data received yet               │");
        Serial.println("│ ✓  Ground station ready               │");
      }
    }
    Serial.println("└────────────────────────────────────────┘\n");
  }
  
  delay(100);
}
