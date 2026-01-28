// ============================================ 
// ESP32 ROBOTIC CAR - GY-87 10DOF VERSION
// WITH ESP-NOW TELEMETRY TRANSMISSION
// 90° bearing (East) + 20m distance
// Waits for GPS lock, then controls movement
// ============================================

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <esp_now.h>
#include <WiFi.h>

// ===============================================================
// ESP-NOW CONFIGURATION
// ===============================================================
// Ground station MAC address
uint8_t groundStationMAC[] = {0xF0, 0x24, 0xF9, 0x0A, 0x3A, 0x00};

// Telemetry data structure (keep it under 250 bytes for ESP-NOW)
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
  
  // Packet counter for debugging
  uint32_t packet_count;
} TelemetryData;

// ===============================================================
// PIN DEFINITIONS
// ===============================================================
#define FLASHLIGHT_PIN 2

// ===============================================================
// SENSOR DATA STRUCT
// ===============================================================
typedef struct {
  double latitude;
  double longitude;
  int satellites;
  unsigned long fixAge;
  double distance_to_target;
  double bearing_to_target;
  float roll;
  float pitch;
  float yaw;
  float magX;
  float magY;
  float magZ;
  float heading_from_mag;
  unsigned long timestamp;
} SensorData;

// ===============================================================
// QUEUE & SEMAPHORE HANDLES
// ===============================================================
QueueHandle_t sensorDataQueue = NULL;
QueueHandle_t controlQueue = NULL;
QueueHandle_t steeringCompleteQueue = NULL;
SemaphoreHandle_t sensorDataMutex = NULL;
SemaphoreHandle_t motorMutex = NULL;

// ===============================================================
// TASK HANDLES
// ===============================================================
TaskHandle_t gpsTaskHandle = NULL;
TaskHandle_t imuTaskHandle = NULL;
TaskHandle_t navigationTaskHandle = NULL;
TaskHandle_t loggingTaskHandle = NULL;
TaskHandle_t controlTaskHandle = NULL;
TaskHandle_t driveTaskHandle = NULL;
TaskHandle_t flashlightTaskHandle = NULL;
TaskHandle_t telemetryTaskHandle = NULL;  // NEW: Telemetry task

// ===============================================================
// TIMING CONSTANTS
// ===============================================================
#define GPS_UPDATE_INTERVAL_MS 500
#define IMU_UPDATE_INTERVAL_MS 300
#define NAV_UPDATE_INTERVAL_MS 500
#define CONTROL_TIMEOUT_MS 200
#define STEERING_TIMEOUT_MS 1500
#define TELEMETRY_UPDATE_INTERVAL_MS 250  // NEW: Send telemetry 4 times per second

// ===============================================================
// SYSTEM STATE VARIABLES (PROTECTED BY MUTEX)
// ===============================================================
static double sensor_latitude = 0.0;
static double sensor_longitude = 0.0;
static int sensor_satellites = 0;
static unsigned long sensor_fixAge = 0;
static float sensor_roll = 0.0f;
static float sensor_pitch = 0.0f;
static float sensor_yaw = 0.0f;
static float sensor_heading_from_mag = 0.0f;

// ===============================================================
// GPS STATUS
// ===============================================================
static bool gps_locked = false;
static bool imu_calibrated = false;
static bool target_calculated = false;
static double target_latitude = 0.0;
static double target_longitude = 0.0;
static float initial_heading = 0.0f;
static float degree_heading = 90.0f;
static bool steering_complete_status = false;

// compass angle
extern float heading;

// ===============================================================
// ESP-NOW VARIABLES
// ===============================================================
static uint32_t telemetry_packet_count = 0;
static uint32_t telemetry_success_count = 0;
static uint32_t telemetry_fail_count = 0;

// ===============================================================
// FLASHLIGHT STATE
// ===============================================================
static bool flashlight_state = false;
static unsigned long flashlight_last_toggle = 0;

// ===============================================================
// EXTERNAL FUNCTION PROTOTYPES
// ===============================================================
// GPS functions (from GPS.ino)
void setupGPS(void);
void updateGPS(void);
double getLatitude(void);
double getLongitude(void);
int getSatelliteCount(void);
unsigned long getFixAge(void);

// IMU functions (from IMU.ino)
void setupMPU6050(void);
void updateMPU6050(void);
float getRoll(void);
float getPitch(void);
float getYaw(void);
bool isCalibrationComplete(void);

// Magnetometer functions (HMC5883L on GY-87)
void setupQMC5883L(void);
void updateHMC5883L(void);
float calculateHeading(float magX, float magY, float magZ);

// Motor functions (from Motors.ino)
void setupMotors(void);
void moveForward(int speed);
void moveBackward(int speed);
void turnLeft(void);
void turnRight(void);
void stopMotors(void);

// Navigation functions
double calculateDistance(double lat1, double lon1, double lat2, double lon2);
double calculateBearing(double lat1, double lon1, double lat2, double lon2);
void calculateTargetCoordinates(double currentLat, double currentLng, double distance, 
                               double bearing, double *oTargetLat, double *oTargetLng);

// ===============================================================
// ESP-NOW CALLBACK: Called when data is sent
// Updated for ESP32 Arduino Core 3.x compatibility
// ===============================================================
void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    telemetry_success_count++;
  } else {
    telemetry_fail_count++;
    Serial.println("[ESPNOW] Transmission failed!");
  }
}

// ===============================================================
// ESP-NOW SETUP
// ===============================================================
void setupESPNow() {
  Serial.println("[ESPNOW] Initializing...");
  
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
  
  // Print MAC address for reference
  Serial.print("[ESPNOW] Car MAC Address: ");
  Serial.println(WiFi.macAddress());
  
  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESPNOW] ERROR: Init failed!");
    return;
  }
  
  Serial.println("[ESPNOW] ✓ Initialized successfully");
  
  // Register send callback
  esp_now_register_send_cb(onDataSent);
  
  // Register ground station peer
  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, groundStationMAC, 6);
  peerInfo.channel = 0;  // Use current channel
  peerInfo.encrypt = false;
  
  // Add peer
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[ESPNOW] ERROR: Failed to add peer!");
    return;
  }
  
  Serial.println("[ESPNOW] ✓ Ground station peer added");
  Serial.printf("[ESPNOW] Ground Station MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                groundStationMAC[0], groundStationMAC[1], groundStationMAC[2],
                groundStationMAC[3], groundStationMAC[4], groundStationMAC[5]);
}

// ===============================================================
// TASK: TELEMETRY TASK
// Sends telemetry data via ESP-NOW every 250ms
// ===============================================================
void telemetryTask(void *pvParameters) {
  Serial.println("[Telemetry Task] Started");
  TelemetryData telemetry;
  
  while (1) {
    // Gather telemetry data
    if (xSemaphoreTake(sensorDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      
      // GPS Data
      telemetry.latitude = sensor_latitude;
      telemetry.longitude = sensor_longitude;
      telemetry.satellites = (uint8_t)sensor_satellites;
      telemetry.fixAge = (uint32_t)sensor_fixAge;
      
      // IMU Data
      telemetry.roll = sensor_roll;
      telemetry.pitch = sensor_pitch;
      telemetry.yaw = sensor_yaw;
      telemetry.heading_from_mag = sensor_heading_from_mag;
      
      // Status flags
      telemetry.gps_locked = gps_locked;
      telemetry.imu_calibrated = imu_calibrated;
      telemetry.target_calculated = target_calculated;
      telemetry.steering_complete = steering_complete_status;
      
      // Target data
      telemetry.target_latitude = target_latitude;
      telemetry.target_longitude = target_longitude;
      
      // Calculate navigation data
      if (target_calculated && gps_locked) {
        telemetry.distance_to_target = calculateDistance(
          sensor_latitude, sensor_longitude, 
          target_latitude, target_longitude
        );
        telemetry.bearing_to_target = calculateBearing(
          sensor_latitude, sensor_longitude,
          target_latitude, target_longitude
        );
      } else {
        telemetry.distance_to_target = 0.0f;
        telemetry.bearing_to_target = 0.0f;
      }
      
      xSemaphoreGive(sensorDataMutex);
    }
    
    // Add timestamp and packet counter
    telemetry.timestamp = millis();
    telemetry.packet_count = telemetry_packet_count++;
    
    // Send via ESP-NOW
    esp_err_t result = esp_now_send(groundStationMAC, 
                                     (uint8_t *)&telemetry, 
                                     sizeof(telemetry));
    
    if (result != ESP_OK) {
      Serial.printf("[ESPNOW] Send error: %d\n", result);
    }
    
    // Print stats every 20 packets (5 seconds)
    if (telemetry.packet_count % 20 == 0) {
      Serial.printf("[ESPNOW] Stats - Sent: %lu | Success: %lu | Failed: %lu\n",
                    telemetry_packet_count, telemetry_success_count, telemetry_fail_count);
    }
    
    vTaskDelay(pdMS_TO_TICKS(TELEMETRY_UPDATE_INTERVAL_MS));
  }
}

// ===============================================================
// TASK 1: GPS TASK
// Updates GPS data every 500ms
// ===============================================================
void gpsTask(void *pvParameters) {
  Serial.println("[GPS Task] Started - Waiting for satellite lock...");
  
  while (1) {
    updateGPS();
    
    if (xSemaphoreTake(sensorDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      
      sensor_latitude = getLatitude();
      sensor_longitude = getLongitude();
      sensor_satellites = getSatelliteCount();
      sensor_fixAge = getFixAge();
      
      if (!gps_locked && 
          sensor_latitude != 0.0 && 
          sensor_longitude != 0.0 && 
          sensor_satellites >= 3) {
        
        gps_locked = true;
        Serial.println("\n");
        Serial.println("╔════════════════════════════════════════╗");
        Serial.println("║    ✅ GPS LOCKED AND READY ✅          ║");
        Serial.println("╚════════════════════════════════════════╝");
        Serial.printf("📍 Starting Position: %.8f, %.8f\n", sensor_latitude, sensor_longitude);
        Serial.printf("🛰️  Satellites: %d\n", sensor_satellites);
        Serial.println("🚀 All systems ready - Movement will begin\n");
      }
      
      xSemaphoreGive(sensorDataMutex);
    }
    
    vTaskDelay(pdMS_TO_TICKS(GPS_UPDATE_INTERVAL_MS));
  }
}

// ===============================================================
// TASK 2: IMU TASK
// Updates IMU and Magnetometer data every 300ms
// ===============================================================
void imuTask(void *pvParameters) {
  Serial.println("[IMU Task] Started");
  
  while (1) {
    updateMPU6050();
    updateHMC5883L();
    
    if (!imu_calibrated && isCalibrationComplete()) {
      imu_calibrated = true;
      Serial.println("\n╔════════════════════════════════════════╗");
      Serial.println("║   ✅ IMU CALIBRATION COMPLETE ✅       ║");
      Serial.println("╚════════════════════════════════════════╝\n");
    }
    
    if (xSemaphoreTake(sensorDataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      
      sensor_roll = getRoll();
      sensor_pitch = getPitch();
      sensor_yaw = getYaw();
      sensor_heading_from_mag = heading;
      
      xSemaphoreGive(sensorDataMutex);
    }
    
    vTaskDelay(pdMS_TO_TICKS(IMU_UPDATE_INTERVAL_MS));
  }
}

// ===============================================================
// TASK 3: NAVIGATION TASK
// Calculates target (90° bearing, 20m distance)
// Sends data to queues
// WAITS FOR GPS LOCK BEFORE STARTING
// ===============================================================
void navigationTask(void *pvParameters) {
  Serial.println("[Navigation Task] Started - Waiting for GPS lock and IMU calibration");
  SensorData nav_data;
  
  while (1) {
    if (!gps_locked || !imu_calibrated) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    
    if (xSemaphoreTake(sensorDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      
      nav_data.latitude = sensor_latitude;
      nav_data.longitude = sensor_longitude;
      nav_data.satellites = sensor_satellites;
      nav_data.fixAge = sensor_fixAge;
      nav_data.roll = sensor_roll;
      nav_data.pitch = sensor_pitch;
      nav_data.yaw = sensor_yaw;
      nav_data.heading_from_mag = sensor_heading_from_mag;
      nav_data.timestamp = millis();
      
      xSemaphoreGive(sensorDataMutex);
    } else {
      vTaskDelay(pdMS_TO_TICKS(NAV_UPDATE_INTERVAL_MS));
      continue;
    }
    
    // Calculate target ONLY ONCE
    if (!target_calculated && nav_data.latitude != 0.0 && nav_data.longitude != 0.0) {
      initial_heading = nav_data.heading_from_mag;
      float target_bearing = initial_heading + degree_heading;
      
      while (target_bearing >= 360.0f) target_bearing -= 360.0f;
      while (target_bearing < 0.0f) target_bearing += 360.0f;
      
      calculateTargetCoordinates(nav_data.latitude, nav_data.longitude, 
                                 20.0, target_bearing, &target_latitude, &target_longitude);
      target_calculated = true;
      
      Serial.println("\n╔════════════════════════════════════════╗");
      Serial.println("║      🎯 TARGET CALCULATED 🎯           ║");
      Serial.println("║  (90° from initial heading)            ║");
      Serial.println("╚════════════════════════════════════════╝");
      Serial.printf("📍 Current Position:  %.8f, %.8f\n", nav_data.latitude, nav_data.longitude);
      Serial.printf("🧭 Initial Heading: %.2f°\n", initial_heading);
      Serial.printf("🎯 Target Bearing: %.2f°\n", target_bearing);
      Serial.printf("📍 Target Position:   %.8f, %.8f\n", target_latitude, target_longitude);
      Serial.println();
    }
    
    if (target_calculated) {
      nav_data.distance_to_target = calculateDistance(nav_data.latitude, nav_data.longitude, 
                                                       target_latitude, target_longitude);
      nav_data.bearing_to_target = calculateBearing(nav_data.latitude, nav_data.longitude, 
                                                     target_latitude, target_longitude);
    } else {
      nav_data.distance_to_target = 1e9;
      nav_data.bearing_to_target = 90.0;
    }
    
    xQueueSend(sensorDataQueue, &nav_data, pdMS_TO_TICKS(50));
    xQueueSend(controlQueue, &nav_data, pdMS_TO_TICKS(50));
    
    vTaskDelay(pdMS_TO_TICKS(NAV_UPDATE_INTERVAL_MS));
  }
}

// ===============================================================
// TASK 4: LOGGING TASK
// Prints sensor data to Serial
// ===============================================================
void loggingTask(void *pvParameters) {
  Serial.println("[Logging Task] Started");
  SensorData log_data;
  
  while (1) {
    if (xQueueReceive(sensorDataQueue, &log_data, pdMS_TO_TICKS(1000)) == pdTRUE) {
      
      Serial.println("\n╔════════════════════════════════════════╗");
      Serial.println("║         📊 SENSOR DATA LOG 📊          ║");
      Serial.println("╚════════════════════════════════════════╝");
      Serial.printf("📍 Latitude:  %.8f\n", log_data.latitude);
      Serial.printf("📍 Longitude: %.8f\n", log_data.longitude);
      Serial.printf("🛰️  Satellites: %d | Fix Age: %lu ms\n", log_data.satellites, log_data.fixAge);
      Serial.printf("📊 Roll: %.2f° | Pitch: %.2f° | Yaw: %.2f°\n", 
                    log_data.roll, log_data.pitch, log_data.yaw);
      Serial.printf("🧭 Mag Heading: %.2f°\n", log_data.heading_from_mag);
      Serial.printf("📏 Distance: %.2f m\n", log_data.distance_to_target);
      Serial.printf("🧭 Target Bearing: %.2f°\n", log_data.bearing_to_target);
      Serial.println("╚════════════════════════════════════════╝\n");
    }
    
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// ===============================================================
// TASK 5: CONTROL TASK
// Compares magnetometer heading with target bearing
// Steers robot to face target direction
// ===============================================================
void controlTask(void *pvParameters) {
  Serial.println("[Control Task] Started - Steering using magnetometer");

  SensorData ctrl_data;
  const float HEADING_TOLERANCE = 3.5f;

  bool steering_complete = false;
  bool initial_turn_done = false;

  while (1) {

    if (!gps_locked || !imu_calibrated) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    if (xQueueReceive(controlQueue, &ctrl_data, pdMS_TO_TICKS(500)) != pdTRUE) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    // Initial forced right turn
    if (!initial_turn_done) {
      Serial.println(">>> Initial 4s RIGHT turn");

      if (xSemaphoreTake(motorMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        turnRight();
        vTaskDelay(pdMS_TO_TICKS(4000));
        stopMotors();
        xSemaphoreGive(motorMutex);
      }

      initial_turn_done = true;
      vTaskDelay(pdMS_TO_TICKS(300));
      continue;
    }

    // Normal heading control
    float heading_error = ctrl_data.bearing_to_target - ctrl_data.heading_from_mag;

    while (heading_error > 180.0f) heading_error -= 360.0f;
    while (heading_error < -180.0f) heading_error += 360.0f;

    steering_complete = (fabs(heading_error) < HEADING_TOLERANCE);
    steering_complete_status = steering_complete;  // Update global status

    Serial.printf("[CTRL] Target: %.1f | Current: %.1f | Error: %.1f\n",
                  ctrl_data.bearing_to_target,
                  ctrl_data.heading_from_mag,
                  heading_error);

    if (xSemaphoreTake(motorMutex, pdMS_TO_TICKS(500)) == pdTRUE) {

      if (steering_complete) {
        Serial.println("✓ Steering complete");
        stopMotors();
      }
      else if (heading_error > 0) {
        Serial.println("→ Turning RIGHT");
        turnRight();
        vTaskDelay(pdMS_TO_TICKS(300));
        stopMotors();
      }
      else {
        Serial.println("← Turning LEFT");
        turnLeft();
        vTaskDelay(pdMS_TO_TICKS(300));
        stopMotors();
      }

      xSemaphoreGive(motorMutex);
    }

    xQueueOverwrite(steeringCompleteQueue, &steering_complete);
    vTaskDelay(pdMS_TO_TICKS(400));
  }
}

// ===============================================================
// TASK 6: DRIVE TASK
// Moves forward after steering is aligned
// ===============================================================
void driveTask(void *pvParameters) {
  Serial.println("[Drive Task] Started - Waiting for GPS lock and IMU calibration");
  bool ready_to_drive = false;
  SensorData drive_data;
  const int MIN_SPEED = 200;
  const int MAX_SPEED = 250;
  
  while (1) {
    if (!gps_locked || !imu_calibrated) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    
    if (xQueueReceive(steeringCompleteQueue, &ready_to_drive, pdMS_TO_TICKS(1000)) != pdTRUE) {
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }
    
    if (!ready_to_drive) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    
    if (xSemaphoreTake(sensorDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      drive_data.latitude = sensor_latitude;
      drive_data.longitude = sensor_longitude;
      drive_data.distance_to_target = target_calculated ? 
        calculateDistance(sensor_latitude, sensor_longitude, target_latitude, target_longitude) : 1e9;
      xSemaphoreGive(sensorDataMutex);
    }
    
    if (drive_data.distance_to_target < 0.5) {
      stopMotors();
      Serial.println("\n🎉🎉🎉 TARGET REACHED! 🎉🎉🎉\n");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    
    double error = drive_data.distance_to_target;
    int motor_speed = (int)constrain((50.0 * error) + MIN_SPEED, MIN_SPEED, MAX_SPEED);
    
    if (xSemaphoreTake(motorMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
      Serial.printf("→ Moving forward at speed %d (distance: %.2f m)\n", motor_speed, error);
      moveForward(motor_speed);
      vTaskDelay(pdMS_TO_TICKS(250));
      stopMotors();
      xSemaphoreGive(motorMutex);
    }
  }
}

// ===============================================================
// TASK 7: FLASHLIGHT TASK
// Blinks flashlight when GPS is locked
// ===============================================================
void flashlightTask(void *pvParameters) {
  Serial.println("[Flashlight Task] Started");
  
  while (1) {
    if (gps_locked) {
      unsigned long current_time = millis();
      
      if (current_time - flashlight_last_toggle >= 250) {
        flashlight_last_toggle = current_time;
        flashlight_state = !flashlight_state;
        digitalWrite(FLASHLIGHT_PIN, flashlight_state ? HIGH : LOW);
      }
    } else {
      digitalWrite(FLASHLIGHT_PIN, LOW);
      flashlight_state = false;
    }
    
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ===============================================================
// SETUP
// ===============================================================
void setup() {
  Serial.begin(115200);
  
  Serial.println("\n\n");
  Serial.println("╔════════════════════════════════════════╗");
  Serial.println("║   ESP32 ROBOTIC CAR - GY-87 10DOF     ║");
  Serial.println("║   WITH ESP-NOW TELEMETRY               ║");
  Serial.println("║   Target: 90° East, 20m distance      ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  Serial.println("Initializing hardware...");
  
  // Initialize ESP-NOW first
  setupESPNow();
  
  setupGPS();
  setupMPU6050();
  setupQMC5883L();
  setupMotors();
  
  pinMode(FLASHLIGHT_PIN, OUTPUT);
  digitalWrite(FLASHLIGHT_PIN, LOW);
  
  sensorDataQueue = xQueueCreate(5, sizeof(SensorData));
  controlQueue = xQueueCreate(5, sizeof(SensorData));
  steeringCompleteQueue = xQueueCreate(5, sizeof(bool));
  
  if (!sensorDataQueue || !controlQueue || !steeringCompleteQueue) {
    Serial.println("ERROR: Failed to create queues!");
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
  }
  
  sensorDataMutex = xSemaphoreCreateMutex();
  motorMutex = xSemaphoreCreateMutex();
  
  if (!sensorDataMutex || !motorMutex) {
    Serial.println("ERROR: Failed to create mutexes!");
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
  }
  
  Serial.println("✓ Hardware initialized\n");
  Serial.println("Creating FreeRTOS tasks...\n");
  
  xTaskCreatePinnedToCore(gpsTask,        "GPS",      3072, NULL, 2, &gpsTaskHandle,        1);
  xTaskCreatePinnedToCore(imuTask,        "IMU",      3072, NULL, 2, &imuTaskHandle,        0);
  xTaskCreatePinnedToCore(navigationTask, "NAV",      4096, NULL, 3, &navigationTaskHandle, 1);
  xTaskCreatePinnedToCore(loggingTask,    "LOG",      4096, NULL, 1, &loggingTaskHandle,    0);
  xTaskCreatePinnedToCore(controlTask,    "CTRL",     4096, NULL, 4, &controlTaskHandle,    1);
  xTaskCreatePinnedToCore(driveTask,      "DRIVE",    4096, NULL, 4, &driveTaskHandle,      0);
  xTaskCreatePinnedToCore(flashlightTask, "FLASH",    2048, NULL, 1, &flashlightTaskHandle, 0);
  xTaskCreatePinnedToCore(telemetryTask,  "TELEM",    3072, NULL, 2, &telemetryTaskHandle,  1);  // NEW
  
  Serial.println("✓ All tasks created");
  Serial.println("✓ System ready - waiting for GPS lock\n");
  
  vTaskDelay(pdMS_TO_TICKS(100));
}

// ===============================================================
// LOOP
// ===============================================================
void loop() {
  // Empty - all work done in tasks
}

// ===============================================================
// HELPER FUNCTION: Calculate target coordinates
// ===============================================================
void calculateTargetCoordinates(double currentLat, double currentLng, double distance, 
                               double bearing, double *oTargetLat, double *oTargetLng) {
  const double EARTH_RADIUS = 6371000.0;
  double bearingRad = radians(bearing);
  double latRad = radians(currentLat);
  double lngRad = radians(currentLng);
  double angularDistance = distance / EARTH_RADIUS;
  
  double targetLatRad = asin(sin(latRad) * cos(angularDistance) + 
                            cos(latRad) * sin(angularDistance) * cos(bearingRad));
  double targetLngRad = lngRad + atan2(sin(bearingRad) * sin(angularDistance) * cos(latRad),
                                       cos(angularDistance) - sin(latRad) * sin(targetLatRad));
  
  *oTargetLat = degrees(targetLatRad);
  *oTargetLng = degrees(targetLngRad);
}
