// ============================================
// GPS.ino - COMPLETE DRIFT FIX
// ============================================

#include <TinyGPSPlus.h>
#include <HardwareSerial.h>
#include <math.h>

TinyGPSPlus gps;
HardwareSerial SerialGPS(1);

#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define LED_GREEN 25
#define LED_RED 26

// ============================================
// GPS DATA BUFFERS (for filtering)
// ============================================
#define GPS_FILTER_SIZE 10

double latBuffer[GPS_FILTER_SIZE];
double lngBuffer[GPS_FILTER_SIZE];
int bufferIndex = 0;
bool bufferFull = false;
int bufferCount = 0;  // Track how many readings we have

// Filtered GPS data
double currentLat = 0.0;
double currentLng = 0.0;
int satelliteCount = 0;
unsigned long lastFixAge = 0;

// ============================================
// INITIALIZATION STATE
// ============================================
bool gpsInitialized = false;  // Has first stable reading been set?
#define MIN_SATELLITES 3
#define STATIONARY_SAMPLES 5

// Movement detection
bool isMoving = false;
int stationaryCount = 0;
double lastStableLat = 0.0;
double lastStableLng = 0.0;

// Dynamic thresholds based on movement state
double LAT_THRESHOLD = 0.00001;
double LNG_THRESHOLD = 0.00001;

// ============================================
// FUNCTION DECLARATIONS
// ============================================
double calculateDistance(double lat1, double lon1, double lat2, double lon2);
double calculateBearing(double lat1, double lon1, double lat2, double lon2);
void addGPSReading(double lat, double lng);
void getFilteredGPS(double *filteredLat, double *filteredLng);
bool isGPSValid(double lat, double lng);
void updateMovementState(double lat, double lng);

// ============================================
// SETUP GPS
// ============================================
void setupGPS() {
  SerialGPS.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, LOW);
  
  Serial.println("🛰️  GPS initialized...");
  Serial.println("⏳ Waiting for stable GPS fix...");
}

// ============================================
// ADD GPS READING TO FILTER BUFFER
// ============================================
void addGPSReading(double lat, double lng) {
  latBuffer[bufferIndex] = lat;
  lngBuffer[bufferIndex] = lng;
  
  bufferIndex++;
  bufferCount++;
  
  if (bufferIndex >= GPS_FILTER_SIZE) {
    bufferIndex = 0;
    bufferFull = true;
  }
  
  if (bufferCount > GPS_FILTER_SIZE) {
    bufferCount = GPS_FILTER_SIZE;
  }
}

// ============================================
// GET FILTERED (SMOOTHED) GPS DATA
// ============================================
void getFilteredGPS(double *filteredLat, double *filteredLng) {
  double latSum = 0.0, lngSum = 0.0;
  int count = bufferCount;  // Use actual count, not just bufferFull
  
  if (count == 0) {
    *filteredLat = 0.0;
    *filteredLng = 0.0;
    return;
  }
  
  for (int i = 0; i < count; i++) {
    latSum += latBuffer[i];
    lngSum += lngBuffer[i];
  }
  
  *filteredLat = latSum / count;
  *filteredLng = lngSum / count;
}

// ============================================
// DETECT IF ROBOT IS MOVING
// ============================================
void updateMovementState(double lat, double lng) {
  // Skip movement detection if not yet initialized
  if (!gpsInitialized) {
    return;
  }
  
  double distance = calculateDistance(lastStableLat, lastStableLng, lat, lng);
  
  // Check if there's real movement
  if (distance > 0.5) {  // More than 50cm
    isMoving = true;
    stationaryCount = 0;
    
    // Update stable position
    lastStableLat = lat;
    lastStableLng = lng;
    
    // When moving: use tighter thresholds
    LAT_THRESHOLD = 0.000005;  // ~0.5 meters
    LNG_THRESHOLD = 0.000005;  // ~0.5 meters
    
    Serial.println("🚗 MOVEMENT DETECTED!");
    
  } else {
    // Not much movement from last stable position
    stationaryCount++;
    
    // After 5 stable readings, consider robot stationary
    if (stationaryCount >= STATIONARY_SAMPLES) {
      isMoving = false;
      
      // When stationary: use loose thresholds
      LAT_THRESHOLD = 0.00001;   // ~1 meter
      LNG_THRESHOLD = 0.00001;   // ~1 meter
      
      stationaryCount = STATIONARY_SAMPLES;  // Cap it
    }
  }
}

// ============================================
// CHECK IF GPS DATA IS VALID
// ============================================
bool isGPSValid(double lat, double lng) {
  // Check if coordinates are in valid range
  if (lat < -90.0 || lat > 90.0) return false;
  if (lng < -180.0 || lng > 180.0) return false;
  
  // Check if not zero (no fix)
  if (lat == 0.0 || lng == 0.0) return false;
  
  // If not yet initialized, accept first valid reading
  if (!gpsInitialized) {
    return true;
  }
  
  // Check against current threshold (adaptive)
  // Only apply deadband AFTER initialization
  if (bufferFull) {
    double latDiff = abs(lat - lastStableLat);
    double lngDiff = abs(lng - lastStableLng);
    
    // Reject if change is too small relative to current state
    if (latDiff < LAT_THRESHOLD && lngDiff < LNG_THRESHOLD) {
      return false;  // Ignore this tiny change
    }
  }
  
  return true;
}

// ============================================
// UPDATE GPS - WITH ADAPTIVE FILTERING
// ============================================
void updateGPS() {
  bool hasFix = false;
  bool newReading = false;
  double rawLat = 0.0;
  double rawLng = 0.0;
  Serial.println("Gps is updating continously");

  // Read all available GPS data
  while (SerialGPS.available() > 0) {
    if (gps.encode(SerialGPS.read())) {
      if (gps.location.isValid()) {
        newReading = true;
        rawLat = gps.location.lat();
        rawLng = gps.location.lng();
        satelliteCount = gps.satellites.value();
        lastFixAge = gps.location.age();
        Serial.printf("Satellites counts %d \n",satelliteCount);
        
        if (satelliteCount >= MIN_SATELLITES) {
          hasFix = true;
        } else {
          hasFix = false;
        }
      }
    }
  }

  // Process new GPS reading if available
  if (newReading && hasFix) {
    
    // Validate GPS data
    if (!isGPSValid(rawLat, rawLng)) {
      if (gpsInitialized) {
        double latDiff = abs(rawLat - lastStableLat);
        double lngDiff = abs(rawLng - lastStableLng);
        
        Serial.printf("❌ GPS rejected (Δlat=%.7f, Δlng=%.7f, threshold=%.7f)\n", 
                      latDiff, lngDiff, LAT_THRESHOLD);
      }
      
      digitalWrite(LED_RED, HIGH);
      digitalWrite(LED_GREEN, LOW);
      return;
    }
    
    // Add to filter buffer
    addGPSReading(rawLat, rawLng);
    
    // Get filtered reading
    getFilteredGPS(&currentLat, &currentLng);
    
    // FIRST TIME INITIALIZATION
    if (!gpsInitialized && bufferCount >= 5) {
      // After 5 stable readings, lock in the initial position
      lastStableLat = currentLat;
      lastStableLng = currentLng;
      gpsInitialized = true;
      stationaryCount = STATIONARY_SAMPLES;  // Start in stationary mode
      isMoving = false;
      
      Serial.println("\n✅ GPS INITIALIZED AND LOCKED");
      Serial.printf("📍 Starting Position: %.8f, %.8f\n", currentLat, currentLng);
      Serial.println("════════════════════════════════════════\n");
    }
    
    // Update movement state ONLY after initialization
    if (gpsInitialized) {
      updateMovementState(currentLat, currentLng);
    }
    
    // Good fix indicator
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_RED, LOW);
    
    // Print GPS data every 5 readings
    static int printCounter = 0;
    printCounter++;
    if (printCounter >= 5) {
      printCounter = 0;
      
      Serial.println("════════════════════════════════════════");
      Serial.printf("🛰️  Raw Lat:        %.8f\n", rawLat);
      Serial.printf("🛰️  Raw Lng:        %.8f\n", rawLng);
      Serial.printf("📊 Filtered Lat:   %.8f\n", currentLat);
      Serial.printf("📊 Filtered Lng:   %.8f\n", currentLng);
      Serial.printf("🛰️  Satellites:     %d\n", satelliteCount);
      Serial.printf("⏱️  Fix Age:        %lu ms\n", lastFixAge);
      
      if (gpsInitialized) {
        // Movement state
        if (isMoving) {
          Serial.printf("🚗 MOVING (threshold: ±%.6f°)\n", LAT_THRESHOLD);
          Serial.printf("   Last stable: %.8f, %.8f\n", lastStableLat, lastStableLng);
        } else {
          Serial.printf("⏸️  STATIONARY (threshold: ±%.6f°)\n", LAT_THRESHOLD);
          Serial.printf("   Readings stable: %d/%d\n", stationaryCount, STATIONARY_SAMPLES);
        }
      } else {
        Serial.printf("⏳ Initializing... (%d/%d readings)\n", bufferCount, 5);
      }
      
      Serial.println("════════════════════════════════════════\n");
    }
  } else {
    // No valid fix
    if (!hasFix && newReading) {
      digitalWrite(LED_RED, HIGH);
      digitalWrite(LED_GREEN, LOW);
    }
  }
}

// ============================================
// GETTER FUNCTIONS
// ============================================
double getLatitude() {
  return currentLat;
}

double getLongitude() {
  return currentLng;
}

int getSatelliteCount() {
  return satelliteCount;
}

unsigned long getFixAge() {
  return lastFixAge;
}

// ============================================
// CALCULATE DISTANCE (Haversine formula)
// ============================================
double calculateDistance(double lat1, double lon1, double lat2, double lon2) {
  // Input validation
  if (lat1 == 0.0 || lon1 == 0.0 || lat2 == 0.0 || lon2 == 0.0) {
    return 1e9;
  }
  
  double R = 6371000.0;  // Earth radius in meters
  double dLat = radians(lat2 - lat1);
  double dLon = radians(lon2 - lon1);
  
  double a = sin(dLat / 2.0) * sin(dLat / 2.0) + 
             cos(radians(lat1)) * cos(radians(lat2)) * 
             sin(dLon / 2.0) * sin(dLon / 2.0);
  
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
  
  return R * c;
}

// ============================================
// CALCULATE BEARING (direction to target)
// ============================================
double calculateBearing(double lat1, double lon1, double lat2, double lon2) {
  // Input validation
  if (lat1 == 0.0 || lon1 == 0.0 || lat2 == 0.0 || lon2 == 0.0) {
    return 0.0;
  }
  
  double dLon = radians(lon2 - lon1);
  double y = sin(dLon) * cos(radians(lat2));
  double x = cos(radians(lat1)) * sin(radians(lat2)) - 
             sin(radians(lat1)) * cos(radians(lat2)) * cos(dLon);
  
  double brng = atan2(y, x);
  double bearing = fmod((degrees(brng) + 360.0), 360.0);
  
  if (bearing < 0) bearing += 360.0;
  
  return bearing;
}