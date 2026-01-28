// ============================================
// IMU.ino - GY-87 10DOF WITH MPU6050
// RTOS-SAFE (NO BLOCKING DELAYS)
// FULLY CORRECTED
// ============================================

#include <Wire.h>

// ===============================================================
// MPU6050 I2C ADDRESS & REGISTERS
// ===============================================================


// MPU6500 and QMC5883L Registers
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B
#define GYRO_XOUT_H  0x43
#define QMC5883L_ADDRESS 0x0D
#define MPU6050_INT_PIN_CFG 0x37
#define MPU6050_ADDR 0x68

// MPU6050 Register Addresses

#define REG_OUT_X_LSB  0x00
#define REG_OUT_X_MSB  0x01
#define REG_OUT_Y_LSB  0x02
#define REG_OUT_Y_MSB  0x03
#define REG_OUT_Z_LSB  0x04
#define REG_OUT_Z_MSB  0x05
#define REG_STATUS     0x06
#define REG_TEMP_LSB   0x07
#define REG_TEMP_MSB   0x08
#define REG_CONTROL_1  0x09
#define REG_CONTROL_2  0x0A
#define REG_PERIOD     0x0B

// ===============================================================
// MAGNETOMETER (QMC5883L)
// ===============================================================

int16_t xMax = -32768, xMin = 32767;
int16_t yMax = -32768, yMin = 32767;
int16_t zMax = -32768, zMin = 32767;

float xOffset = 0, yOffset = 0, zOffset = 0;
float xRange = 0, yRange = 0, zRange = 0;

bool calibration_complete = false;

// Sensor data variables
int16_t ax, ay, az;
int16_t gx, gy, gz;

// Offset values (for calibration)
float ax_offset = 0, ay_offset = 0, az_offset = 0;
float gx_offset = 0, gy_offset = 0, gz_offset = 0;

// Angle variables
float roll = 0, pitch = 0, yaw = 0;
float gyroXangle = 0, gyroYangle = 0, gyroZangle = 0;

// Complementary filter constant (0.98 = 98% gyro, 2% accel)
const float alpha = 0.98;

// compass angle
float heading=0.0f;

// Timing variables
unsigned long prevTime = 0;


// ===============================================================
// CALIBRATION STATE MACHINE
// ===============================================================
enum CalibrationState {
  CALIB_IDLE,
  CALIB_IN_PROGRESS,
  CALIB_COMPLETE
};

static CalibrationState calibState = CALIB_IDLE;
static int calibCount = 0;
static long ax_sum = 0, ay_sum = 0, az_sum = 0;
static long gx_sum = 0, gy_sum = 0, gz_sum = 0;

// ===============================================================
// FUNCTION DECLARATIONS
// ===============================================================
void readMPU6050();
void I2C_write8(uint8_t addr, uint8_t reg, uint8_t data);
uint8_t I2C_read8(uint8_t addr, uint8_t reg);
void calibrateMPU6050();
// void updateCalibration();
bool isCalibrationComplete();
int16_t readMagRawX();
int16_t readMagRawY();
int16_t readMagRawZ();

// ===============================================================
// SETUP MPU6050
// ===============================================================
void setupMPU6050() {
  Wire.begin(21, 22); // SDA, SCL for ESP32
  
  // Initialize MPU6050
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(PWR_MGMT_1);
  Wire.write(0); // Wake up MPU6050
  Wire.endTransmission(true);
  
  Serial.println("📊 MPU6050 Initializing...");
  // delay(2000);

  // Calibrate sensor (average 1000 readings)
  calibrateMPU6050();

  Serial.println("✓ Calibration complete!");

  prevTime = millis();
  // lastStableYaw = 0.0;
}

// ===============================================================
// SETUP HMC5883L (MAGNETOMETER)
// ===============================================================
void setupQMC5883L(void) {
  Serial.println("[HMC5883L] Initializing magnetometer...");
  
  // I2C_write8(MPU6050_ADDRESS, MPU6050_PWR_MGMT_1, 0x00);
  // delay(100);
  
  // Bypass I2C multiplexer (enable bypass mode)
  // INT_PIN_CFG register: bit 1 = I2C_BYPASS_EN
  I2C_write8(MPU6050_ADDR, MPU6050_INT_PIN_CFG, 0x02);
  // delay(100);
  
  Serial.println("✓ MPU6050 bypassed\n");
  Serial.println("Initializing QMC5883L...");
  
  // Reset the sensor
  I2C_write8(QMC5883L_ADDRESS, REG_CONTROL_2, 0x80);
  // delay(100);
  
  // Configure Control Register 1
  // 0x0D = Mode: Continuous, Oversample: 8, Range: ±8G, ODR: 100Hz
  I2C_write8(QMC5883L_ADDRESS, REG_CONTROL_1, 0x0D);
  
  // Set data output rate (0x0C = 100Hz)
  I2C_write8(QMC5883L_ADDRESS, REG_PERIOD, 0x0C);
  
  // delay(100);
  
  Serial.println("✓ QMC5883L initialized!\n");
  Serial.println("Reading magnetometer data...\n");
  // 
}

// ===============================================================
// START CALIBRATION (NON-BLOCKING STATE MACHINE)
// FIXED: Uses static globals, no blocking loops
// ===============================================================
// void startCalibration() {
//   Serial.print("📊 Calibrating");

//   for (int i = 0; i < 1000; i++) {
//     readMPU6050();
//     ax_sum += ax;
//     ay_sum += ay;
//     az_sum += az;
//     gx_sum += gx;
//     gy_sum += gy;
//     gz_sum += gz;
    
//     if (i % 200 == 0) Serial.print(".");
//     // delay(2);
//   }

//   ax_offset = ax_sum / 1000.0;
//   ay_offset = ay_sum / 1000.0;
//   az_offset = (az_sum / 1000.0) - 16384.0;  // compensate for 1g gravity
//   gx_offset = gx_sum / 1000.0;
//   gy_offset = gy_sum / 1000.0;
//   gz_offset = gz_sum / 1000.0;

//   Serial.println(" Done!");
//   calibState = CALIB_COMPLETE;
// }

void calibrateMPU6050() {
  long ax_sum = 0, ay_sum = 0, az_sum = 0;
  long gx_sum = 0, gy_sum = 0, gz_sum = 0;

  Serial.print("Calibrating...");

  for (int i = 0; i < 1000; i++) {
    readMPU6050();
    ax_sum += ax;
    ay_sum += ay;
    az_sum += az;
    gx_sum += gx;
    gy_sum += gy;
    gz_sum += gz;
    // delay(2);
  }

  ax_offset = ax_sum / 1000.0;
  ay_offset = ay_sum / 1000.0;
  az_offset = (az_sum / 1000.0) - 16384.0; // compensate for 1g gravity
  gx_offset = gx_sum / 1000.0;
  gy_offset = gy_sum / 1000.0;
  gz_offset = gz_sum / 1000.0;

  Serial.println(" Done!");
  calibState = CALIB_COMPLETE;
}

// ===============================================================
// UPDATE CALIBRATION (CALL THIS PERIODICALLY)
// Accumulates one reading per call (non-blocking)
// ===============================================================
// void updateCalibration() {
//   if (calibState != CALIB_IN_PROGRESS) {
//     return;
//   }
  
//   readMPU6050();
//   ax_sum += ax;
//   ay_sum += ay;
//   az_sum += az;
//   gx_sum += gx;
//   gy_sum += gy;
//   gz_sum += gz;
  
//   calibCount++;
  
//   if (calibCount % 200 == 0) {
//     Serial.print(".");
//   }
  
//   if (calibCount >= 1000) {
//     // Calculate offsets from accumulated sums
//     ax_offset = ax_sum / 1000.0;
//     ay_offset = ay_sum / 1000.0;
//     // FIXED: Use 4096 for ±8g scale (not 16384)
//     az_offset = (az_sum / 1000.0) - 4096.0;
//     gx_offset = gx_sum / 1000.0;
//     gy_offset = gy_sum / 1000.0;
//     gz_offset = gz_sum / 1000.0;
    
//     calibState = CALIB_COMPLETE;
//     Serial.println(" Done!");
//     Serial.printf("[MPU6050] Accel offsets: %.1f, %.1f, %.1f\n", ax_offset, ay_offset, az_offset);
//     Serial.printf("[MPU6050] Gyro offsets: %.1f, %.1f, %.1f\n", gx_offset, gy_offset, gz_offset);
//     Serial.println("[MPU6050] ✓ Calibration complete!");
//   }
// }

// ===============================================================
// CHECK IF CALIBRATION IS COMPLETE
// ===============================================================
bool isCalibrationComplete() {
  return calibState == CALIB_COMPLETE;
}

// ===============================================================
// UPDATE MPU6050 - WITH YAW DRIFT COMPENSATION
// FIXED: Correct sensitivity values
// ===============================================================
void updateMPU6050() {
  unsigned long currentTime = millis();
  float dt = (currentTime - prevTime) / 1000.0;
  prevTime = currentTime;
  
  
  readMPU6050();
  
  // Remove offset noise
  float ax_corr = ax - ax_offset;
  float ay_corr = ay - ay_offset;
  float az_corr = az - az_offset;
  float gx_corr = gx - gx_offset;
  float gy_corr = gy - gy_offset;
  float gz_corr = gz - gz_offset;




  // ============================================
  // CALCULATE ROLL AND PITCH (from accelerometer)
  // ============================================
  float accelRoll = atan2(ay_corr, az_corr) * 180 / PI;
  float accelPitch = atan2(-ax_corr, sqrt(ay_corr * ay_corr + az_corr * az_corr)) * 180 / PI;

  // Convert gyroscope values to degrees per second
  float gyroXrate = gx_corr / 131.0;
  float gyroYrate = gy_corr / 131.0;
  float gyroZrate = gz_corr / 131.0;

  // Integrate gyroscope data
  gyroXangle += gyroXrate * dt;
  gyroYangle += gyroYrate * dt;
  gyroZangle += gyroZrate * dt;

  // Complementary filter for roll and pitch
  roll = alpha * (roll + gyroXrate * dt) + (1 - alpha) * accelRoll;
  pitch = alpha * (pitch + gyroYrate * dt) + (1 - alpha) * accelPitch;
  yaw = gyroZangle; // yaw = gyro only (no magnetometer)

  
    // Print comma-separated values
  Serial.print(roll, 2);
  Serial.print(",");
  Serial.print(pitch, 2);
  Serial.print(",");
  Serial.println(yaw, 2);
  // vTaskDelay(pdMS_TO_TICKS(100));



}

// ===============================================================
// UPDATE HMC5883L (MAGNETOMETER)
// ===============================================================
void updateHMC5883L(void) {

  uint8_t status = I2C_read8(QMC5883L_ADDRESS, REG_STATUS);
  
  if (status & 0x01) {  // Check DRDY bit
    // Read raw magnetometer data
    int16_t mag_raw_x = readMagRawX();
    int16_t mag_raw_y = readMagRawY();
    int16_t mag_raw_z = readMagRawZ();
    
    // QMC5883L sensitivity: 30000 nT per LSB (for ±8G range)
    // Convert to mGauss: 1 Gauss = 100000 nanoTesla, 1 mGauss = 100 nanoTesla
    float magX = mag_raw_x * 30000.0 / 100.0;  // Convert nT to mGauss
    float magY = mag_raw_y * 30000.0 / 100.0;
    float magZ = mag_raw_z * 30000.0 / 100.0;
    
    //Get the Max and Min values
    if(mag_raw_x > xMax) xMax=mag_raw_x;
    if(mag_raw_x < xMin) xMin=mag_raw_x;
    if(mag_raw_y > yMax) yMax=mag_raw_y;
    if(mag_raw_y < yMin) yMin=mag_raw_y;
    if(mag_raw_z > zMax) zMax=mag_raw_z;
    if(mag_raw_z < zMin) zMin=mag_raw_z;
     xOffset = (xMax + xMin) / 2.0;
    yOffset = (yMax + yMin) / 2.0;
    zOffset = (zMax + zMin) / 2.0;
    
    xRange = xMax - xMin;
    yRange = yMax - yMin;
    zRange = zMax - zMin;
    float magX_corrected = 2.0 * (mag_raw_x - xOffset) / xRange;
    float magY_corrected = 2.0 * (mag_raw_y - yOffset) / yRange;
    float magZ_corrected = 2.0 * (mag_raw_z - zOffset) / zRange;

    // Calculate heading from X and Y
     heading = atan2(magY_corrected, magX_corrected) * 180.0 / PI;
    heading -= 6.8;
    if (heading > 360.0) {
      heading -= 360.0;
    }
    if (heading < 0.0) {
      heading += 360.0;
    }
    
    // Print results
    Serial.println("╔════════════════════════════════════════╗");
    Serial.println("║       📊 MAGNETOMETER DATA 📊          ║");
    Serial.println("╚════════════════════════════════════════╝");
    // Serial.printf("Raw X: %6d | X: %8.1f mGauss\n", mag_raw_x, magX);
    // Serial.printf("Raw Y: %6d | Y: %8.1f mGauss\n", mag_raw_y, magY);
    // Serial.printf("Raw Z: %6d | Z: %8.1f mGauss\n", mag_raw_z, magZ);
    Serial.printf("\n🧭 Heading: %.1f°\n", heading);
    // Serial.println("╚════════════════════════════════════════╝\n");
    // Serial.printf("MAX X: %6d \n", xMax);
    // Serial.printf("Min X: %6d \n", xMin);
    // Serial.printf("MAX Y: %6d \n", yMax);
    // Serial.printf("Min Y: %6d \n", yMin);
    // Serial.printf("MAX Z: %6d \n", zMax);
    // Serial.printf("Min Z: %6d \n", zMin);
  } else {
    Serial.println("⏳ Waiting for data...");
  }
  
  // delay(500);  // Read every 500ms  
  // vTaskDelay(pdMS_TO_TICKS(100));

}

int16_t readMagRawX() {
  uint8_t lsb = I2C_read8(QMC5883L_ADDRESS, REG_OUT_X_LSB);
  uint8_t msb = I2C_read8(QMC5883L_ADDRESS, REG_OUT_X_MSB);
  return (int16_t)((msb << 8) | lsb);
}

int16_t readMagRawY() {
  uint8_t lsb = I2C_read8(QMC5883L_ADDRESS, REG_OUT_Y_LSB);
  uint8_t msb = I2C_read8(QMC5883L_ADDRESS, REG_OUT_Y_MSB);
  return (int16_t)((msb << 8) | lsb);
}

int16_t readMagRawZ() {
  uint8_t lsb = I2C_read8(QMC5883L_ADDRESS, REG_OUT_Z_LSB);
  uint8_t msb = I2C_read8(QMC5883L_ADDRESS, REG_OUT_Z_MSB);
  return (int16_t)((msb << 8) | lsb);
}

// ===============================================================
// MAGNETOMETER GETTER FUNCTIONS
// ===============================================================
// float getMagX(void) {
//   return (mag_raw_x * MAG_SCALE) - mag_offset_x;
// }

// float getMagY(void) {
//   return (mag_raw_y * MAG_SCALE) - mag_offset_y;
// }

// float getMagZ(void) {
//   return (mag_raw_z * MAG_SCALE) - mag_offset_z;
// }

// ===============================================================
// CALCULATE HEADING FROM MAGNETOMETER
// ===============================================================
float calculateHeading(float magX, float magY, float magZ) {
  // Use X and Y components to calculate heading
  float heading_rad = atan2(magY, magX);
  float heading_deg = degrees(heading_rad);
  
  // Normalize to 0-360
  if (heading_deg < 0) {
    heading_deg += 360.0f;
  }
  
  return heading_deg;
}

// ===============================================================
// READ MPU6050 RAW DATA
// ===============================================================
void readMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);

  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // skip temperature
  gx = Wire.read() << 8 | Wire.read();
  gy = Wire.read() << 8 | Wire.read();
  gz = Wire.read() << 8 | Wire.read();
}

// ===============================================================
// GETTER FUNCTIONS FOR ANGLES
// ===============================================================
float getRoll(void) { 
  return roll; 
}

float getPitch(void) { 
  return pitch; 
}

float getYaw(void) { 
  return yaw; 
}

// ===============================================================
// I2C HELPER FUNCTIONS
// ===============================================================
void I2C_write8(uint8_t addr, uint8_t reg, uint8_t data) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

uint8_t I2C_read8(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.read();
}