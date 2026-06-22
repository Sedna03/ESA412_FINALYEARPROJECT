#include "imu.h"

#include <Arduino.h>
#include <Wire.h>
#include <cmath>

#include "madgwick.h"
#include "telemetry.h"

// Calibration data (captured at initialization)
// Calibration stored in physical units
struct ImuCalibration {
	float gyroBiasX_rads;
	float gyroBiasY_rads;
	float gyroBiasZ_rads;

	float accelBiasX_ms2;
	float accelBiasY_ms2;
	float accelBiasZ_ms2;

	bool calibrated;
};

static ImuCalibration imuCalibration = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false};

// Sensor scaling factors
static const float ACCEL_SCALE = 9.81f / 4096.0f;  // ±8g range: 4096 LSB/g
static const float GYRO_SCALE = (500.0f / 32768.0f) * (PI / 180.0f);  // ±500°/s to rad/s
static const float GYRO_SCALE_DPS = (500.0f / 32768.0f); // ±500°/s to dps
static const float TEMP_SCALE = 1.0f / 340.0f;
static const float TEMP_OFFSET = 36.53f;

// Madgwick filter configuration
static const float MADGWICK_BETA_DEFAULT = 0.1f;

// Timing for dt computation
static uint32_t lastUpdateUs = 0U;
static bool firstUpdate = true;

// Forward declaration so imu_init() can call it.
static bool perform_calibration(void);

// Spike rejection: reject readings where gyro exceeds this threshold (rad/s)
static const float GYRO_SPIKE_THRESHOLD_RADS = 20.0f;  // ~1145 deg/s

// Output smoothing (exponential moving average)
static const float OUTPUT_SMOOTH_ALPHA = 0.3f;  // 0.0=no smoothing, 1.0=full smoothing
static float smoothedRoll = 0.0f;
static float smoothedPitch = 0.0f;
static float smoothedYaw = 0.0f;
static bool smoothingInitialized = false;

// Write to MPU6050 register
static void writeRegister(uint8_t reg, uint8_t value) {
	Wire.beginTransmission(static_cast<uint8_t>(MPU6050_ADDR));
	const uint8_t payload[2] = {reg, value};
	Wire.write(payload, static_cast<size_t>(2U));
	Wire.endTransmission();
}

static uint8_t requestFromMpu(uint8_t length) {
	uint8_t (TwoWire::*requestFromFn)(uint8_t, uint8_t) = static_cast<uint8_t (TwoWire::*)(uint8_t, uint8_t)>(&TwoWire::requestFrom);
	return (Wire.*requestFromFn)(static_cast<uint8_t>(MPU6050_ADDR), length);
}

// Read from MPU6050 register
static uint8_t readRegister(uint8_t reg) {
	Wire.beginTransmission(static_cast<uint8_t>(MPU6050_ADDR));
	Wire.write(&reg, static_cast<size_t>(1U));
	Wire.endTransmission();
	requestFromMpu(1U);
	return Wire.read();
}

// Read multiple bytes from MPU6050
static bool readRegisters(uint8_t reg, uint8_t *buffer, uint8_t length) {
	Wire.beginTransmission(static_cast<uint8_t>(MPU6050_ADDR));
	Wire.write(&reg, static_cast<size_t>(1U));
	Wire.endTransmission();
	uint8_t available = requestFromMpu(length);
	if (available != length) return false;
	for (uint8_t i = 0; i < length; i++) {
		if (!Wire.available()) return false;
		buffer[i] = Wire.read();
	}
	return true;
}

bool imu_init(void) {
	Serial.println("\nInitializing MPU6050...");

	// Configure I2C3 on PC8 (SCL) and PC9 (SDA)
	Wire.setSDA(PC_9);
	Wire.setSCL(PC_8);
	Wire.begin();
	delay(100);

	// Wake up the sensor (clear sleep bit)
	writeRegister(MPU6050_REG_PWR_MGMT_1, 0x00);
	delay(100);

	// Verify WHO_AM_I
	uint8_t whoAmI = readRegister(MPU6050_REG_WHO_AM_I);
	Serial.print("WHO_AM_I: 0x");
	if (whoAmI < 16) Serial.print("0");
	Serial.println(whoAmI, HEX);

	if (whoAmI != 0x68 && whoAmI != 0x70) {
		Serial.println("ERROR: MPU6050 not found!");
		return false;
	}

	// Set sample rate divider (100 Hz sampling)
	writeRegister(MPU6050_REG_SMPLRT_DIV, 79);  // 8000 / (1 + 79) = 100 Hz

	// Set gyro full scale range to ±500 DPS
	writeRegister(MPU6050_REG_GYRO_CONFIG, 0x08);

	// Set accelerometer full scale range to ±8g
	writeRegister(MPU6050_REG_ACCEL_CONFIG, 0x10);

	// Set digital low-pass filter
	writeRegister(MPU6050_REG_CONFIG, 0x06);

	delay(100);

	// Perform initial stationary calibration
	if (!perform_calibration()) {
		Serial.println("ERROR: IMU calibration failed during init");
		return false;
	}

	Serial.print("MADGWICK_INIT,beta=");
	Serial.println(MADGWICK_BETA_DEFAULT, 3);
	Serial.println("✓ IMU initialized with Madgwick AHRS filter!");
	return true;
}

// Extracted calibration routine so it can be invoked at runtime.
static bool perform_calibration(void) {
    constexpr uint16_t IMU_CALIB_SAMPLES = 500;
    constexpr uint32_t IMU_CALIB_SAMPLE_DELAY_MS = 2;
    constexpr float GRAVITY_MS2 = 9.80665f;
    constexpr int ACCEL_GRAVITY_AXIS = 2; // Z axis
    constexpr float ACCEL_GRAVITY_SIGN = 1.0f;

    Serial.print("IMU_CAL_START,samples=");
    Serial.println(IMU_CALIB_SAMPLES);
    Serial.println("Keep MPU6050 stationary...");

	// Also publish calibration start over telemetry transports
	PublishAppTelemetry("IMU_CAL_START,samples=500");

    float accel_x_sum = 0.0f, accel_y_sum = 0.0f, accel_z_sum = 0.0f;
    float gyro_x_sum = 0.0f, gyro_y_sum = 0.0f, gyro_z_sum = 0.0f;
    uint16_t good_samples = 0;

    for (uint16_t i = 0; i < IMU_CALIB_SAMPLES; i++) {
        uint8_t buffer[14];
        if (!readRegisters(MPU6050_REG_ACCEL_XOUT_H, buffer, 14)) {
            delay(IMU_CALIB_SAMPLE_DELAY_MS);
            continue;
        }

        int16_t ax = (int16_t)((buffer[0] << 8) | buffer[1]);
        int16_t ay = (int16_t)((buffer[2] << 8) | buffer[3]);
        int16_t az = (int16_t)((buffer[4] << 8) | buffer[5]);
        int16_t gx = (int16_t)((buffer[8] << 8) | buffer[9]);
        int16_t gy = (int16_t)((buffer[10] << 8) | buffer[11]);
        int16_t gz = (int16_t)((buffer[12] << 8) | buffer[13]);

        float ax_ms2 = ax * ACCEL_SCALE;
        float ay_ms2 = ay * ACCEL_SCALE;
        float az_ms2 = az * ACCEL_SCALE;
        float gx_rads = gx * GYRO_SCALE;
        float gy_rads = gy * GYRO_SCALE;
        float gz_rads = gz * GYRO_SCALE;

        accel_x_sum += ax_ms2;
        accel_y_sum += ay_ms2;
        accel_z_sum += az_ms2;
        gyro_x_sum += gx_rads;
        gyro_y_sum += gy_rads;
        gyro_z_sum += gz_rads;

        good_samples++;
        delay(IMU_CALIB_SAMPLE_DELAY_MS);
    }

    if (good_samples < (IMU_CALIB_SAMPLES / 4)) {
        Serial.println("ERROR: Too many I2C read failures during IMU calibration");
        imuCalibration.calibrated = false;
        return false;
    }

    float avg_ax = accel_x_sum / good_samples;
    float avg_ay = accel_y_sum / good_samples;
    float avg_az = accel_z_sum / good_samples;
    float avg_gx = gyro_x_sum / good_samples;
    float avg_gy = gyro_y_sum / good_samples;
    float avg_gz = gyro_z_sum / good_samples;

    imuCalibration.accelBiasX_ms2 = avg_ax - ((ACCEL_GRAVITY_AXIS == 0) ? (GRAVITY_MS2 * ACCEL_GRAVITY_SIGN) : 0.0f);
    imuCalibration.accelBiasY_ms2 = avg_ay - ((ACCEL_GRAVITY_AXIS == 1) ? (GRAVITY_MS2 * ACCEL_GRAVITY_SIGN) : 0.0f);
    imuCalibration.accelBiasZ_ms2 = avg_az - ((ACCEL_GRAVITY_AXIS == 2) ? (GRAVITY_MS2 * ACCEL_GRAVITY_SIGN) : 0.0f);

    imuCalibration.gyroBiasX_rads = avg_gx;
    imuCalibration.gyroBiasY_rads = avg_gy;
    imuCalibration.gyroBiasZ_rads = avg_gz;

    imuCalibration.calibrated = true;

    float gx_dps = imuCalibration.gyroBiasX_rads * (180.0f / PI);
    float gy_dps = imuCalibration.gyroBiasY_rads * (180.0f / PI);
    float gz_dps = imuCalibration.gyroBiasZ_rads * (180.0f / PI);

    Serial.print("IMU_CAL_DONE,");
    Serial.print(gx_dps, 4); Serial.print(',');
    Serial.print(gy_dps, 4); Serial.print(',');
    Serial.print(gz_dps, 4); Serial.print(',');
    Serial.print(imuCalibration.accelBiasX_ms2, 4); Serial.print(',');
    Serial.print(imuCalibration.accelBiasY_ms2, 4); Serial.print(',');
    Serial.println(imuCalibration.accelBiasZ_ms2, 4);

	// Forward the same line to the telemetry bridge so web UI sees it
	{
		char buf[128];
		snprintf(buf, sizeof(buf), "IMU_CAL_DONE,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
				 gx_dps, gy_dps, gz_dps,
				 imuCalibration.accelBiasX_ms2, imuCalibration.accelBiasY_ms2, imuCalibration.accelBiasZ_ms2);
		PublishAppTelemetry(buf);
	}

    float accel_mag = sqrtf(avg_ax*avg_ax + avg_ay*avg_ay + avg_az*avg_az);
    bool gyro_ok = (fabsf(gx_dps) < 0.5f && fabsf(gy_dps) < 0.5f && fabsf(gz_dps) < 0.5f);
    bool accel_ok = (accel_mag > 9.5f && accel_mag < 10.1f);

    if (gyro_ok && accel_ok) {
        Serial.print("IMU_STATIONARY_TEST,PASS,");
        Serial.print(gx_dps,4); Serial.print(',');
        Serial.print(gy_dps,4); Serial.print(',');
        Serial.print(gz_dps,4); Serial.print(',');
        Serial.println(accel_mag,4);
    } else {
        Serial.print("IMU_STATIONARY_TEST,FAIL,");
        Serial.print(gx_dps,4); Serial.print(',');
        Serial.print(gy_dps,4); Serial.print(',');
        Serial.print(gz_dps,4); Serial.print(',');
        Serial.println(accel_mag,4);
        Serial.println("WARNING: Keep sensor still and flat during calibration");

		// Forward stationary test result
		{
			char buf2[128];
			snprintf(buf2, sizeof(buf2), "IMU_STATIONARY_TEST,%s,%.4f,%.4f,%.4f,%.4f",
					 (gyro_ok && accel_ok) ? "PASS" : "FAIL",
					 gx_dps, gy_dps, gz_dps, accel_mag);
			PublishAppTelemetry(buf2);
		}
    }

    // Reset timing and smoothing state for filter
    firstUpdate = true;
    smoothingInitialized = false;
    madgwick_init(MADGWICK_BETA_DEFAULT);

    return true;
}

bool imu_recalibrate(void) {
    return perform_calibration();
}

bool imu_read(ImuData *imu) {
	if (imu == nullptr) {
		return false;
	}

	uint8_t buffer[14];
	if (!readRegisters(MPU6050_REG_ACCEL_XOUT_H, buffer, 14)) {
		imu->valid = 0U;
		return false;
	}

	// Parse raw values
	int16_t accel_x_raw = (int16_t)((buffer[0] << 8) | buffer[1]);
	int16_t accel_y_raw = (int16_t)((buffer[2] << 8) | buffer[3]);
	int16_t accel_z_raw = (int16_t)((buffer[4] << 8) | buffer[5]);
	int16_t temp_raw = (int16_t)((buffer[6] << 8) | buffer[7]);
	int16_t gyro_x_raw = (int16_t)((buffer[8] << 8) | buffer[9]);
	int16_t gyro_y_raw = (int16_t)((buffer[10] << 8) | buffer[11]);
	int16_t gyro_z_raw = (int16_t)((buffer[12] << 8) | buffer[13]);

	// Convert raw to physical units
	float ax_ms2 = accel_x_raw * ACCEL_SCALE;
	float ay_ms2 = accel_y_raw * ACCEL_SCALE;
	float az_ms2 = accel_z_raw * ACCEL_SCALE;
	float gx_rads = gyro_x_raw * GYRO_SCALE;
	float gy_rads = gyro_y_raw * GYRO_SCALE;
	float gz_rads = gyro_z_raw * GYRO_SCALE;

	// Apply calibration offsets if available
	if (imuCalibration.calibrated) {
		ax_ms2 -= imuCalibration.accelBiasX_ms2;
		ay_ms2 -= imuCalibration.accelBiasY_ms2;
		az_ms2 -= imuCalibration.accelBiasZ_ms2;

		gx_rads -= imuCalibration.gyroBiasX_rads;
		gy_rads -= imuCalibration.gyroBiasY_rads;
		gz_rads -= imuCalibration.gyroBiasZ_rads;
	}

	// Spike rejection: reject readings with extreme gyro values
	if (fabsf(gx_rads) > GYRO_SPIKE_THRESHOLD_RADS ||
	    fabsf(gy_rads) > GYRO_SPIKE_THRESHOLD_RADS ||
	    fabsf(gz_rads) > GYRO_SPIKE_THRESHOLD_RADS) {
		// Skip this sample but keep previous orientation
		imu->valid = 0U;
		return false;
	}

	imu->accel_x_ms2 = ax_ms2;
	imu->accel_y_ms2 = ay_ms2;
	imu->accel_z_ms2 = az_ms2;
	imu->gyro_x_rads = gx_rads;
	imu->gyro_y_rads = gy_rads;
	imu->gyro_z_rads = gz_rads;
	imu->temp_c = (temp_raw * TEMP_SCALE) + TEMP_OFFSET;

	// Compute dt using micros() for sub-millisecond precision
	const uint32_t nowUs = micros();
	float dt;
	if (firstUpdate) {
		dt = 0.01f;  // assume 100 Hz for first sample
		firstUpdate = false;
	} else {
		const uint32_t elapsedUs = nowUs - lastUpdateUs;
		dt = static_cast<float>(elapsedUs) / 1000000.0f;
	}
	lastUpdateUs = nowUs;

	// Clamp dt to reasonable range (reject if too large or negative due to overflow)
	if (dt <= 0.0f || dt > 0.5f) {
		dt = 0.01f;
	}

	// Update Madgwick filter
	madgwick_update(gx_rads, gy_rads, gz_rads, ax_ms2, ay_ms2, az_ms2, dt);

	// Extract Euler angles from quaternion
	float rawRoll = 0.0f, rawPitch = 0.0f, rawYaw = 0.0f;
	madgwick_get_euler(&rawRoll, &rawPitch, &rawYaw);

	// Apply output smoothing (EMA)
	if (!smoothingInitialized) {
		smoothedRoll = rawRoll;
		smoothedPitch = rawPitch;
		smoothedYaw = rawYaw;
		smoothingInitialized = true;
	} else {
		smoothedRoll = OUTPUT_SMOOTH_ALPHA * smoothedRoll + (1.0f - OUTPUT_SMOOTH_ALPHA) * rawRoll;
		smoothedPitch = OUTPUT_SMOOTH_ALPHA * smoothedPitch + (1.0f - OUTPUT_SMOOTH_ALPHA) * rawPitch;
		smoothedYaw = OUTPUT_SMOOTH_ALPHA * smoothedYaw + (1.0f - OUTPUT_SMOOTH_ALPHA) * rawYaw;
	}

	imu->roll_deg = smoothedRoll;
	imu->pitch_deg = smoothedPitch;
	imu->yaw_deg = smoothedYaw;

	// Extract quaternion
	madgwick_get_quaternion(&imu->q0, &imu->q1, &imu->q2, &imu->q3);

	// Filter performance
	imu->filter_rate_hz = madgwick_get_update_rate_hz();
	imu->filter_exec_us = madgwick_get_last_exec_us();

	imu->timestamp_ms = millis();
	imu->valid = 1U;
	return true;
}