#pragma once

#include <stdint.h>

// MPU6050 I2C Address
#define MPU6050_ADDR 0x68

// MPU6050 Register Map
#define MPU6050_REG_SMPLRT_DIV 0x19
#define MPU6050_REG_CONFIG 0x1A
#define MPU6050_REG_GYRO_CONFIG 0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_TEMP_OUT_H 0x41
#define MPU6050_REG_GYRO_XOUT_H 0x43
#define MPU6050_REG_WHO_AM_I 0x75

typedef struct ImuData {
	// Euler angles from Madgwick sensor fusion
	float roll_deg;
	float pitch_deg;
	float yaw_deg;

	// Quaternion from Madgwick filter
	float q0;
	float q1;
	float q2;
	float q3;

	// Raw sensor data
	float accel_x_ms2, accel_y_ms2, accel_z_ms2;  // m/s² in body frame
	float gyro_x_rads, gyro_y_rads, gyro_z_rads;  // rad/s in body frame
	float temp_c;                                  // Temperature in Celsius

	// Filter performance
	float filter_rate_hz;   // Measured Madgwick update rate
	uint32_t filter_exec_us; // Last filter execution time

	// Timing
	uint32_t timestamp_ms;
	uint8_t valid;  // 1 if data is valid, 0 if read failed
} ImuData;

bool imu_init(void);
bool imu_read(ImuData *imu);
// Re-run stationary calibration at runtime. Returns true on success.
bool imu_recalibrate(void);