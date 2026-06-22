#include "madgwick.h"

#include <Arduino.h>
#include <cmath>

// ============================================================================
// MADGWICK AHRS FILTER — IMU-ONLY IMPLEMENTATION
// ============================================================================
// Reference: Sebastian O.H. Madgwick, "An efficient orientation filter for
//            inertial and inertial/magnetic sensor arrays", 2010.
//
// This implementation uses only gyroscope + accelerometer (6-DOF).
// The gradient descent step corrects gyro drift using the accelerometer
// gravity reference vector.
// ============================================================================

// Quaternion state (unit quaternion representing orientation)
static float q0 = 1.0f;
static float q1 = 0.0f;
static float q2 = 0.0f;
static float q3 = 0.0f;

// Filter gain parameter
static float betaValue = 0.1f;

// Performance tracking
static uint32_t updateCount = 0U;
static uint32_t updateCountWindow = 0U;
static uint32_t windowStartMs = 0U;
static float measuredRateHz = 0.0f;
static uint32_t lastExecUs = 0U;

// Fast inverse square root (Quake III approximation, refined with one Newton step)
static float invSqrt(float x) {
	if (x <= 0.0f) {
		return 0.0f;
	}
	// Use standard library for numerical safety on STM32 with FPU
	return 1.0f / sqrtf(x);
}

void madgwick_init(float beta) {
	betaValue = beta;
	q0 = 1.0f;
	q1 = 0.0f;
	q2 = 0.0f;
	q3 = 0.0f;
	updateCount = 0U;
	updateCountWindow = 0U;
	windowStartMs = millis();
	measuredRateHz = 0.0f;
	lastExecUs = 0U;
}

void madgwick_reset(void) {
	q0 = 1.0f;
	q1 = 0.0f;
	q2 = 0.0f;
	q3 = 0.0f;
	updateCount = 0U;
	updateCountWindow = 0U;
	windowStartMs = millis();
	measuredRateHz = 0.0f;
}

void madgwick_set_beta(float beta) {
	betaValue = beta;
}

float madgwick_get_beta(void) {
	return betaValue;
}

void madgwick_update(float gx, float gy, float gz,
                     float ax, float ay, float az,
                     float dt) {
	const uint32_t startUs = micros();

	// Reject invalid dt
	if (dt <= 0.0f || dt > 1.0f) {
		lastExecUs = micros() - startUs;
		return;
	}

	// Guard against NaN/Inf in inputs
	if (!isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
	    !isfinite(ax) || !isfinite(ay) || !isfinite(az)) {
		lastExecUs = micros() - startUs;
		return;
	}

	float recipNorm;
	float s0, s1, s2, s3;
	float qDot1, qDot2, qDot3, qDot4;
	float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2;
	float _8q1, _8q2;
	float q0q0, q1q1, q2q2, q3q3;

	// Rate of change of quaternion from gyroscope
	qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
	qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
	qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
	qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

	// Compute feedback only if accelerometer measurement valid (avoids NaN in normalization)
	const float accelMagSq = ax * ax + ay * ay + az * az;
	if (accelMagSq > 0.01f) {
		// Normalize accelerometer measurement
		recipNorm = invSqrt(accelMagSq);
		ax *= recipNorm;
		ay *= recipNorm;
		az *= recipNorm;

		// Auxiliary variables to avoid repeated arithmetic
		_2q0 = 2.0f * q0;
		_2q1 = 2.0f * q1;
		_2q2 = 2.0f * q2;
		_2q3 = 2.0f * q3;
		_4q0 = 4.0f * q0;
		_4q1 = 4.0f * q1;
		_4q2 = 4.0f * q2;
		_8q1 = 8.0f * q1;
		_8q2 = 8.0f * q2;
		q0q0 = q0 * q0;
		q1q1 = q1 * q1;
		q2q2 = q2 * q2;
		q3q3 = q3 * q3;

		// Gradient descent corrective step
		// Objective function: f = estimated_gravity - measured_gravity
		// estimated_gravity from quaternion:
		//   [2*(q1*q3 - q0*q2),
		//    2*(q0*q1 + q2*q3),
		//    q0*q0 - q1*q1 - q2*q2 + q3*q3]
		s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
		s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
		s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
		s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

		// Normalize step magnitude
		recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
		if (recipNorm > 0.0f && isfinite(recipNorm)) {
			s0 *= recipNorm;
			s1 *= recipNorm;
			s2 *= recipNorm;
			s3 *= recipNorm;

			// Apply feedback step
			qDot1 -= betaValue * s0;
			qDot2 -= betaValue * s1;
			qDot3 -= betaValue * s2;
			qDot4 -= betaValue * s3;
		}
	}

	// Integrate rate of change of quaternion to yield quaternion
	q0 += qDot1 * dt;
	q1 += qDot2 * dt;
	q2 += qDot3 * dt;
	q3 += qDot4 * dt;

	// Normalize quaternion
	recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
	if (recipNorm > 0.0f && isfinite(recipNorm)) {
		q0 *= recipNorm;
		q1 *= recipNorm;
		q2 *= recipNorm;
		q3 *= recipNorm;
	} else {
		// Recovery: reset to identity if quaternion becomes degenerate
		q0 = 1.0f;
		q1 = 0.0f;
		q2 = 0.0f;
		q3 = 0.0f;
	}

	// Guard against any NaN that slipped through
	if (!isfinite(q0) || !isfinite(q1) || !isfinite(q2) || !isfinite(q3)) {
		q0 = 1.0f;
		q1 = 0.0f;
		q2 = 0.0f;
		q3 = 0.0f;
	}

	// Performance tracking
	++updateCount;
	++updateCountWindow;
	const uint32_t nowMs = millis();
	const uint32_t elapsedMs = nowMs - windowStartMs;
	if (elapsedMs >= 1000U) {
		measuredRateHz = static_cast<float>(updateCountWindow) * 1000.0f / static_cast<float>(elapsedMs);
		updateCountWindow = 0U;
		windowStartMs = nowMs;
	}

	lastExecUs = micros() - startUs;
}

void madgwick_get_euler(float *roll_deg, float *pitch_deg, float *yaw_deg) {
	if (roll_deg == nullptr || pitch_deg == nullptr || yaw_deg == nullptr) {
		return;
	}

	// Convert quaternion to Euler angles (ZYX convention)
	// Roll (X-axis rotation)
	const float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
	const float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
	*roll_deg = atan2f(sinr_cosp, cosr_cosp) * (180.0f / PI);

	// Pitch (Y-axis rotation)
	float sinp = 2.0f * (q0 * q2 - q3 * q1);
	// Clamp to [-1, 1] to avoid NaN from asinf
	if (sinp > 1.0f) {
		sinp = 1.0f;
	} else if (sinp < -1.0f) {
		sinp = -1.0f;
	}
	*pitch_deg = asinf(sinp) * (180.0f / PI);

	// Yaw (Z-axis rotation)
	const float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
	const float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
	*yaw_deg = atan2f(siny_cosp, cosy_cosp) * (180.0f / PI);
}

void madgwick_get_quaternion(float *q0_out, float *q1_out, float *q2_out, float *q3_out) {
	if (q0_out != nullptr) *q0_out = q0;
	if (q1_out != nullptr) *q1_out = q1;
	if (q2_out != nullptr) *q2_out = q2;
	if (q3_out != nullptr) *q3_out = q3;
}

uint32_t madgwick_get_update_count(void) {
	return updateCount;
}

float madgwick_get_update_rate_hz(void) {
	return measuredRateHz;
}

uint32_t madgwick_get_last_exec_us(void) {
	return lastExecUs;
}
