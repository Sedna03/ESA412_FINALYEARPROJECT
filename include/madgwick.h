#pragma once

#include <stdint.h>

// ============================================================================
// MADGWICK AHRS FILTER — IMU-ONLY (6-DOF, No Magnetometer)
// ============================================================================
// Quaternion-based orientation estimation using accelerometer + gyroscope.
// Based on Sebastian Madgwick's gradient descent algorithm.
//
// Usage:
//   madgwick_init(beta)
//   madgwick_update(gx, gy, gz, ax, ay, az, dt)
//   madgwick_get_euler(&roll, &pitch, &yaw)
//   madgwick_get_quaternion(&q0, &q1, &q2, &q3)
// ============================================================================

// Initialize filter state. Beta controls convergence speed vs noise tradeoff.
// Typical values: 0.01 (slow, smooth) to 0.5 (fast, noisy).
// Recommended starting value: 0.1
void madgwick_init(float beta);

// Reset quaternion to identity (no rotation).
void madgwick_reset(void);

// Update filter with 6-DOF IMU data.
//   gx, gy, gz: gyroscope in rad/s (body frame)
//   ax, ay, az: accelerometer in m/s² or g (magnitude is normalized internally)
//   dt: time step in seconds since last update
void madgwick_update(float gx, float gy, float gz,
                     float ax, float ay, float az,
                     float dt);

// Set the beta parameter at runtime (for tuning).
void madgwick_set_beta(float beta);

// Get current beta value.
float madgwick_get_beta(void);

// Extract Euler angles from current quaternion state.
//   roll_deg:  rotation about X (body forward axis)
//   pitch_deg: rotation about Y (body right axis)
//   yaw_deg:   rotation about Z (body down axis)
void madgwick_get_euler(float *roll_deg, float *pitch_deg, float *yaw_deg);

// Extract raw quaternion state.
void madgwick_get_quaternion(float *q0, float *q1, float *q2, float *q3);

// Get total number of filter updates performed.
uint32_t madgwick_get_update_count(void);

// Get the measured update rate (Hz), computed over last 1s window.
float madgwick_get_update_rate_hz(void);

// Get the last filter execution time in microseconds.
uint32_t madgwick_get_last_exec_us(void);
