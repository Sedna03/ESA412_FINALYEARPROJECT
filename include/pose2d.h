#pragma once

#include <stdint.h>

typedef struct Pose2D {
	float x_m;
	float y_m;
	float yaw_rad;
} Pose2D;

void pose2d_reset(Pose2D *pose);
void pose2d_set(Pose2D *pose, float x_m, float y_m, float yaw_rad);
void pose2d_move_relative(Pose2D *pose, float forward_m, float strafe_m, float yaw_delta_rad);