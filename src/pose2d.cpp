#include "pose2d.h"

#include <cmath>

void pose2d_reset(Pose2D *pose) {
	if (pose == nullptr) {
		return;
	}

	pose->x_m = 0.0f;
	pose->y_m = 0.0f;
	pose->yaw_rad = 0.0f;
}

void pose2d_set(Pose2D *pose, float x_m, float y_m, float yaw_rad) {
	if (pose == nullptr) {
		return;
	}

	pose->x_m = x_m;
	pose->y_m = y_m;
	pose->yaw_rad = yaw_rad;
}

void pose2d_move_relative(Pose2D *pose, float forward_m, float strafe_m, float yaw_delta_rad) {
	if (pose == nullptr) {
		return;
	}

	const float yaw = pose->yaw_rad;
	const float cosYaw = cosf(yaw);
	const float sinYaw = sinf(yaw);

	pose->x_m += forward_m * cosYaw + strafe_m * sinYaw;
	pose->y_m += forward_m * sinYaw - strafe_m * cosYaw;
	pose->yaw_rad += yaw_delta_rad;
}