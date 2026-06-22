# Phase 4.5: Manual Pose Dynamic Occupancy Grid Test Instructions

## 1. Overview
Phase 4.5 is designed to validate the **Dynamic Occupancy Grid** mapping logic by isolating it from IMU-based odometry. Instead of the robot updating its position automatically via the MPU6050, you manually command the robot's pose in the world frame. This ensures that any mapping errors are due to the grid algorithm itself rather than sensor drift or IMU noise.

---

## 2. Getting Started

### Step 1: Put the Robot in Manual Pose Mode
To ensure the robot doesn't overwrite your manual updates with IMU data, send the following command via the Web or Android console:
`MANUAL_POSE_MODE`

*   **Firmware Response:** `mapping mode: MANUAL_POSE` (Log) and `MODE,DYNAMIC_MANUAL_POSE,MANUAL` (Telemetry).

### Step 2: Clear the Map
Start with a fresh grid:
`MAP_CLEAR`

---

## 3. Command Reference

### Standard Pose Commands
| Command | Action | Example |
| :--- | :--- | :--- |
| `POSE_RESET` | Sets X=0, Y=0, Yaw=0 | `POSE_RESET` |
| `POSE_SET,x,y,yaw` | Sets absolute world coordinates (meters, degrees) | `POSE_SET,0.5,0.0,90.0` |
| `POSE_MOVE,dx,dy,dyaw` | Moves relative to *local* frame (forward, left, rotate) | `POSE_MOVE,0.2,0.0,0.0` |

### Quick Aliases (Buttons in UI)
*   `MOVE_FWD_20CM`: Moves robot +20cm forward (+X local).
*   `MOVE_BACK_20CM`: Moves robot -20cm backward (-X local).
*   `MOVE_LEFT_20CM`: Moves robot +20cm left (+Y local).
*   `MOVE_RIGHT_20CM`: Moves robot -20cm right (-Y local).
*   `ROTATE_LEFT_90`: Rotates 90° counter-clockwise.
*   `ROTATE_RIGHT_90`: Rotates 90° clockwise.

---

## 4. UI Interface Guide

### Web Application (`LidarMapping`)
1.  **Manual Pose Buttons**: Found in the "Occupancy Grid" tab under the standard grid controls.
2.  **Status Feedback**: The "Mode" card will display **DYNAMIC_MANUAL_POSE**.
3.  **Command Feedback**: Check the **Event Log** (bottom of page). You will see `Command ACK` for success or `Command ERR` for bad formatting/values.
4.  **Marker**: The red circle/arrow on the grid canvas represents the robot's current manual pose.

### Android Application (`LidarVisualizer`)
1.  **Status Header**: Current X, Y, and Yaw are displayed at the top in the `Pose` line.
2.  **Control Panel**: Scroll down to the **Manual Pose Control** section to find buttons for Fwd, Back, Left, Right, and Rotation.
3.  **Console Input**: Use the text field to type manual `POSE_SET` or `POSE_MOVE` commands directly.
4.  **Feedback**: The console will show `> COMMAND` and the resulting `ACK/ERR` from the STM32.

---

## 5. Recommended Test Procedure (The "A-G" Matrix)

| Test | Action | Expected Result |
| :--- | :--- | :--- |
| **A. Static Baseline** | Robot at (0,0,0). Map a small area. | Objects appear at correct distances. |
| **B. Forward Move** | Physically move robot 20cm forward. Press **Fwd 20cm**. | Map remains aligned; old objects don't "smear". |
| **C. Reverse Move** | Physically move robot 20cm back. Press **Back 20cm**. | Robot returns to (0,0,0) in UI; map stays consistent. |
| **D. Strafe Move** | Physically move robot 20cm left. Press **Left 20cm**. | Robot shifts on Y axis; map alignment holds. |
| **E. 90° Rotation** | Physically rotate 90° CCW. Press **Rot L 90**. | Map rotates in sync; world objects remain stationary. |
| **F. Complex Path** | Move +20cm, Rotate +90°, Move +20cm. | Robot should be at (0.2, 0.2, 90). |
| **G. Map Reset** | Press **Clear Map** and **Reset Pose**. | Grid wiped; robot returned to origin. |

---

## 6. Understanding Responses
*   **`ACK,POSE_MOVE,0.200,0.000,0.0`**: The firmware accepted the move and successfully updated the internal `robotPose`.
*   **`ERR,POSE_CMD,BAD_FORMAT`**: You missed a comma or typed the command wrong.
*   **`ERR,POSE_CMD,INVALID_VALUE`**: You sent something like `POSE_SET,NaN,0,0` or a value that caused a calculation overflow.
