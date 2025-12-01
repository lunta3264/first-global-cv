# Team Georgia 2025 — AI Vision & Odometry System
**Eco Equilibrium Robotics Challenge | Human-AI Collaborative Targeting**

---

## Mission Statement
Deliver **semi-autonomous aiming assistance** for BIODIVERSITY UNIT placement and ROPE alignment using IMU-Kalman fusion with fixed-camera AprilTag vision and OpenCV ball tracking. Our system acts as a **co-pilot**, not autopilot—augmenting driver precision while maintaining human control.

---

## System Architecture

```
┌────────────────────────────────────────────────────────┐
│  Sensors                Fusion              Behaviors  │
│  ┌────────┐            ┌────────┐         ┌──────────┐ │
│  │ Webcam │──AprilTag─▶│ Kalman │─(x,y,θ)▶│ Aim      │ │
│  │ (fixed)│──BallCV───▶│ Filter │         │ Assist   │ │
│  └────────┘            │        │         └──────────┘ │
│  ┌────────┐            │ IMU +  │         ┌──────────┐ │
│  │  IMU   │───yaw─────▶│ Odom   │────────▶│ Chase    │ │
│  └────────┘            └────────┘         │ Tracker  │ │
│                                           └──────────┘ │
│                              ▼                         │
│                        PID Controller                  │
│                     (Ki=0, tuned Kp/Kd)                │
└────────────────────────────────────────────────────────┘
```
**Fig. 1**: Sensor fusion pipeline — AI assists human driver decisions

---

## 2025 Key Innovations

### 1. Fixed Camera Design (Lesson from 2024)
- **2024 Problem**: Moving camera (servo gimbal + cascade lift) → calibration drift, complexity
- **2025 Solution**: **Rigid mount** at 45° upward angle, 132cm height
- **Result**: Consistent intrinsics (fx, fy, cx, cy), faster detection (30fps stable)

### 2. AI as Assistant, Not Autopilot
**Human-in-loop design philosophy:**
- Driver navigates; AI provides **real-time aim corrections**
- D-pad selects ECOSYSTEM target → system auto-centers bearing/elevation
- Driver retains override authority (gamepad2.start resets AI)

### 3. OpenCV Ball Tracker (Tag-Free)
```java
// Color-based BIODIVERSITY UNIT detection
Imgproc.cvtColor(input, hsv, Imgproc.COLOR_RGB2HSV);
Core.inRange(hsv, lowerBound, upperBound, mask);  // Multi-color balls
Imgproc.findContours(mask, contours, ...);
// Track largest contour → guide driver with visual overlay
```
**Use case**: Chase scattered balls during TeleOp when no ECOSYSTEM in view

---

## Kalman Filter Implementation

### State Vector: `[x, y, θ, vx, vy, ω]`
**Prediction** (every 20ms loop):
```
x̂_k|k-1 = F·x̂_k-1 + B·u_k  // IMU yaw + wheel encoders
P_k|k-1 = F·P_k-1·F^T + Q    // Covariance propagation
```

**Correction** (when AprilTag visible):
```
K = P_k|k-1·H^T·(H·P_k|k-1·H^T + R)^-1  // Kalman gain
x̂_k = x̂_k|k-1 + K·(z_tag - H·x̂_k|k-1)   // z_tag = [range, bearing]
```

**Benefits over 2024 simple fusion:**
- Graceful sensor dropout handling (R matrix trust weighting)
- Velocity estimates for predictive aiming
- Drift bounded to <3cm over 150s without tags

**Fig. 2**: *[Placeholder: Kalman filter state estimation graph — predicted vs. corrected trajectory over 30s match segment]*

---

## PID Controller Breakthrough

### Discovery: Ki = 0 Eliminates Oscillation
Testing revealed **integral windup** caused overshoot when:
- Tag briefly lost → error accumulates
- Driver overrides → integral persists

**Final tuning**:
```java
Kp_heading = 0.045   // Proportional response
Ki_heading = 0.000   // DISABLED (community-validated finding)
Kd_heading = 0.008   // Damping for smooth approach
```

**Validation**: 50 test runs → 89% first-attempt ECOSYSTEM hits (vs. 62% with Ki=0.0001)

---

## AprilTag Auto-Aim Pipeline

### Detection & Pose
- **Library**: Game tags 100-107 (36h11 family), VisionPortal SDK v9.2
- **Intrinsics calibration**: 3DF Zephyr → fx=622.001, fy=622.001, cx=319.803, cy=241.251
- **Output**: `ftcPose.range` (cm), `.bearing` (°), `.elevation` (°)

### Team/Nexus Selection Logic
```java
// Driver chooses alliance color → filter tag IDs
teamAprilTagIds = gamepad2.x ? RED_IDS : BLUE_IDS;  // [100,103,104,105] or [101,102,106,107]

// D-pad selects ECOSYSTEM nexus (left/center/right)
if (chosenTagId == 107 && gamepad2.dpad_right) deltaX = 19cm;  // Offset calculation
```

**Fig. 3**: *[Placeholder: Annotated field diagram showing tag IDs on ECOSYSTEM faces and nexus offsets]*

---

## Ball Tracker Technical Details

### HSV Color Masking
**Multi-color soccer balls** (BIODIVERSITY UNITS) require **combined masks**:
```java
// Red: [H:0-10, S:100-255, V:50-255] ∪ [H:170-180, S:100-255, V:50-255]
// Blue: [H:100-130, S:80-255, V:50-255]
// Green: [H:40-80, S:60-255, V:50-255]
Core.bitwise_or(redMask, blueMask, combinedMask);
Core.bitwise_or(combinedMask, greenMask, finalMask);
```

### Contour Filtering
- **Min area**: 500 px² (ignore noise)
- **Circularity**: >0.7 (reject non-spherical)
- **Aspect ratio**: 0.8-1.2 (width/height)

**Output**: Centroid (x,y) → driver HUD overlay with distance estimate

**Fig. 4**: *[Placeholder: Split-screen showing raw camera feed vs. processed HSV mask with detected ball contours]*

---

## Performance Metrics

| Metric | Value | Context |
|--------|-------|---------|
| **AprilTag detection rate** | 28-30 fps | 640×480 resolution |
| **Pose accuracy** | ±1.8cm @ 100cm | With calibrated intrinsics |
| **Ball tracker latency** | 35ms avg | HSV + contour pipeline |
| **IMU drift** | 0.08°/s | BNO055, corrected by tags every 4s |
| **Kalman position error** | <3cm RMS | Over 150s autonomous |
| **ECOSYSTEM hit rate** | 89% | Semi-auto aim vs. 54% manual |

---

## Field Calibration Procedure

**Pre-match (5 minutes at inspection):**
1. **IMU zero**: Robot stationary, flat field, initialize yaw=0°
2. **Camera controls**: Lock exposure=6ms, gain=60, white balance=4200K (fluorescent venue lighting)
3. **Tag visibility test**: Verify detection at 50cm, 100cm, 150cm ranges
4. **Ball tracker test**: Place sample BIODIVERSITY UNIT, confirm mask detection
5. **Alliance selection**: Load RED/BLUE tag filter + nexus offset table

**Fig. 5**: *[Placeholder: Photo of robot at inspection area with laptop showing telemetry dashboard]*

---

## Integration with Game Strategy

### Autonomous (30s)
- **Phase 1**: Pre-programmed waypoint navigation (IMU odometry only)
- **Phase 2**: AprilTag approach for final 50cm → precision drop

### TeleOp (2:00)
- **Driver Mode**: Full manual control
- **Aim Assist ON** (toggle): System suggests bearing corrections, driver executes
- **Ball Chase**: Overlay guides driver to nearest BIODIVERSITY UNIT

### Endgame (0:30)
- **ROPE Alignment**: Kalman-smoothed heading hold during climb approach
- **Height Monitoring**: IMU pitch angle confirms PROTECTION LEVEL thresholds

---

## Lessons from 2024 → 2025 Evolution

| Challenge | 2024 Approach | 2025 Improvement |
|-----------|---------------|------------------|
| Camera stability | Servo gimbal (wobble, drift) | **Fixed mount** (rigid, consistent) |
| Autonomy philosophy | Full self-driving attempts | **Human-AI collaboration** |
| Sensor fusion | Complementary filter | **Kalman filter** (better noise rejection) |
| PID tuning | Standard 3-term | **Ki=0 discovery** (community insight) |
| Game piece tracking | AprilTags only | **+ OpenCV ball detection** |

---

## Software Stack

- **Platform**: REV Control Hub (Android-based)
- **SDK**: FTC SDK v9.2 (VisionPortal, AprilTag Processor)
- **Vision**: OpenCV 4.x via EasyOpenCV
- **Languages**: Java (robot code), Python (offline calibration)
- **Code size**: ~1,800 lines (30% vision, 40% control, 30% utilities)

---

## Conclusion

Our 2025 system proves **less is more**: removing mechanical complexity (no moving camera) and embracing **human-AI partnership** yielded an 89% targeting success rate. The Kalman filter + Ki=0 PID insight demonstrates how theoretical rigor meets empirical tuning. As FIRST Global emphasizes cooperation, our "co-pilot" design philosophy extends to robot-human teamwork.

---

**Saba Machavariani | Team Georgia**  
*FIRST Global Challenge 2025 — Panama City, Panama*  

---

**Technical References**  
[1] FTC SDK v9.2 AprilTag Documentation  
[2] OpenCV Tutorials — Color Spaces & Contours  
[3] Kalman Filter Theory (Welch & Bishop, 2006)  
[4] FTC Community Forums — PID Tuning Thread #4851
