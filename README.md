# FIRST Global Vision 2025 — Team Georgia
Semi-autonomous targeting stack for the Eco Equilibrium challenge: fixed-camera AprilTag pose estimation, Kalman-filtered odometry, PID heading hold (Ki disabled), and an OpenCV ball tracker that guides drivers without taking control.

## Demo Video
- AprilTag auto-aim walkthrough: [AprilTag auto-aim walkthrough](https://drive.google.com/file/d/1YFBZ0s_m2a2wcN4L6VJVLzMSgXKtM4A-/view?usp=sharing)

## Repository Map
- `AprilTag_vision/PoseEstimator/AprilTagLockONTeamNexus.java` — VisionPortal AprilTag pipeline with team/nexus selection and servo auto-aim.
- `AprilTag_vision/PoseEstimator/fgc_vision_onepager.md` — Full technical brief (architecture, Kalman, PID, performance data).
- `Ball tracking/OnBot/BallAlignProcessor.java` — Lightweight Hough-circle + HSV saturation ball detector.
- `Ball tracking/OnBot/BallAlignOpMode.java` — TeleOp demo showing alignment telemetry and HUD overlay.

## AprilTag Aim Assist (servo-based)
1) Requirements: FTC SDK v9.2+, Webcam named `Webcam 1`, horizontal servo `servoHor`, vertical servo `servoVer` (vertical is reversed in code). Uses `FeedingTheFutureGameDatabase` tag library with IDs 100–107.
2) Driver flow:
   - `gamepad2.b` = Blue IDs; `gamepad2.x` = Red IDs. Only matching tags are considered.
   - D-pad left/right cycles visible tags; D-pad down confirms `chosenId`.
   - For IDs with multiple nexus faces, pick offset with D-pad left/up/right (see in-code offset table, `deltaX` in cm).
   - Servos auto-adjust toward bearing/elevation when driver releases right stick; `start` resets selection.
3) Tuning highlights (from one-pager):
   - Fixed camera mount at 45°/132 cm → stable intrinsics (≈30 fps).
   - Kalman fusion (`[x,y,θ,vx,vy,ω]`) + VisionPortal pose keeps drift <3 cm over 150 s.
   - PID heading: `Kp 0.045`, `Ki 0`, `Kd 0.008` to avoid windup-induced oscillation.

## Ball Tracker (tag-free assist)
1) Processor: `BallAlignProcessor` runs HoughCircles on a blurred grayscale frame, then gates candidates with HSV saturation to ignore gray backgrounds. Reports `dxPx` from image center, chosen radius, and an `aligned` latch with a deadband (~2% of frame width).
2) Demo OpMode: `BallAlignOpMode` builds VisionPortal with `StreamFormat.YUY2` and 320×240 resolution for speed, then streams telemetry (`dxPx`, `aligned`, `rPx`). Overlay draws a crosshair and detected circle.
3) Adjustments: tune `HOUGH_*`, `MIN_R/MAX_R`, and `SAT_THRESH` constants for your lighting; larger deadband gives steadier “aligned” latching.
4) Integration tip: processor is VisionPortal-friendly alongside AprilTags—add both processors if you want tag-first, ball-second behavior when tags drop out.

## Field Checklist (recommended)
- Zero IMU on flat ground; lock camera exposure (≈6 ms), gain (≈60), white balance (≈4200 K).
- Verify AprilTag detection at 0.5/1/1.5 m; confirm ball mask on a sample BIODIVERSITY UNIT.
- Select alliance in TeleOp, then nexus offsets before match start; keep `gamepad2.start` as manual override.
- Keep the camera rigid; moving gimbals reintroduce calibration drift seen in 2024.

## Performance Snapshot
- AprilTag detection: 28–30 fps @ 640×480; pose accuracy ±1.8 cm @ 1 m.
- Ball tracker latency: ~35 ms HSV + contour pipeline.
- IMU drift: ~0.08°/s, corrected by tag fixes every few seconds.
- Aim success: 89% first-attempt ECOSYSTEM hits with co-pilot assist (vs. ~54–62% manual/legacy PID).

## Deeper Dive
See `AprilTag_vision/PoseEstimator/fgc_vision_onepager.md` for architecture diagrams, Kalman equations, PID rationale, lesson-learned table, and calibration notes. Use it as the reference when tuning beyond the defaults captured here.
