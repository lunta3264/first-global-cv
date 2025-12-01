package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import global.first.FeedingTheFutureGameDatabase;

import java.util.List;
import java.util.Arrays;
import java.util.stream.Collectors;

@TeleOp(name = "AprilTag Servo Control with Team&Nexus Selection")
public class AprilTagLockONTeamNexus extends LinearOpMode {

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private Servo servoHor;
    private Servo servoVer;
    private Integer chosenId = null;
    private static final double SERVO_STEP = 0.00275;
    private int currentIndex = 0;
    private String teamColor = null;
    private List<Integer> teamAprilTagIds;
    private boolean nexusChoiceMade = false;
    private int deltaX = 0;

    private static final List<Integer> RED_TEAM_IDS = Arrays.asList(101, 102, 106, 107);
    private static final List<Integer> BLUE_TEAM_IDS = Arrays.asList(100, 103, 104, 105);

    @Override
    public void runOpMode() {
        initializeHardware();
        selectTeam();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            while (opModeIsActive()) {
                List<AprilTagDetection> currentDetections = aprilTag.getDetections();
                List<AprilTagDetection> filteredDetections = filterDetectionsByTeam(currentDetections);
                displayDetectedIds(filteredDetections);

                if (chosenId == null) {
                    handleIdSelection(filteredDetections, true);
                } else if (!nexusChoiceMade) {
                    handleNexusChoice();
                } else if (gamepad2.right_stick_y == 0){
                    handleServoAdjustment(filteredDetections);
                } else telemetry.addData("Status", "Waiting for the driver to stop");

                if (gamepad2.start) {
                    chosenId = null;
                    nexusChoiceMade = false;
                    deltaX = 0;
                    telemetry.addData("Status", "Selection reset");
                }

                telemetry.update();
                sleep(50);
            }
        }

        visionPortal.close();
    }

    private void initializeHardware() {
        aprilTag = new AprilTagProcessor.Builder()
            .setTagLibrary(FeedingTheFutureGameDatabase.getFeedingTheFutureTagLibrary())
            .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
            .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        builder.addProcessor(aprilTag);
        visionPortal = builder.build();

        servoHor = hardwareMap.get(Servo.class, "servoHor");
        servoVer = hardwareMap.get(Servo.class, "servoVer");
        servoVer.setDirection(Servo.Direction.REVERSE);
        servoHor.setPosition(0.52);
        servoVer.setPosition(0.77);
    }

    private void selectTeam() {
        telemetry.addData("Instructions", "Press Square for Red team, circle for Blue team");
        telemetry.update();

        while (teamColor == null && !isStopRequested()) {
            if (gamepad2.b) {
                teamColor = "Blue";
                teamAprilTagIds = BLUE_TEAM_IDS;
            } else if (gamepad2.x) {
                teamColor = "Red";
                teamAprilTagIds = RED_TEAM_IDS;
            }
        }
    }

    private List<AprilTagDetection> filterDetectionsByTeam(List<AprilTagDetection> detections) {
        return detections.stream()
                .filter(detection -> teamAprilTagIds.contains(detection.id))
                .collect(Collectors.toList());
    }

    private void displayDetectedIds(List<AprilTagDetection> detections) {
        telemetry.addData("# AprilTags Detected", detections.size());
        for (AprilTagDetection detection : detections) {
            telemetry.addData("Detected ID", detection.id);
        }
    }

    private void handleIdSelection(List<AprilTagDetection> detections, boolean isActive) {
        if (!isActive || detections.isEmpty()) {
            return;
        }

        if (gamepad2.dpad_right) {
            currentIndex = (currentIndex + 1) % detections.size();
        }
        if (gamepad2.dpad_left) {
            currentIndex = (currentIndex - 1 + detections.size()) % detections.size();
        }

        telemetry.addData("Selected ID", detections.get(currentIndex).id);          
        telemetry.addData("Instructions", "Use dpad left/right to cycle, dpad_down to confirm");

        if (gamepad2.dpad_down) {
            chosenId = detections.get(currentIndex).id;
            telemetry.addData("Confirmed ID", chosenId);
        }
    }

    private void handleNexusChoice() {
        telemetry.addData("Choose Nexus", "Press dpad_left, dpad_up, or dpad_right");
        
        if (gamepad2.dpad_left || gamepad2.dpad_up || gamepad2.dpad_right) {
            if (chosenId == 107) {
                if (gamepad2.dpad_right) deltaX = 19;
                else if (gamepad2.dpad_up) deltaX = -19;
                else if (gamepad2.dpad_left) deltaX = -57;
            } else if (chosenId == 106) {
                if (gamepad2.dpad_right) deltaX = 0;
                else if (gamepad2.dpad_up) deltaX = -38;
                else if (gamepad2.dpad_left) deltaX = -76;
            } else if (chosenId == 104) {
                if (gamepad2.dpad_left) deltaX = -19;
                else if (gamepad2.dpad_up) deltaX = 19;
                else if (gamepad2.dpad_right) deltaX = 57;
            } else if (chosenId == 105) {
                if (gamepad2.dpad_left) deltaX = 0;
                else if (gamepad2.dpad_up) deltaX = 38;
                else if (gamepad2.dpad_right) deltaX = 76;
            } else if (Arrays.asList(100, 101, 102, 103).contains(chosenId)) {
                if (gamepad2.dpad_right) deltaX = 38;
                else if (gamepad2.dpad_up) deltaX = 0;
                else if (gamepad2.dpad_left) deltaX = -38;
            }
            nexusChoiceMade = true;
        }
    }

    private void handleServoAdjustment(List<AprilTagDetection> detections) {
        if (chosenId != null && nexusChoiceMade) {
            AprilTagDetection chosenTag = detections.stream()
                    .filter(detection -> detection.id == chosenId)
                    .findFirst()
                    .orElse(null);

            if (chosenTag != null) {
                adjustServos(chosenTag);
                telemetry.addData("Adjusting servos for ID", chosenId);
                telemetry.addData("Elevation", chosenTag.ftcPose.elevation);
                telemetry.addData("Bearing", chosenTag.ftcPose.bearing);
                telemetry.addData("Delta X", deltaX);
            } else {
                telemetry.addData("Chosen ID not detected", chosenId);
            }
        }
    }

    private void adjustServos(AprilTagDetection tag) {
        // Vertical servo adjustment
        if (Math.abs(tag.ftcPose.elevation) > 1) {
            double adjustment = tag.ftcPose.elevation > 0 ? SERVO_STEP : -SERVO_STEP;
            double newPosition = servoVer.getPosition() + adjustment;
            newPosition = Math.min(Math.max(newPosition, 0), 1);
            servoVer.setPosition(newPosition);
            telemetry.addData("Vertical Servo", "Adjusted by " + adjustment);
        }

        // Horizontal servo adjustment
        if (Math.abs(tag.ftcPose.bearing) > 1) {
            double adjustment = tag.ftcPose.bearing > 0 ? -SERVO_STEP : SERVO_STEP;
            double newPosition = servoHor.getPosition() + adjustment;
            newPosition = Math.min(Math.max(newPosition, 0), 1);
            servoHor.setPosition(newPosition);
            telemetry.addData("Horizontal Servo", "Adjusted by " + adjustment);
        }
    }
}