package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionPortal.StreamFormat;
import org.firstinspires.ftc.vision.VisionPortal.Builder;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor; // not used in demo, but shows coexistence ability
import org.firstinspires.ftc.teamcode.vision.BallAlignProcessor;

@TeleOp(name="Ball Align Demo")
public class BallAlignOpMode extends LinearOpMode {
    private VisionPortal portal;
    private BallAlignProcessor proc;

    @Override public void runOpMode() {
        // Build VisionPortal with your webcam + our processor
        proc = new BallAlignProcessor();

        Builder b = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(proc)
                .setStreamFormat(StreamFormat.YUY2);   // lighter on CPU

        // Optional: start at 320x240 for speed (SDK will pick nearest supported)
        b.setCameraResolution(new android.util.Size(320, 240));

        portal = b.build();

        telemetry.addLine("Ball Align ready"); telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            BallAlignProcessor.Result r = proc.get();
            if (r.hasBall) {
                telemetry.addData("dxPx", r.dxPx);
                telemetry.addData("aligned", r.aligned);
                telemetry.addData("rPx", r.rPx);
            } else telemetry.addLine("No ball");
            telemetry.update();
        }
        if (portal != null) portal.close();
    }
}
