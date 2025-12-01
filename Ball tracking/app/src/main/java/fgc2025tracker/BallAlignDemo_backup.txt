package fgc2025tracker;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

import nu.pattern.OpenCV;
import org.opencv.core.*;
import org.opencv.highgui.HighGui;
import org.opencv.imgproc.Imgproc;
import org.opencv.videoio.VideoCapture;
import org.opencv.videoio.Videoio;

public class BallAlignDemo {

    private static final boolean IS_MAC = System.getProperty("os.name", "")
            .toLowerCase(Locale.ROOT)
            .contains("mac");

    // --- Tuning knobs ---
    static final int CAM_W = 320, CAM_H = 240;
    static final double HOUGH_DP = 1.2;
    static final int HOUGH_MIN_DIST = 24;
    static final int HOUGH_PARAM1 = 120;   // Canny high
    static final int HOUGH_PARAM2 = 18;    // Accumulator threshold
    static final int MIN_R = 6, MAX_R = 48;
    static final int SAT_THRESH = 60;

    // Load OpenCV native library BEFORE any Mat is constructed
    static {
        OpenCV.loadLocally();
    }

    private static boolean alignedLatched = false;

    public static void main(String[] args) {
        System.out.println("OpenCV " + Core.getVersionString());

        // Create Mats AFTER the native lib is loaded
        Mat gray = new Mat();
        Mat blur = new Mat();
        Mat hsv  = new Mat();
        Mat s    = new Mat();
        Mat satMask = new Mat();
        Mat circles = new Mat();

        HighGui.namedWindow("FGC Ball Align", HighGui.WINDOW_AUTOSIZE);

        VideoCapture cap = (args.length > 0)
                ? new VideoCapture(args[0])
                : tryOpenMacCamera();

        if (!cap.isOpened()) {
            System.err.println("No camera/video. Check Camera permission for Java.");
            return;
        }
        cap.set(Videoio.CAP_PROP_FRAME_WIDTH, CAM_W);
        cap.set(Videoio.CAP_PROP_FRAME_HEIGHT, CAM_H);

        Mat frame = new Mat();
        while (cap.read(frame)) {
            if (frame.empty()) break;

            Imgproc.cvtColor(frame, gray, Imgproc.COLOR_BGR2GRAY);
            Imgproc.GaussianBlur(gray, blur, new Size(5,5), 1.2);

            // HoughCircles writes into 'circles'; no need to recreate it each frame
            Imgproc.HoughCircles(
                    blur, circles, Imgproc.HOUGH_GRADIENT,
                    HOUGH_DP, HOUGH_MIN_DIST, HOUGH_PARAM1, HOUGH_PARAM2, MIN_R, MAX_R
            );

            Imgproc.cvtColor(frame, hsv, Imgproc.COLOR_BGR2HSV);
            Core.extractChannel(hsv, s, 1); // S channel
            Imgproc.threshold(s, satMask, SAT_THRESH, 255, Imgproc.THRESH_BINARY);

            int w = frame.width(), h = frame.height();
            int bestX = -1, bestY = -1, bestR = -1;

            if (circles.cols() > 0) {
                for (int i = 0; i < circles.cols(); i++) {
                    double[] c = circles.get(0, i); // x,y,r
                    if (c == null) continue;
                    int cx = (int)Math.round(c[0]), cy = (int)Math.round(c[1]), cr = (int)Math.round(c[2]);

                    int mx = Math.max(0, Math.min(cx, satMask.cols()-1));
                    int my = Math.max(0, Math.min(cy, satMask.rows()-1));
                    if (satMask.get(my, mx)[0] < 250) continue; // skip gray-ish circles
                    if (cr > bestR) { bestR = cr; bestX = cx; bestY = cy; }
                }
            }

            String status = "NO BALL";
            if (bestX >= 0) {
                int dx = bestX - (w / 2);
                int deadband = Math.max(6, (int)Math.round(0.02 * w));

                boolean alignedNow = Math.abs(dx) <= deadband;
                if (!alignedLatched && alignedNow) alignedLatched = true;
                if (alignedLatched && Math.abs(dx) >= (int)(deadband * 1.5)) alignedLatched = false;

                if (alignedLatched) status = "ALIGNED";
                else if (dx < -deadband) status = "LEFT";
                else if (dx >  deadband) status = "RIGHT";
                else status = "CENTERING";

                Imgproc.circle(frame, new Point(bestX, bestY), bestR, new Scalar(0,255,0), 2);
                Imgproc.circle(frame, new Point(bestX, bestY), 2,     new Scalar(0,0,255), 2);
                Imgproc.putText(frame, String.format("dx=%d px  r=%d px", dx, bestR),
                        new Point(8, 40), Imgproc.FONT_HERSHEY_SIMPLEX, 0.6, new Scalar(255,255,255), 1);
            }

            Imgproc.line(frame, new Point(w/2.0, 0), new Point(w/2.0, h), new Scalar(255,255,255), 1);
            Imgproc.putText(frame, status, new Point(8, 20),
                    Imgproc.FONT_HERSHEY_SIMPLEX, 0.7, new Scalar(255,255,255), 2);

            HighGui.imshow("FGC Ball Align", frame);
            int k = HighGui.waitKey(1);
            if (k == 27 || k == 'q') break;
        }

        cap.release();
        HighGui.destroyAllWindows();
    }

    private static VideoCapture tryOpenMacCamera() {
        if (!IS_MAC) {
            VideoCapture cam = new VideoCapture(0);
            cam.set(Videoio.CAP_PROP_FRAME_WIDTH, CAM_W);
            cam.set(Videoio.CAP_PROP_FRAME_HEIGHT, CAM_H);
            return cam;
        }

        List<MacCameraDiscovery.CameraDevice> devices = MacCameraDiscovery.enumerate();
        if (devices.isEmpty()) {
            System.err.println("Unable to enumerate macOS cameras; refusing to fall back to Continuity.");
            return new VideoCapture();
        }

        for (MacCameraDiscovery.CameraDevice device : devices) {
            if (!device.isBuiltIn()) continue;
            VideoCapture cam = openValidatedMacCapture(device.index());
            if (cam != null) {
                System.out.printf("Using macOS built-in camera '%s' (index %d)%n",
                        device.localizedName(), device.index());
                return cam;
            }
        }

        System.err.println("No usable built-in macOS camera found. Continuity and external cameras are intentionally ignored.");
        return new VideoCapture();
    }

    private static VideoCapture openValidatedMacCapture(int index) {
        VideoCapture cam = new VideoCapture(index, Videoio.CAP_AVFOUNDATION);
        if (!cam.isOpened()) {
            cam.release();
            return null;
        }
        cam.set(Videoio.CAP_PROP_FRAME_WIDTH, CAM_W);
        cam.set(Videoio.CAP_PROP_FRAME_HEIGHT, CAM_H);

        Mat frame = new Mat();
        boolean ok = cam.read(frame) && !frame.empty();
        frame.release();
        if (!ok) {
            cam.release();
            return null;
        }
        return cam;
    }

    private static final class MacCameraDiscovery {
        private static final String SWIFT_SCRIPT = String.join("\n",
                "import AVFoundation",
                "",
                "let deviceTypes: [AVCaptureDevice.DeviceType]",
                "if #available(macOS 14.0, *) {",
                "    deviceTypes = [.builtInWideAngleCamera, .external, .continuityCamera]",
                "} else {",
                "    deviceTypes = [.builtInWideAngleCamera, .externalUnknown]",
                "}",
                "",
                "let session = AVCaptureDevice.DiscoverySession(deviceTypes: deviceTypes, mediaType: .video, position: .unspecified)",
                "for (idx, device) in session.devices.enumerated() {",
                "    print(\"\\(idx)|\\(device.deviceType.rawValue)|\\(device.localizedName)|\\(device.uniqueID)\")",
                "}"
        );

        private static List<CameraDevice> enumerate() {
            Path tempDir = null;
            try {
                tempDir = Files.createTempDirectory("fgc-camera");
                Path scriptPath = tempDir.resolve("list_cameras.swift");
                Files.writeString(scriptPath, SWIFT_SCRIPT, StandardCharsets.UTF_8);
                Path moduleCache = tempDir.resolve("swift-module-cache");
                Files.createDirectories(moduleCache);

                ProcessBuilder pb = new ProcessBuilder("swift",
                        "-module-cache-path", moduleCache.toString(),
                        scriptPath.toString());
                pb.redirectErrorStream(true);
                Process proc = pb.start();

                List<CameraDevice> devices = new ArrayList<>();
                try (BufferedReader reader = new BufferedReader(
                        new InputStreamReader(proc.getInputStream(), StandardCharsets.UTF_8))) {
                    String line;
                    while ((line = reader.readLine()) != null) {
                        CameraDevice parsed = CameraDevice.tryParse(line.trim());
                        if (parsed != null) {
                            devices.add(parsed);
                        } else if (!line.isBlank()) {
                            System.err.println("[camera-discovery] " + line);
                        }
                    }
                }

                int exit = proc.waitFor();
                if (exit != 0) {
                    System.err.println("Swift camera discovery exited with code " + exit);
                    return List.of();
                }

                return devices;
            } catch (IOException | InterruptedException ex) {
                if (ex instanceof InterruptedException) {
                    Thread.currentThread().interrupt();
                }
                System.err.println("Failed to enumerate macOS cameras: " + ex.getMessage());
                return List.of();
            } finally {
                if (tempDir != null) {
                    deleteRecursively(tempDir);
                }
            }
        }

        private static void deleteRecursively(Path root) {
            try (var paths = Files.walk(root)) {
                paths.sorted(Comparator.reverseOrder()).forEach(path -> {
                    try {
                        Files.deleteIfExists(path);
                    } catch (IOException ignored) {
                        // best-effort cleanup
                    }
                });
            } catch (IOException ignored) {
                // ignore
            }
        }

        private record CameraDevice(int index, String deviceType, String localizedName, String uniqueId) {
            private boolean isBuiltIn() {
                String normalized = deviceType.toLowerCase(Locale.ROOT);
                return normalized.contains("built-in");
            }

            private static CameraDevice tryParse(String line) {
                String[] parts = line.split("\\|", 4);
                if (parts.length < 4) return null;
                try {
                    int idx = Integer.parseInt(parts[0]);
                    return new CameraDevice(idx, parts[1], parts[2], parts[3]);
                } catch (NumberFormatException ex) {
                    return null;
                }
            }
        }
    }
}
