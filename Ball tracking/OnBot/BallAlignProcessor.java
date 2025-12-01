package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.VisionPortal;
import android.graphics.Canvas;
import android.graphics.Paint;

import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;

import java.util.concurrent.atomic.AtomicReference;

public class BallAlignProcessor implements VisionProcessor {

    public static class Result {
        public boolean hasBall;
        public boolean aligned;
        public int dxPx;   // +right / -left from image center
        public int rPx;    // chosen circle radius
        public int imgW, imgH;
    }

    // --- fast & light knobs (match desktop) ---
    private static final double HOUGH_DP=1.2;
    private static final int HOUGH_MIN_DIST=24, HOUGH_PARAM1=120, HOUGH_PARAM2=18;
    private static final int MIN_R=6, MAX_R=48, SAT_THRESH=60;

    private final AtomicReference<Result> latest = new AtomicReference<>(new Result());
    private boolean alignedLatched = false;

    // Reuse Mats to avoid GC
    private Mat gray = new Mat(), blur = new Mat(), hsv = new Mat(), s = new Mat(), satMask = new Mat(), circles = new Mat();

    @Override public void init(int width, int height, VisionPortal.CameraCalibration calibration) { /* mats already allocated */ }

    @Override public Object processFrame(Mat rgb, long captureTimeNanos) {
        Imgproc.cvtColor(rgb, gray, Imgproc.COLOR_RGB2GRAY);
        Imgproc.GaussianBlur(gray, blur, new Size(5,5), 1.2);

        circles.release();
        Imgproc.HoughCircles(blur, circles, Imgproc.HOUGH_GRADIENT,
                HOUGH_DP, HOUGH_MIN_DIST, HOUGH_PARAM1, HOUGH_PARAM2, MIN_R, MAX_R);

        Imgproc.cvtColor(rgb, hsv, Imgproc.COLOR_RGB2HSV);
        Core.extractChannel(hsv, s, 1);                          // S channel
        Imgproc.threshold(s, satMask, SAT_THRESH, 255, Imgproc.THRESH_BINARY);

        int w = rgb.width(), h = rgb.height();
        int bestX=-1, bestY=-1, bestR=-1;

        if (circles.cols() > 0) {
            for (int i=0; i<circles.cols(); i++) {
                double[] c = circles.get(0,i); if (c==null) continue;
                int cx=(int)Math.round(c[0]), cy=(int)Math.round(c[1]), cr=(int)Math.round(c[2]);
                int mx = Math.max(0, Math.min(cx, satMask.cols()-1));
                int my = Math.max(0, Math.min(cy, satMask.rows()-1));
                if (satMask.get(my, mx)[0] < 250) continue;      // skip gray-ish spots
                if (cr > bestR) { bestR=cr; bestX=cx; bestY=cy; }
            }
        }

        Result r = new Result(); r.imgW=w; r.imgH=h; r.rPx=bestR;
        if (bestX >= 0) {
            int dx = bestX - w/2;
            int deadband = Math.max(6, (int)Math.round(0.02 * w));
            boolean alignedNow = Math.abs(dx) <= deadband;
            if (!alignedLatched && alignedNow) alignedLatched = true;
            if (alignedLatched && Math.abs(dx) >= (int)(deadband * 1.5)) alignedLatched = false;

            r.hasBall = true; r.dxPx = dx; r.aligned = alignedLatched;
        }
        latest.set(r);
        return null;
    }

    @Override public void onDrawFrame(Canvas canvas, int onscreenW, int onscreenH,
                                      float scaleBmpToCanvas, float scaleDensity, Object userContext) {
        // crosshair
        Paint p = new Paint(); p.setARGB(255,255,255,255);
        canvas.drawLine(onscreenW/2f, 0, onscreenW/2f, onscreenH, p);

        Result r = latest.get();
        if (r.hasBall) {
            p.setARGB(255,0,255,0); p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(2*scaleDensity);
            float xCanvas = (r.imgW/2f + r.dxPx) * scaleBmpToCanvas;
            canvas.drawCircle(xCanvas, onscreenH/2f, r.rPx * scaleBmpToCanvas, p);
        }
    }

    public Result get() { return latest.get(); }
}
