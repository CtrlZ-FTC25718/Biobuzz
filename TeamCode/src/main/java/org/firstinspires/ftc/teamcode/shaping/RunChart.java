package org.firstinspires.ftc.teamcode.shaping;

import com.acmerobotics.dashboard.canvas.Canvas;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Draws velocity over a whole run on FTC Dashboard's Field view. */
class RunChart {
    // The Field view is 576 units wide and high at this scale, with (0, 0) in the middle
    private static final double SCALE = 0.25;
    private static final double LEFT = -235, RIGHT = 280, BOTTOM = -250, TOP = 240;
    private static final double STEP = 0.01;

    private final Canvas canvas;
    private final double duration, minVelocity, maxVelocity;

    /** See {@link ShapingRig#drawChart}. */
    static void draw(Canvas canvas, List<ShooterRun> runs, ShooterRun main, String mainName,
                     ShooterRun baseline) {
        List<ShooterRun> all = new ArrayList<>(runs);
        if (baseline != null) all.add(baseline);
        RunChart chart = new RunChart(canvas, main.duration(), all);

        chart.drawAxes();
        for (ShooterRun run : runs) chart.plot(run, "#bbbbbb", 1, false);
        chart.drawMarkers(main);
        if (baseline != null) chart.plot(baseline, "#e07b00", 2, true);
        chart.plot(main, "#1558d6", 2, true);

        chart.text(mainName, LEFT, "#1558d6");
        chart.text("each run", LEFT + 130, "#888888");
        chart.text("target", LEFT + 220, "#2e9e3f");
        if (baseline != null) chart.text("baseline", LEFT + 300, "#e07b00");
    }

    private RunChart(Canvas canvas, double duration, List<ShooterRun> runs) {
        this.canvas = canvas;
        this.duration = duration;
        double min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        for (ShooterRun run : runs) {
            min = Math.min(min, run.target);
            max = Math.max(max, run.target);
            for (double t = 0; t <= duration; t += STEP) {
                min = Math.min(min, run.velocityAt(t));
                max = Math.max(max, run.velocityAt(t));
            }
        }
        minVelocity = Math.floor(min / 50) * 50;
        maxVelocity = Math.ceil((max + 1) / 50) * 50;
    }

    private void drawAxes() {
        canvas.setRotation(-Math.PI / 2); // Makes x point right and y point up
        canvas.setScale(SCALE, SCALE);
        canvas.setFill("#ffffff").fillRect(-288, -288, 576, 576);

        canvas.setStrokeWidth(1).setStroke("#dddddd").setFill("#444444");
        double velocityStep = maxVelocity - minVelocity > 500 ? 100 : 50;
        for (double v = minVelocity; v <= maxVelocity; v += velocityStep) {
            canvas.strokeLine(LEFT, y(v), RIGHT, y(v));
            text(String.format(Locale.US, "%.0f", v), LEFT - 45, y(v) - 5);
        }
        for (int i = 0; i * 0.5 <= duration + 0.01; i++) {
            canvas.strokeLine(x(i * 0.5), BOTTOM, x(i * 0.5), TOP);
            text(String.format(Locale.US, "%.1fs", i * 0.5), x(i * 0.5) - 12, BOTTOM - 20);
        }
    }

    private void drawMarkers(ShooterRun run) {
        canvas.setStrokeWidth(1).setStroke("#2e9e3f").setFill("#2e9e3f");
        canvas.strokeLine(LEFT, y(run.target), RIGHT, y(run.target));
        canvas.setStroke("#444444").setFill("#444444");
        canvas.strokeLine(x(run.feedStart), BOTTOM, x(run.feedStart), TOP);
        text("feeder on", x(run.feedStart) + 4, BOTTOM + 6);
    }

    private void plot(ShooterRun run, String color, int width, boolean smooth) {
        int n = (int) (duration / STEP) + 1;
        double[] xs = new double[n], ys = new double[n];
        for (int i = 0; i < n; i++) {
            double t = i * STEP;
            xs[i] = x(t);
            ys[i] = y(smooth ? run.averageVelocityAt(t) : run.velocityAt(t));
        }
        canvas.setStroke(color).setStrokeWidth(width).strokePolyline(xs, ys);
    }

    /** Legend entry above the chart. */
    private void text(String text, double x, String color) {
        canvas.setFill(color);
        text(text, x, TOP + 14);
    }

    private void text(String text, double x, double y) {
        canvas.fillText(text, x, y, "16px sans-serif", 0, false);
    }

    private double x(double time) {
        return LEFT + (RIGHT - LEFT) * time / duration;
    }

    private double y(double velocity) {
        return BOTTOM + (TOP - BOTTOM) * (velocity - minVelocity) / (maxVelocity - minVelocity);
    }
}
