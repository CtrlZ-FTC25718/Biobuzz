package org.firstinspires.ftc.teamcode.shaping;

import com.acmerobotics.dashboard.canvas.Canvas;

import java.util.List;
import java.util.Locale;

/**
 * Draws a whole run on FTC Dashboard's Field view, with the detected shots marked, so they can be
 * checked by eye. Grey is the measured velocity, blue its average, orange bands are the shots.
 */
class ShotChart {
    // The Field view is 576 units wide and high at this scale, with (0, 0) in the middle
    private static final double SCALE = 0.25;
    private static final double LEFT = -235, RIGHT = 280, BOTTOM = -250, TOP = 190;
    private static final double STEP = 0.01;

    private final Canvas canvas;
    private final ShooterRun run;
    private final double minVelocity, maxVelocity;

    static void draw(Canvas canvas, ShooterRun run, List<ShooterRun.Shot> shots) {
        new ShotChart(canvas, run).draw(shots);
    }

    private ShotChart(Canvas canvas, ShooterRun run) {
        this.canvas = canvas;
        this.run = run;
        double min = run.target, max = run.target;
        for (double t = 0; t <= run.duration(); t += STEP) {
            min = Math.min(min, run.velocityAt(t));
            max = Math.max(max, run.velocityAt(t));
        }
        minVelocity = Math.floor(min / 50) * 50;
        maxVelocity = Math.ceil((max + 1) / 50) * 50;
    }

    private void draw(List<ShooterRun.Shot> shots) {
        canvas.setRotation(-Math.PI / 2); // Makes x point right and y point up
        canvas.setScale(SCALE, SCALE);
        canvas.setFill("#ffffff").fillRect(-288, -288, 576, 576);

        canvas.setFill("#ffd9a0");
        for (ShooterRun.Shot shot : shots) {
            canvas.fillRect(x(shot.startTime), BOTTOM, x(shot.endTime) - x(shot.startTime), TOP - BOTTOM);
        }

        canvas.setStrokeWidth(1).setStroke("#dddddd").setFill("#444444");
        double velocityStep = maxVelocity - minVelocity > 500 ? 100 : 50;
        for (double v = minVelocity; v <= maxVelocity; v += velocityStep) {
            canvas.strokeLine(LEFT, y(v), RIGHT, y(v));
            text(String.format(Locale.US, "%.0f", v), LEFT - 45, y(v) - 5);
        }
        for (int i = 0; i * 0.5 <= run.duration() + 0.01; i++) {
            canvas.strokeLine(x(i * 0.5), BOTTOM, x(i * 0.5), TOP);
            text(String.format(Locale.US, "%.1fs", i * 0.5), x(i * 0.5) - 12, BOTTOM - 20);
        }

        canvas.setStroke("#2e9e3f").setFill("#2e9e3f");
        canvas.strokeLine(LEFT, y(run.target), RIGHT, y(run.target));
        canvas.strokeLine(x(run.feedStart), BOTTOM, x(run.feedStart), TOP);
        text("feeder on", x(run.feedStart) - 68, BOTTOM + 6);

        plot("#aaaaaa", 1, false);
        plot("#1558d6", 2, true);

        // One row per label so that close shots stay readable
        canvas.setFill("#b35900").setStroke("#b35900").setStrokeWidth(1);
        for (int i = 0; i < shots.size(); i++) {
            ShooterRun.Shot shot = shots.get(i);
            double labelY = TOP + 72 - i * 20;
            canvas.strokeLine(x(shot.time()), TOP, x(shot.time()), labelY);
            text(String.format(Locale.US, "%d: %.2fs, %.0f", i + 1, shot.time(), shot.velocity),
                    Math.min(x(shot.time()) + 4, RIGHT - 110), labelY);
        }
        if (shots.isEmpty()) text("No shots found", LEFT, TOP + 20);
    }

    private void plot(String color, int width, boolean averaged) {
        int n = (int) (run.duration() / STEP) + 1;
        double[] xs = new double[n], ys = new double[n];
        for (int i = 0; i < n; i++) {
            double t = i * STEP;
            xs[i] = x(t);
            ys[i] = y(averaged ? run.averageVelocityAt(t) : run.velocityAt(t));
        }
        canvas.setStroke(color).setStrokeWidth(width).strokePolyline(xs, ys);
    }

    private void text(String text, double x, double y) {
        canvas.fillText(text, x, y, "16px sans-serif", 0, false);
    }

    private double x(double time) {
        return LEFT + (RIGHT - LEFT) * time / run.duration();
    }

    private double y(double velocity) {
        return BOTTOM + (TOP - BOTTOM) * (velocity - minVelocity) / (maxVelocity - minVelocity);
    }
}
