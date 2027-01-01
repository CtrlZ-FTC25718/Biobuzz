package org.firstinspires.ftc.teamcode.test;

import android.os.Environment;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.shooter.Turret;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Moves the turret with irregular powers for DURATION seconds, logs it to FIRST/data/TurretSysID.csv, and then fits
 * <p>
 *   acceleration = -a1 * velocity - a0 * position + b0 * power + c
 */
@TeleOp(name = "Turret Linear SysID")
public class TurretSysID extends OpMode {
    private static final double SAMPLE_SECONDS = 0.02;
    private static final double DURATION = 60.0;

    private Turret turret;
    private TurretExcitation excitation;
    private BufferedWriter writer;

    private static final int TIME = 0, POSITION = 1, POWER = 4; // Columns of data
    private final List<double[]> data = new ArrayList<>(); // Time, position, state, error, power, velocity
    private long startTime, lastSample; // Nanoseconds
    private boolean complete = false;
    private String error = "";
    private double a1, a0, b0, c;

    @Override
    public void init() {
        turret = new Turret(hardwareMap, telemetry, null, 0);
        turret.setStartPosition(0);
        excitation = new TurretExcitation(0.20, 10, 40);
        turret.setCommand(0.0);

        telemetry.addLine("Turret SysID Ready");
        telemetry.update();
    }

    @Override
    public void start() {
        try {
            openFile();
            data.clear();
            startTime = lastSample = System.nanoTime();
            excitation.reset();
        } catch (IOException e) {
            error = e.getMessage();
            complete = true;
        }
    }

    private void openFile() throws IOException {
        File folder = new File(Environment.getExternalStorageDirectory(), "FIRST/data");
        if (!folder.exists() && !folder.mkdirs()) throw new IOException("Cannot create directory");
        writer = new BufferedWriter(new FileWriter(new File(folder, "TurretSysID.csv"), false));
        writer.write("Time,Position,State,Error,Command,Velocity");
        writer.newLine();
        writer.flush();
    }

    @Override
    public void loop() {
        if (complete) {
            showResults();
            return;
        }
        long now = System.nanoTime();
        double time = (now - startTime) / 1e9;
        if (time >= DURATION) {
            finish();
            return;
        }
        if ((now - lastSample) / 1e9 < SAMPLE_SECONDS) return;

        double[] sample = takeSample(time);
        data.add(sample);
        try {
            writeSample(sample);
        } catch (IOException e) {
            error = "CSV Write Error: " + e.getMessage();
            finish();
            return;
        }
        lastSample = now;
        showSample(sample);
    }

    @Override
    public void stop() {
        turret.setCommand(0.0);
        try {
            if (writer != null) writer.close();
        } catch (IOException ignored) { }
    }

    // ---- Samples

    private double[] takeSample(double time) {
        double power = excitation.next();
        turret.setCommand(power);
        double state = turret.getState();
        double stateError = 0 - state;
        double position = 0 - stateError;
        double velocity = 0;
        if (!data.isEmpty()) {
            double[] last = data.get(data.size() - 1);
            position = last[POSITION] + wrap(position - wrap(last[POSITION])); // Without jumps at half a turn
            double dt = time - last[TIME];
            if (dt > 0) velocity = (position - last[POSITION]) / dt;
        }
        return new double[]{time, position, state, stateError, power, velocity};
    }

    private void writeSample(double[] s) throws IOException {
        writer.write(String.format(Locale.US, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f", s[0], s[1], s[2], s[3], s[4], s[5]));
        writer.newLine();
        writer.flush();
    }

    private void showSample(double[] sample) {
        telemetry.addData("Time", "%.2f / %.1f", sample[TIME], DURATION);
        telemetry.addData("Samples", data.size());
        telemetry.addData("Position", "%.4f", sample[POSITION]);
        telemetry.addData("Velocity", "%.4f", sample[5]);
        telemetry.addData("Input", "%.3f", sample[POWER]);
        telemetry.update();
    }

    private double wrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    // ---- Results

    private void finish() {
        turret.setCommand(0.0);
        try {
            if (writer != null) {
                writer.close();
                writer = null;
            }
            double[] fit = identify();
            a1 = fit[0];
            a0 = fit[1];
            b0 = fit[2];
            c = fit[3];
        } catch (Exception e) {
            error = e.getMessage();
        }
        complete = true;
        showResults();
    }

    private void showResults() {
        if (error.isEmpty()) {
            double frequency = a0 > 0 ? Math.sqrt(a0) : Double.NaN;
            double damping = a0 > 0 ? a1 / (2 * frequency) : Double.NaN;
            telemetry.addLine("SYSTEM IDENTIFICATION COMPLETE");
            telemetry.addData("a1", "%.6f", a1);
            telemetry.addData("a0", "%.6f", a0);
            telemetry.addData("b0", "%.6f", b0);
            telemetry.addData("c", "%.6f", c);
            telemetry.addData("Natural Frequency", "%.4f", frequency);
            telemetry.addData("Damping Ratio", "%.4f", damping);
        } else {
            telemetry.addLine("SYSTEM IDENTIFICATION FAILED");
            telemetry.addData("Error", error);
        }
        telemetry.addData("Samples", data.size());
        telemetry.addData("CSV", "/sdcard/FIRST/data/TurretSysID.csv");
        telemetry.update();
    }

    // ---- Least squares fit, by QR decomposition

    /** @return a1, a0, b0 and c */
    private double[] identify() {
        int rows = data.size() - 2;
        if (rows < 6) throw new IllegalStateException("Insufficient data");
        double[][] columns = new double[4][rows]; // Velocity, position, power and 1
        double[] accelerations = new double[rows];
        fillRows(columns, accelerations);

        double[] scale = normalize(columns);
        double[][] r = orthogonalize(columns);
        return solve(columns, r, scale, accelerations);
    }

    private void fillRows(double[][] columns, double[] accelerations) {
        for (int i = 0; i < accelerations.length; i++) {
            double[] last = data.get(i), now = data.get(i + 1), next = data.get(i + 2);
            double dt1 = now[TIME] - last[TIME], dt2 = next[TIME] - now[TIME];
            if (dt1 <= 0 || dt2 <= 0) throw new IllegalStateException("Invalid sampling");
            double velocityBefore = (now[POSITION] - last[POSITION]) / dt1;
            double velocityAfter = (next[POSITION] - now[POSITION]) / dt2;

            accelerations[i] = 2 * (velocityAfter - velocityBefore) / (dt1 + dt2);
            columns[0][i] = -((next[POSITION] - last[POSITION]) / (dt1 + dt2));
            columns[1][i] = -now[POSITION];
            columns[2][i] = now[POWER];
            columns[3][i] = 1.0;
        }
    }

    /** Scales each column to length 1. @return The lengths before */
    private static double[] normalize(double[][] columns) {
        double[] scale = new double[columns.length];
        for (int j = 0; j < columns.length; j++) {
            scale[j] = Math.sqrt(dot(columns[j], columns[j]));
            if (scale[j] < 1e-12) throw new IllegalStateException("Insufficient excitation in column " + j);
            divide(columns[j], scale[j]);
        }
        return scale;
    }

    /** Turns the columns into Q, by modified Gram-Schmidt. @return R */
    private static double[][] orthogonalize(double[][] q) {
        double[][] r = new double[q.length][q.length];
        for (int j = 0; j < q.length; j++) {
            for (int pass = 0; pass < 2; pass++) { // The second pass removes rounding errors
                for (int k = 0; k < j; k++) {
                    double part = dot(q[k], q[j]);
                    r[k][j] += part;
                    for (int i = 0; i < q[j].length; i++) q[j][i] -= part * q[k][i];
                }
            }
            r[j][j] = Math.sqrt(dot(q[j], q[j]));
            if (r[j][j] < 1e-8) throw new IllegalStateException("Regression matrix rank deficient");
            divide(q[j], r[j][j]);
        }
        return r;
    }

    private static double[] solve(double[][] q, double[][] r, double[] scale, double[] y) {
        double[] fit = new double[q.length];
        for (int j = 0; j < q.length; j++) fit[j] = dot(q[j], y);
        for (int i = q.length - 1; i >= 0; i--) {
            for (int j = i + 1; j < q.length; j++) fit[i] -= r[i][j] * fit[j];
            fit[i] /= r[i][i];
            fit[i] /= scale[i];
        }
        return fit;
    }

    private static double dot(double[] a, double[] b) {
        double sum = 0;
        for (int i = 0; i < a.length; i++) sum += a[i] * b[i];
        return sum;
    }

    private static void divide(double[] column, double by) {
        for (int i = 0; i < column.length; i++) column[i] /= by;
    }
}
