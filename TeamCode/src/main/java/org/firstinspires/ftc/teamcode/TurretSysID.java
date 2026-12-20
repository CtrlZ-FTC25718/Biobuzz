
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import android.os.Environment;
import java.io.*;
import java.util.*;

@TeleOp(name = "Turret Linear SysID")
public class TurretSysID extends OpMode {

    private static final double DT = 0.02;
    private static final double DURATION = 60.0;
    private static final double REF = 0.0;

    private Turret turret;
    private TurretExcitation excitation;
    private BufferedWriter writer;

    private final ArrayList<double[]> data = new ArrayList<>();

    private long startTime, lastSample;
    private boolean complete = false;
    private String error = "";

    private double a1, a0, b0, c, wn, zeta;

    @Override
    public void init() {
        turret = new Turret(hardwareMap, telemetry, null,0.0);
        turret.setStartPosition(0);
        excitation = new TurretExcitation(0.20, 10, 40);
        turret.setCommand(0.0);

        telemetry.addLine("Turret SysID Ready");
        telemetry.update();
    }

    @Override
    public void start() {
        try {
            File dir = new File(
                    Environment.getExternalStorageDirectory(),
                    "FIRST/data");

            if (!dir.exists() && !dir.mkdirs())
                throw new IOException("Cannot create directory");

            writer = new BufferedWriter(new FileWriter(
                    new File(dir, "TurretSysID.csv"), false));

            writer.write("Time,Position,State,Error,Command,Velocity");
            writer.newLine();
            writer.flush();

            data.clear();
            startTime = lastSample = System.nanoTime();
            excitation.reset();

        } catch (IOException e) {
            error = e.getMessage();
            complete = true;
        }
    }

    private double wrap(double x) {
        while (x > Math.PI) x -= 2 * Math.PI;
        while (x < -Math.PI) x += 2 * Math.PI;
        return x;
    }

    @Override
    public void loop() {
        if (complete) {
            results();
            return;
        }

        long now = System.nanoTime();
        double t = (now - startTime) / 1e9;

        if (t >= DURATION) {
            finish();
            return;
        }

        if ((now - lastSample) / 1e9 < DT) return;

        // Independent excitation, updated once per sample.
        double u = excitation.next();
        turret.setCommand(u);

        double state = turret.getState();
        double errorMeasurement = 0 - turret.getState();
        double position = REF - errorMeasurement;

        // Unwrap angular position.
        if (!data.isEmpty()) {
            double prev = data.get(data.size() - 1)[1];
            position = prev + wrap(position - wrap(prev));
        }

        // Calculate velocity.
        double velocity = 0.0;

        if (!data.isEmpty()) {
            double[] p = data.get(data.size() - 1);
            double dt = t - p[0];

            if (dt > 0)
                velocity = (position - p[1]) / dt;
        }

        // Store sample in memory.
        double[] sample = {
                t, position, state, errorMeasurement, u, velocity
        };

        data.add(sample);

        // Write sample to CSV.
        try {
            writer.write(String.format(Locale.US,
                    "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
                    t, position, state, errorMeasurement, u, velocity));

            writer.newLine();
            writer.flush();

        } catch (IOException e) {
            error = "CSV Write Error: " + e.getMessage();
            finish();
            return;
        }

        lastSample = now;

        telemetry.addData("Time", "%.2f / %.1f", t, DURATION);
        telemetry.addData("Samples", data.size());
        telemetry.addData("Position", "%.4f", position);
        telemetry.addData("Velocity", "%.4f", velocity);
        telemetry.addData("Input", "%.3f", u);
        telemetry.update();
    }

    // ==========================================
    // LEAST-SQUARES IDENTIFICATION
    // ==========================================

    private double[] identify() {

        int n = data.size() - 2;
        int p = 4;

        if (n < p + 2)
            throw new IllegalStateException("Insufficient data");

        double[][] q = new double[p][n];
        double[][] r = new double[p][p];
        double[] y = new double[n];
        double[] scale = new double[p];

        // Build regression matrix.
        for (int i = 0; i < n; i++) {

            double[] prev = data.get(i);
            double[] cur = data.get(i + 1);
            double[] next = data.get(i + 2);

            double dt1 = cur[0] - prev[0];
            double dt2 = next[0] - cur[0];

            if (dt1 <= 0 || dt2 <= 0)
                throw new IllegalStateException("Invalid sampling");

            double v = (next[1] - prev[1]) / (dt1 + dt2);
            double vp = (cur[1] - prev[1]) / dt1;
            double vn = (next[1] - cur[1]) / dt2;

            y[i] = 2 * (vn - vp) / (dt1 + dt2);

            q[0][i] = -v;
            q[1][i] = -cur[1];
            q[2][i] = cur[4];
            q[3][i] = 1.0;
        }

        // Normalize columns.
        for (int j = 0; j < p; j++) {

            double norm = 0;

            for (int i = 0; i < n; i++)
                norm += q[j][i] * q[j][i];

            scale[j] = Math.sqrt(norm);

            if (scale[j] < 1e-12)
                throw new IllegalStateException(
                        "Insufficient excitation in column " + j);

            for (int i = 0; i < n; i++)
                q[j][i] /= scale[j];
        }

        // Modified Gram-Schmidt QR.
        for (int j = 0; j < p; j++) {

            for (int k = 0; k < j; k++) {

                double dot = 0;

                for (int i = 0; i < n; i++)
                    dot += q[k][i] * q[j][i];

                r[k][j] = dot;

                for (int i = 0; i < n; i++)
                    q[j][i] -= dot * q[k][i];
            }

            // Reorthogonalize.
            for (int k = 0; k < j; k++) {

                double dot = 0;

                for (int i = 0; i < n; i++)
                    dot += q[k][i] * q[j][i];

                r[k][j] += dot;

                for (int i = 0; i < n; i++)
                    q[j][i] -= dot * q[k][i];
            }

            double norm = 0;

            for (int i = 0; i < n; i++)
                norm += q[j][i] * q[j][i];

            norm = Math.sqrt(norm);

            if (norm < 1e-8)
                throw new IllegalStateException(
                        "Regression matrix rank deficient");

            r[j][j] = norm;

            for (int i = 0; i < n; i++)
                q[j][i] /= norm;
        }

        // Q transpose times y.
        double[] beta = new double[p];

        for (int j = 0; j < p; j++)
            for (int i = 0; i < n; i++)
                beta[j] += q[j][i] * y[i];

        // Back substitution.
        for (int i = p - 1; i >= 0; i--) {

            for (int j = i + 1; j < p; j++)
                beta[i] -= r[i][j] * beta[j];

            beta[i] /= r[i][i];
            beta[i] /= scale[i];
        }

        return beta;
    }

    // ==========================================
    // FINISH
    // ==========================================

    private void finish() {

        turret.setCommand(0.0);

        try {
            if (writer != null) {
                writer.close();
                writer = null;
            }

            double[] b = identify();

            a1 = b[0];
            a0 = b[1];
            b0 = b[2];
            c = b[3];

            wn = a0 > 0 ? Math.sqrt(a0) : Double.NaN;
            zeta = a0 > 0 ? a1 / (2 * wn) : Double.NaN;

        } catch (Exception e) {
            error = e.getMessage();
        }

        complete = true;
        results();
    }

    private void results() {

        telemetry.addLine(error.isEmpty()
                ? "SYSTEM IDENTIFICATION COMPLETE"
                : "SYSTEM IDENTIFICATION FAILED");

        if (error.isEmpty()) {
            telemetry.addData("a1", "%.6f", a1);
            telemetry.addData("a0", "%.6f", a0);
            telemetry.addData("b0", "%.6f", b0);
            telemetry.addData("c", "%.6f", c);
            telemetry.addData("Natural Frequency", "%.4f", wn);
            telemetry.addData("Damping Ratio", "%.4f", zeta);
        } else {
            telemetry.addData("Error", error);
        }

        telemetry.addData("Samples", data.size());
        telemetry.addData("CSV", "/sdcard/FIRST/data/TurretSysID.csv");
        telemetry.update();
    }

    @Override
    public void stop() {

        turret.setCommand(0.0);

        try {
            if (writer != null)
                writer.close();
        } catch (IOException ignored) { }
    }
}
