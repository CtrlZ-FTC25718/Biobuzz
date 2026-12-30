package org.firstinspires.ftc.teamcode;

import android.os.Environment;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/** Records a run in FIRST/data/(kind)-(date).csv on the Control Hub. A failed write never stops the robot. */
public class RunLog {
    private static final double FLUSH_SECONDS = 0.5; // What is lost at most if the app is killed

    private final ElapsedTime time = new ElapsedTime();
    private final ElapsedTime flushTimer = new ElapsedTime();
    private BufferedWriter writer;

    public RunLog(String kind, String header) {
        File folder = new File(Environment.getExternalStorageDirectory(), "FIRST/data");
        String name = kind + "-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date()) + ".csv";
        try {
            folder.mkdirs();
            writer = new BufferedWriter(new FileWriter(new File(folder, name)));
            writer.write("time," + header + "\n");
        } catch (IOException e) {
            fail(e);
        }
    }

    /** Seconds since this log started, as in its first column. */
    public double getSeconds() {
        return time.seconds();
    }

    public void write(String row) {
        if (writer == null) return;
        try {
            writer.write(String.format(Locale.US, "%.3f,%s\n", time.seconds(), row));
            if (flushTimer.seconds() > FLUSH_SECONDS) {
                flushTimer.reset();
                writer.flush();
            }
        } catch (IOException e) {
            fail(e);
        }
    }

    public void close() {
        if (writer == null) return;
        try {
            writer.close();
        } catch (IOException e) {
            fail(e);
        }
        writer = null;
    }

    private void fail(IOException e) {
        RobotLog.ee("RunLog", e, "Logging stopped");
        writer = null;
    }
}
