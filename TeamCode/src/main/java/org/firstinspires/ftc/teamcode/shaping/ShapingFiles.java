package org.firstinspires.ftc.teamcode.shaping;

import android.os.Environment;

import java.io.File;

/** Where results are kept on the Control Hub. All but the model are separate for each ball count. */
public class ShapingFiles {
    static final int MAX_BALLS = 4;
    private static final File FOLDER =
            new File(Environment.getExternalStorageDirectory(), "FIRST/data");
    static final File MODEL = new File(FOLDER, "ShooterModel.txt");

    static File baseline(int balls) {
        return file("ShooterBaseline", balls);
    }

    /** The latest shaped attempt, with the reference it used. */
    static File shapedRun(int balls) {
        return file("ShooterShapedRun", balls);
    }

    /** The baseline blended with every shaped attempt so far. */
    static File learned(int balls) {
        return file("ShooterLearned", balls);
    }

    /** The reference planned for the next attempt. */
    public static File reference(int balls) {
        return file("ShooterReference", balls);
    }

    /** The attempt chosen for matches. Tuning only changes it when asked to. */
    static File match(int balls) {
        return file("MatchReference", balls);
    }

    /** Creates the folder, and keeps results from when there was only a four ball version. */
    static void prepare() {
        FOLDER.mkdirs();
        for (String name : new String[]{"ShooterBaseline", "ShooterShapedRun", "ShooterLearned",
                "ShooterReference"}) {
            File old = new File(FOLDER, name + ".csv");
            if (old.exists() && !file(name, 4).exists()) old.renameTo(file(name, 4));
        }
    }

    /** Forgets what step 3 learned. Call when the model or baseline it came from changes. */
    static void deleteLearning(int balls) {
        learned(balls).delete();
        reference(balls).delete();
    }

    private static File file(String name, int balls) {
        return new File(FOLDER, name + balls + ".csv");
    }
}
