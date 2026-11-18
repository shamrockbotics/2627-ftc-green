package org.firstinspires.ftc.teamcode.Comp.manipulatorTeleOP;

import com.pedropathing.math.Pose;

public class hoodPrediction {
    // TODO: Center of the selected raised CELL opening in Pedro coordinates.
    private static final double GOAL_X_IN = 57.31;
    private static final double GOAL_Y_IN = 55.28;

    // TODO: Offset from the point Pedro tracks to the turret rotation axis.
    // Positive forward is toward the front. Positive left is toward robot-left.
    private static final double TURRET_FORWARD_IN = Double.NaN;
    private static final double TURRET_LEFT_IN = Double.NaN;

    // Enter tested rows in ascending distance order.
    // Measure from the turret axis to the CELL opening in the horizontal plane.
    // Use the same game piece and shooter motor RPM for every row.
    private static final Setting[] CALIBRATION = {
            // new Setting(distanceInches, hoodServo1Position, hoodServo2Position),
    };

    public hoodPrediction() {
        double previousDistance = 0.0;

        for (Setting row : CALIBRATION) {
            if (!Double.isFinite(row.distanceInches)
                    || row.distanceInches <= previousDistance
                    || !validServoPosition(row.servo1Position)
                    || !validServoPosition(row.servo2Position)) {
                throw new IllegalArgumentException(
                        "Hood rows need increasing positive distances and servo positions from 0 to 1."
                );
            }

            previousDistance = row.distanceInches;
        }
    }

    public boolean isConfigured() {
        return CALIBRATION.length >= 2
                && Double.isFinite(GOAL_X_IN)
                && Double.isFinite(GOAL_Y_IN)
                && Double.isFinite(TURRET_FORWARD_IN)
                && Double.isFinite(TURRET_LEFT_IN);
    }

    public double distanceInches(Pose robotPose) {
        double heading = robotPose.heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        double turretX = robotPose.x()
                + TURRET_FORWARD_IN * cos - TURRET_LEFT_IN * sin;
        double turretY = robotPose.y()
                + TURRET_FORWARD_IN * sin + TURRET_LEFT_IN * cos;

        return Math.hypot(GOAL_X_IN - turretX, GOAL_Y_IN - turretY);
    }

    public Setting predict(double distanceInches) {
        if (!isConfigured() || !Double.isFinite(distanceInches)
                || distanceInches < CALIBRATION[0].distanceInches
                || distanceInches > CALIBRATION[CALIBRATION.length - 1].distanceInches) {
            return null;
        }

        for (int i = 1; i < CALIBRATION.length; i++) {
            Setting near = CALIBRATION[i - 1];
            Setting far = CALIBRATION[i];

            if (distanceInches <= far.distanceInches) {
                double fraction = (distanceInches - near.distanceInches)
                        / (far.distanceInches - near.distanceInches);

                return new Setting(
                        distanceInches,
                        lerp(near.servo1Position, far.servo1Position, fraction),
                        lerp(near.servo2Position, far.servo2Position, fraction)
                );
            }
        }

        return null;
    }

    private static double lerp(double start, double end, double fraction) {
        return start + (end - start) * fraction;
    }

    private static boolean validServoPosition(double position) {
        return position >= 0.0 && position <= 1.0;
    }

    public static final class Setting {
        public final double distanceInches;
        public final double servo1Position;
        public final double servo2Position;

        private Setting(double distanceInches, double servo1Position, double servo2Position) {
            this.distanceInches = distanceInches;
            this.servo1Position = servo1Position;
            this.servo2Position = servo2Position;
        }
    }
}