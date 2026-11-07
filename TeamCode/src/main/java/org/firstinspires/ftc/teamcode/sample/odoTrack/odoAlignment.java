package org.firstinspires.ftc.teamcode.sample.odoTrack;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class odoAlignment {

    private final ElapsedTime timer = new ElapsedTime();


    private double kP = 0.02;


    private static final double AIM_OFFSET_DEG = 15;
    private double lastTime;
    private double lastFrameTimestamp = Double.NaN;
    private double autoTurn;
    private boolean hadTarget;

    public void init(HardwareMap hardwareMap) {

        timer.reset();
        resetController();
    }

    /*
     * Call once per TeleOp loop.
     *
     * @param manualTurn The turn value normally passed to Pedro.
     * @param alignHeld  Whether the driver is holding the alignment trigger.
     * @return The turn value to pass to ManualDrive.fieldCentric().
     */
    public double getTurn(Pose robot, Pose target) {

        double dx = target.x() - robot.x();
        double dy = target.y() - robot.y();

        if (Math.hypot(dx, dy) < 0.001) return 0.0;


        double desiredHeading = Math.atan2(dy, dx);
        desiredHeading += Math.toRadians(AIM_OFFSET_DEG);
        double difference = desiredHeading - robot.heading();

        // Wrap the error to the shortest turn, from -π to +π.
        double errorRad = Math.atan2(
                Math.sin(difference),
                Math.cos(difference)
        );

        if (Math.abs(errorRad) < Math.toRadians(1.0)) return 0.0;

        // Convert to degrees so your previous 0.005 gain has the same units.
        return Range.clip(kP * Math.toDegrees(errorRad), -0.025, 0.025);

    }

    private void resetController() {

        lastTime = 0.0;
        lastFrameTimestamp = Double.NaN;
        autoTurn = 0.0;
        hadTarget = false;
    }


}