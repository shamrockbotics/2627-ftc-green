package org.firstinspires.ftc.teamcode.sample.aprilTrack;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class aprilTagAlignment {

    private static final int TARGET_TAG_ID = 32;
    private static final int APRILTAG_PIPELINE = 0;
    private static final double GOAL_TX_DEGREES = 0.0;
    private static final double ANGLE_TOLERANCE_DEGREES = 0.2;
    private static final double MAX_AUTO_ROTATION = 0.4;
    private static final long MAX_RESULT_AGE_MS = 250;

    // DriveTest currently uses -gamepad1.right_stick_x for Pedro turning.
    // This gives the alignment command the same turning direction.
    private static final double PEDRO_TURN_SIGN = -1.0;

    private final ElapsedTime timer = new ElapsedTime();

    private Limelight3A limelight;

    private double kP = 0.005;
    private double kD = 0.0007;

    private double lastError;
    private double lastTime;
    private double lastFrameTimestamp = Double.NaN;
    private double autoTurn;
    private boolean hadTarget;

    public void init(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        timer.reset();
        resetController();
    }

    /**
     * Call once per TeleOp loop.
     *
     * @param manualTurn The turn value normally passed to Pedro.
     * @param alignHeld  Whether the driver is holding the alignment trigger.
     * @return The turn value to pass to ManualDrive.fieldCentric().
     */
    public double getTurn(
            double manualTurn,
            boolean alignHeld,
            Telemetry telemetry
    ) {
        LLResult result = limelight.getLatestResult();
        LLResultTypes.FiducialResult target = null;

        boolean usableResult =
                result != null
                        && result.isValid()
                        && result.getPipelineIndex() == APRILTAG_PIPELINE
                        && result.getStaleness() <= MAX_RESULT_AGE_MS;

        if (usableResult) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                if (tag.getFiducialId() == TARGET_TAG_ID) {
                    target = tag;
                    break;
                }
            }
        }

        if (!alignHeld || target == null) {
            resetController();

            telemetry.addData(
                    "AprilTag alignment",
                    alignHeld ? "Tag 32 unavailable" : "Manual"
            );

            return manualTurn;
        }

        double tx = target.getTargetXDegrees();
        double error = tx - GOAL_TX_DEGREES;

        // Recalculate D only when Limelight supplies a new camera frame.
        if (result.getTimestamp() != lastFrameTimestamp) {
            double now = timer.seconds();
            double dt = now - lastTime;
            double derivative = 0.0;

            if (hadTarget && dt > 0.001) {
                derivative = (error - lastError) / dt;
            }

            if (Math.abs(error) <= ANGLE_TOLERANCE_DEGREES) {
                autoTurn = 0.0;
            } else {
                autoTurn = Range.clip(
                        PEDRO_TURN_SIGN * (kP * error + kD * derivative),
                        -MAX_AUTO_ROTATION,
                        MAX_AUTO_ROTATION
                );
            }

            lastError = error;
            lastTime = now;
            lastFrameTimestamp = result.getTimestamp();
            hadTarget = true;
        }

        telemetry.addData("AprilTag alignment", "Tracking tag 32");
        telemetry.addData("Tag 32 tx (deg)", "%.2f", tx);
        telemetry.addData("Pedro auto turn", "%.3f", autoTurn);
        telemetry.addData("Result age (ms)", result.getStaleness());

        return autoTurn;
    }

    private void resetController() {
        lastError = 0.0;
        lastTime = 0.0;
        lastFrameTimestamp = Double.NaN;
        autoTurn = 0.0;
        hadTarget = false;
    }

    public void stop() {
        resetController();

        if (limelight != null) {
            limelight.stop();
        }
    }
}