package org.firstinspires.ftc.teamcode.Comp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Comp.manipulatorTeleOP.hoodPrediction;
import org.firstinspires.ftc.teamcode.Comp.manipulatorTeleOP.shooter;
import org.firstinspires.ftc.teamcode.Comp.manipulatorTeleOP.intakeTransfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "teleOP")
public class TeleOP extends OpMode {
    private static final Pose CORNER_POSE = new Pose(
            132.55783582089552,
            9.583955223880604,
            Math.toRadians(90)
    );

    private static final double TRIGGER_THRESHOLD = 0.4;

    private final intakeTransfer intakeAndTransfer = new intakeTransfer();
    private final hoodPrediction hoodPrediction = new hoodPrediction();
    private final shooter shooter = new shooter();

    private Follower follower;
    private double fieldHeadingOffsetRad;
    private boolean lastLeftBumper;
    private boolean lastRightBumper;


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(CORNER_POSE);
        intakeAndTransfer.init(hardwareMap);
        shooter.init(hardwareMap);
    }

    @Override
    public void loop() {
        updateDrive();

        // Use Pedro's field pose. The driver-forward offset is only for driving.
        Pose robotPose = follower.pose();
        double distanceInches = hoodPrediction.distanceInches(robotPose);

        boolean reverseRequested = gamepad1.y;
        boolean prepareRequested =
                gamepad1.right_trigger > TRIGGER_THRESHOLD && !reverseRequested;

        hoodPrediction.Setting hoodSetting = hoodPrediction.predict(distanceInches);
        boolean shooterReady = false;

        if (prepareRequested && hoodSetting != null) {
            shooterReady = shooter.prepare(hoodSetting);
        } else {
            shooter.stop();
        }

        // Pick exactly one command for the intake and transfer each loop.
        String transferState;
        if (reverseRequested) {
            intakeAndTransfer.feedOut();
            transferState = "REVERSE";
        } else if (prepareRequested) {
            if (shooterReady && gamepad1.a) {
                intakeAndTransfer.feedShooter();
                transferState = "SHOOTER FEED";
            } else {
                intakeAndTransfer.stop();
                transferState = shooterReady ? "READY - HOLD A TO FEED" : "WAITING";
            }
        } else if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
            intakeAndTransfer.feedIn();
            transferState = "COLLECTING";
        } else {
            intakeAndTransfer.stop();
            transferState = "STOPPED";
        }

        telemetry.addData("Robot X/Y (in)", "%.1f / %.1f", robotPose.x(), robotPose.y());
        telemetry.addData("Robot heading (deg)", "%.1f", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Field-centric heading (deg)", "%.1f",
                Math.toDegrees(robotPose.heading() - fieldHeadingOffsetRad));
        telemetry.addData("Distance to CELL (in)", "%.1f", distanceInches);
        telemetry.addData("Intake / transfer", transferState);

        if (!hoodPrediction.isConfigured()) {
            telemetry.addData("Hood calibration", "Enter goal, turret offsets, and calibration rows");
        } else if (hoodSetting == null) {
            telemetry.addData("Hood calibration", "NO VALID SHOT AT THIS DISTANCE");
        }

        shooter.addTelemetry(telemetry);
        intakeAndTransfer.addTelemetry(telemetry);
        telemetry.update();
    }

    private void updateDrive() {
        boolean leftBumper = gamepad1.left_bumper;
        boolean rightBumper = gamepad1.right_bumper;
        boolean ybutton = gamepad1.y;

        if (leftBumper && !lastLeftBumper) {
            // Use only when the robot is aligned at the known corner.
            follower.stop();
            follower.setPose(CORNER_POSE);
            fieldHeadingOffsetRad = 0.0;
        } else if (rightBumper && !lastRightBumper) {
            fieldHeadingOffsetRad = follower.pose().heading();
        }

        lastLeftBumper = leftBumper;
        lastRightBumper = rightBumper;


        double driveHeadingRad = follower.pose().heading() - fieldHeadingOffsetRad;
        DrivePowers drivePowers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                driveHeadingRad
        );

        ManualDrive.driveOrHold(follower, drivePowers);
        follower.update();
    }

    @Override
    public void stop() {
        intakeAndTransfer.stop();
        shooter.stop();

        if (follower != null) {
            follower.stop();
            follower.update();
        }
    }
}