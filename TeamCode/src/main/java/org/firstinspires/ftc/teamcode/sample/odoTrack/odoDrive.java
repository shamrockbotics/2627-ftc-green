package org.firstinspires.ftc.teamcode.sample.odoTrack;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.sample.odoTrack.odoAlignment;
import org.firstinspires.ftc.teamcode.sample.shooterTest;
import org.firstinspires.ftc.teamcode.sample.transferServo;


@TeleOp(name = "odoDrive")
public class odoDrive extends OpMode {

    private final shooterTest shooter = new shooterTest();
    private final shooterTest intake = new shooterTest();
    private final transferServo tServo = new transferServo();
    private final odoAlignment odoAlignment = new odoAlignment();

    private Follower follower;

    private static final Pose CORNER_POSE =
            new Pose(132.55783582089552, 9.583955223880604, 90);

    private double fieldHeadingOffsetRad = 0.0;
    private boolean lastLeftBumper = false;
    private boolean lastRightBumper = false;

    private boolean shooterON = false;
    private boolean intakeON = false;

    private boolean lastaButtonState = false;
    private boolean lastyButtonState = false;

    double setVelocity = 1000;

    private static final double VELOCITY_DELAY_MS = 250;
    private final ElapsedTime velocityTimer = new ElapsedTime();
    private boolean firstVelocityChange = true;

    // Replace these example zeros before running.
    private final Pose startPose =
            new Pose(132.55783582089552, 9.583955223880604, 90);
    private final Pose aimPoint =
            new Pose(56.5,55.8 , 270);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        tServo.init(hardwareMap);
        shooter.init(hardwareMap);
        intake.init(hardwareMap);

        odoAlignment.init(hardwareMap);
    }

    @Override
    public void loop() {
        boolean currentaButtonState = gamepad1.a;
        boolean currentyButtonState = gamepad1.y;

        // Run each reset once when its bumper is pressed.
        boolean leftBumper = gamepad1.left_bumper;
        boolean rightBumper = gamepad1.right_bumper;

        if (leftBumper && !lastLeftBumper) {
            // Cancel any old Pedro hold target before changing the pose.
            follower.stop();
            follower.setPose(CORNER_POSE);

            // Restore the normal field direction for the newly set pose.
            fieldHeadingOffsetRad = 0.0;
        }

        if (rightBumper && !lastRightBumper) {
            // Treat the direction the robot faces NOW as driver-forward.
            // This does not change Pedro's localization heading.
            fieldHeadingOffsetRad = follower.pose().heading();
        }

        lastLeftBumper = leftBumper;
        lastRightBumper = rightBumper;

// Keep the AprilTag alignment from your current DriveTest.
        double turn = -gamepad1.right_stick_x;

        if (gamepad1.left_trigger > 0.1) {
            turn = odoAlignment.getTurn(follower.pose(), aimPoint);
        }

        double driveHeading =
                follower.pose().heading() - fieldHeadingOffsetRad;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                turn,
                driveHeading
        );


        boolean increasePressed = gamepad1.bWasPressed();
        boolean decreasePressed = gamepad1.xWasPressed();

        if (firstVelocityChange ||
                velocityTimer.milliseconds() >= VELOCITY_DELAY_MS) {

            if (increasePressed) {
                setVelocity += 100;
                velocityTimer.reset();
                firstVelocityChange = false;
            } else if (decreasePressed) {
                setVelocity = Math.max(0, setVelocity - 100);
                velocityTimer.reset();
                firstVelocityChange = false;
            }
        }

        // Shooter toggle
        if (currentaButtonState && !lastaButtonState) {
            shooterON = !shooterON;
        }

        if (shooterON) {
            shooter.spinny(setVelocity);
            tServo.intake(0.5);
        } else {
            shooter.spinny(0);
            tServo.intake(0);
        }

        lastaButtonState = currentaButtonState;

        // Intake toggle
        if (currentyButtonState && !lastyButtonState) {
            intakeON = !intakeON;
        }

        if (intakeON) {
            intake.spinner(1);
            tServo.intake(1);
        } else {
            intake.spinner(0);
            tServo.intake(0);
        }

        lastyButtonState = currentyButtonState;


        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        Pose robotPose = follower.pose();

        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData(
                "Robot Heading",
                Math.toDegrees(robotPose.heading())
        );
        telemetry.addData("Shooter", shooterON ? "ON" : "OFF");
        telemetry.addData("Intake", intakeON ? "ON" : "OFF");
        telemetry.addData("Motor Velocity", setVelocity);
        telemetry.addData(
                "Field-centric heading",
                Math.toDegrees(follower.pose().heading() - fieldHeadingOffsetRad)
        );
        telemetry.addData("Robot heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Robot X/Y", "%.1f / %.1f",
                follower.pose().x(), follower.pose().y());

        telemetry.update();
    }

    @Override
    public void stop() {

        shooter.spinny(0);
        intake.spinner(0);
        tServo.intake(0);

        follower.stop();
        follower.update();
    }
}