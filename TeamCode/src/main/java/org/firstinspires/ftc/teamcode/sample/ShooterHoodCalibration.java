package org.firstinspires.ftc.teamcode.sample;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;

@TeleOp(name = "Shooter and Hood Calibration", group = "Tests")
public class ShooterHoodCalibration extends OpMode {
    // Match the active robot configuration and verify both flywheel directions.
    private static final String SHOOTER_1_NAME = "shooterMotor1";
    private static final String SHOOTER_2_NAME = "shooterMotor2";
    private static final String TRANSFER_NAME = "transferMotor";
    private static final String HOOD_1_NAME = "hoodServo1";
    private static final String HOOD_2_NAME = "hoodServo2";

    private static final DcMotorSimple.Direction SHOOTER_1_DIRECTION =
            DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction SHOOTER_2_DIRECTION =
            DcMotorSimple.Direction.FORWARD;

    // Enter a matched servo pair for each physical hood position.
    private static final double LOW_HOOD_1 = Double.NaN;
    private static final double LOW_HOOD_2 = Double.NaN;
    private static final double HIGH_HOOD_1 = Double.NaN;
    private static final double HIGH_HOOD_2 = Double.NaN;

    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double TRANSFER_TICKS_PER_REV = 28.0;
    private static final double TRANSFER_MOTOR_RPM = 2000.0;
    private static final double TRANSFER_P = 3.0;
    private static final double TRANSFER_F = 12.0;

    private static final double START_RPM = 1450.0;
    private static final double MIN_TEST_RPM = 500.0;
    private static final double MAX_TEST_RPM = 3000.0;
    private static final double RPM_STEP = 25.0;
    private static final double RPM_TOLERANCE = 100.0;
    private static final double RPM_STABLE_SECONDS = 0.20;
    private static final double HOOD_SETTLE_SECONDS = 0.25;
    private static final double HOOD_STEP = 0.02;
    private static final double TRIGGER_THRESHOLD = 0.4;

    private static final DcMotor.RunMode VELOCITY_MODE =
            DcMotor.RunMode.RUN_USING_ENCODER;
    private static final String[] GAIN_NAMES = {"P", "I", "D", "F"};
    private static final double[] GAIN_STEPS = {0.05, 0.005, 0.005, 0.05};

    // Order is P, I, D, F. Both flywheels use this same set.
    private final double[] gains = {6.0, 0.0, 0.0, 18.95};

    private final ElapsedTime speedTimer = new ElapsedTime();
    private final ElapsedTime hoodTimer = new ElapsedTime();

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx transfer;
    private Servo hood1;
    private Servo hood2;
    private PIDFCoefficients originalShooter1Gains;
    private PIDFCoefficients originalShooter2Gains;
    private PIDFCoefficients originalTransferGains;

    private boolean pidfScreen = true;
    private int selectedGain;
    private double targetRpm = START_RPM;
    private boolean speedInTolerance;

    private boolean hoodEnabled;
    private double hoodFraction = 0.50;
    private double hood1Command = Double.NaN;
    private double hood2Command = Double.NaN;
    private double distanceInches;

    private boolean recordedThisFeedHold;
    private String lastFedHoodRow;
    private String lastFedShooterSettings;
    private String capturedHoodRow;
    private String capturedShooterSettings;

    @Override
    public void init() {
        shooter1 = hardwareMap.get(DcMotorEx.class, SHOOTER_1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, SHOOTER_2_NAME);
        transfer = hardwareMap.get(DcMotorEx.class, TRANSFER_NAME);
        hood1 = hardwareMap.get(Servo.class, HOOD_1_NAME);
        hood2 = hardwareMap.get(Servo.class, HOOD_2_NAME);

        originalShooter1Gains = shooter1.getPIDFCoefficients(VELOCITY_MODE);
        originalShooter2Gains = shooter2.getPIDFCoefficients(VELOCITY_MODE);
        originalTransferGains = transfer.getPIDFCoefficients(VELOCITY_MODE);

        configureMotor(shooter1, SHOOTER_1_DIRECTION);
        configureMotor(shooter2, SHOOTER_2_DIRECTION);
        configureMotor(transfer, DcMotorSimple.Direction.FORWARD);

        hood1.setDirection(Servo.Direction.FORWARD);
        hood2.setDirection(Servo.Direction.FORWARD);

        applyShooterGains();
        transfer.setVelocityPIDFCoefficients(TRANSFER_P, 0.0, 0.0, TRANSFER_F);
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            pidfScreen = !pidfScreen;
        }

        boolean up = gamepad1.dpadUpWasPressed();
        boolean down = gamepad1.dpadDownWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed();
        boolean right = gamepad1.dpadRightWasPressed();
        boolean lowerRpm = gamepad1.leftBumperWasPressed();
        boolean raiseRpm = gamepad1.rightBumperWasPressed();
        boolean toggleHood = gamepad1.bWasPressed();
        boolean capture = gamepad1.xWasPressed();
        boolean spinRequested = gamepad1.right_trigger > TRIGGER_THRESHOLD;

        boolean hoodConfigured = validServoPosition(LOW_HOOD_1)
                && validServoPosition(LOW_HOOD_2)
                && validServoPosition(HIGH_HOOD_1)
                && validServoPosition(HIGH_HOOD_2);

        if (pidfScreen) {
            if (left != right) {
                selectedGain = (selectedGain + (right ? 1 : 3)) % GAIN_NAMES.length;
            }
            if (up != down) {
                double step = GAIN_STEPS[selectedGain];
                gains[selectedGain] = Math.max(0.0,
                        gains[selectedGain] + (up ? step : -step));
                applyShooterGains();
            }
            if (lowerRpm != raiseRpm) {
                targetRpm = Range.clip(
                        targetRpm + (raiseRpm ? RPM_STEP : -RPM_STEP),
                        MIN_TEST_RPM, MAX_TEST_RPM
                );
                speedInTolerance = false;
            }
        } else if (!spinRequested) {
            if (toggleHood && hoodConfigured) {
                hoodEnabled = !hoodEnabled;
            }
            if (hoodEnabled && up != down) {
                hoodFraction = Range.clip(
                        hoodFraction + (up ? HOOD_STEP : -HOOD_STEP), 0.0, 1.0
                );
            }
            if (left != right) {
                double step = gamepad1.right_bumper ? 12.0 : 1.0;
                distanceInches = Math.max(0.0, distanceInches + (right ? step : -step));
            }
            if (hoodEnabled) {
                updateHood();
            }
            if (capture && lastFedHoodRow != null) {
                capturedHoodRow = lastFedHoodRow;
                capturedShooterSettings = lastFedShooterSettings;
            }
        }

        double commandedTicksPerSecond = 0.0;
        if (spinRequested) {
            commandedTicksPerSecond = targetRpm * SHOOTER_TICKS_PER_REV / 60.0;
            shooter1.setVelocity(commandedTicksPerSecond);
            shooter2.setVelocity(commandedTicksPerSecond);
        } else {
            shooter1.setPower(0.0);
            shooter2.setPower(0.0);
        }

        double actualRpm1 = shooter1.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        double actualRpm2 = shooter2.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        double activeTargetRpm = spinRequested ? targetRpm : 0.0;
        double error1 = activeTargetRpm - actualRpm1;
        double error2 = activeTargetRpm - actualRpm2;

        boolean nextInTolerance = spinRequested
                && Math.abs(error1) <= RPM_TOLERANCE
                && Math.abs(error2) <= RPM_TOLERANCE;
        if (nextInTolerance && !speedInTolerance) {
            speedTimer.reset();
        }
        speedInTolerance = nextInTolerance;

        boolean speedReady = speedInTolerance
                && speedTimer.seconds() >= RPM_STABLE_SECONDS;
        boolean hoodReady = hoodEnabled && hoodTimer.seconds() >= HOOD_SETTLE_SECONDS;
        boolean readyToFeed = !pidfScreen && speedReady && hoodReady && distanceInches > 0.0;
        boolean feeding = readyToFeed && gamepad1.a;

        if (!gamepad1.a || !spinRequested) {
            recordedThisFeedHold = false;
        }

        if (feeding) {
            if (!recordedThisFeedHold) {
                lastFedHoodRow = String.format(Locale.US, "new Setting(%.1f, %.5f, %.5f),",
                        distanceInches, hood1Command, hood2Command);
                lastFedShooterSettings = String.format(Locale.US,
                        "%.0f RPM target | %.0f / %.0f before feed | PIDF %.3f / %.3f / %.3f / %.3f",
                        targetRpm, actualRpm1, actualRpm2,
                        gains[0], gains[1], gains[2], gains[3]);
                recordedThisFeedHold = true;
            }
            transfer.setVelocity(TRANSFER_MOTOR_RPM * TRANSFER_TICKS_PER_REV / 60.0);
        } else {
            transfer.setPower(0.0);
        }

        telemetry.addData("Screen (Y)", pidfScreen ? "PIDF" : "HOOD");
        if (pidfScreen) {
            telemetry.addData("Selected gain", "%s | step %.3f",
                    GAIN_NAMES[selectedGain], GAIN_STEPS[selectedGain]);
        }
        telemetry.addData("Copy shooter PIDF", "new PIDFCoefficients(%.3f, %.3f, %.3f, %.3f)",
                gains[0], gains[1], gains[2], gains[3]);
        telemetry.addData("Selected target (motor RPM)", "%.0f", targetRpm);
        telemetry.addData("Command (ticks/s)", "%.1f", commandedTicksPerSecond);
        telemetry.addData("Actual motor RPM (1 / 2)", "%.0f / %.0f", actualRpm1, actualRpm2);
        telemetry.addData("RPM error (target - actual)", "%+.0f / %+.0f", error1, error2);
        telemetry.addData("Flywheels stable", speedReady);

        if (!pidfScreen) {
            telemetry.addData("Distance (in)", "%.1f", distanceInches);
            telemetry.addData("Hood enabled", hoodEnabled);
            telemetry.addData("Hood commands (1 / 2)", "%.5f / %.5f", hood1Command, hood2Command);
            telemetry.addData("Ready to feed", readyToFeed);
            telemetry.addData("Feeding", feeding);
            if (!hoodConfigured) {
                telemetry.addLine("Enter both low and high hood servo pairs in the code.");
            }
        }

        if (capturedHoodRow != null) {
            telemetry.addData("Copy into HoodPrediction", capturedHoodRow);
            telemetry.addData("Shooter settings at that shot", capturedShooterSettings);
        }

        telemetry.update();
    }

    private void configureMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setPower(0.0);
        motor.setDirection(direction);
        motor.setMode(VELOCITY_MODE);
    }

    private void applyShooterGains() {
        shooter1.setVelocityPIDFCoefficients(gains[0], gains[1], gains[2], gains[3]);
        shooter2.setVelocityPIDFCoefficients(gains[0], gains[1], gains[2], gains[3]);
        speedInTolerance = false;
    }

    private void updateHood() {
        double nextHood1 = LOW_HOOD_1 + (HIGH_HOOD_1 - LOW_HOOD_1) * hoodFraction;
        double nextHood2 = LOW_HOOD_2 + (HIGH_HOOD_2 - LOW_HOOD_2) * hoodFraction;
        if (nextHood1 == hood1Command && nextHood2 == hood2Command) {
            return;
        }

        hood1.setPosition(nextHood1);
        hood2.setPosition(nextHood2);
        hood1Command = nextHood1;
        hood2Command = nextHood2;
        hoodTimer.reset();
    }

    private static boolean validServoPosition(double position) {
        return position >= 0.0 && position <= 1.0;
    }

    @Override
    public void stop() {
        stopMotor(shooter1);
        stopMotor(shooter2);
        stopMotor(transfer);

        restoreGains(shooter1, originalShooter1Gains);
        restoreGains(shooter2, originalShooter2Gains);
        restoreGains(transfer, originalTransferGains);
    }

    private void stopMotor(DcMotorEx motor) {
        if (motor != null) {
            motor.setPower(0.0);
        }
    }

    private void restoreGains(DcMotorEx motor, PIDFCoefficients coefficients) {
        if (motor != null && coefficients != null) {
            motor.setPIDFCoefficients(VELOCITY_MODE, coefficients);
        }
    }
}