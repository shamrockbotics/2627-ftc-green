package org.firstinspires.ftc.teamcode.Comp.manipulatorTeleOP;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class shooter {
    // TODO: Match the active Robot Controller configuration.
    private static final String MOTOR_1_NAME = "shooterMotor1";
    private static final String MOTOR_2_NAME = "shooterMotor2";
    private static final String HOOD_1_NAME = "hoodServo1";
    private static final String HOOD_2_NAME = "hoodServo2";

    // TODO: Verify each motor feeds the ball in the correct direction.
    private static final DcMotorSimple.Direction MOTOR_1_DIRECTION =
            DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction MOTOR_2_DIRECTION =
            DcMotorSimple.Direction.FORWARD;

    private static final double TICKS_PER_MOTOR_REV = 28.0;
    private static final double TARGET_MOTOR_RPM = 1450.0;
    private static final double RPM_TOLERANCE = 100.0;
    private static final double SPEED_STABLE_SECONDS = 0.20;
    private static final double HOOD_SETTLE_SECONDS = 0.25;
    private static final double HOOD_POSITION_DEADBAND = 0.005;

    // Enable after verifying your tuned gains on this robot.
    private static final boolean USE_CUSTOM_PIDF = false;
    private static final double SHOOTER_P = 6.0;
    private static final double SHOOTER_F = 18.95;

    private final ElapsedTime speedTimer = new ElapsedTime();
    private final ElapsedTime hoodTimer = new ElapsedTime();

    private DcMotorEx motor1;
    private DcMotorEx motor2;
    private Servo hood1;
    private Servo hood2;
    private boolean preparing;
    private double motor1Rpm;
    private double motor2Rpm;
    private double lastHood1 = Double.NaN;
    private double lastHood2 = Double.NaN;

    public void init(HardwareMap hardwareMap) {
        motor1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
        motor2 = hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME);
        hood1 = hardwareMap.get(Servo.class, HOOD_1_NAME);
        hood2 = hardwareMap.get(Servo.class, HOOD_2_NAME);

        configureMotor(motor1, MOTOR_1_DIRECTION);
        configureMotor(motor2, MOTOR_2_DIRECTION);
        hood1.setDirection(Servo.Direction.FORWARD);
        hood2.setDirection(Servo.Direction.FORWARD);
        stop();
    }

    private void configureMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setPower(0.0);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        if (USE_CUSTOM_PIDF) {
            motor.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(SHOOTER_P, 0.0, 0.0, SHOOTER_F)
            );
        }
    }

    // Call every TeleOp loop while there is a valid shot request.
    // Returns true when both motors are stable and the hood has had time to move.
    public boolean prepare(hoodPrediction.Setting setting) {
        if (!preparing) {
            speedTimer.reset();
            preparing = true;
        }

        // A deadband prevents small pose changes from restarting the hood timer.
        if (Double.isNaN(lastHood1)
                || Math.abs(setting.servo1Position - lastHood1) >= HOOD_POSITION_DEADBAND
                || Math.abs(setting.servo2Position - lastHood2) >= HOOD_POSITION_DEADBAND) {
            hood1.setPosition(setting.servo1Position);
            hood2.setPosition(setting.servo2Position);
            lastHood1 = setting.servo1Position;
            lastHood2 = setting.servo2Position;
            hoodTimer.reset();
        }

        double targetTicksPerSecond = TARGET_MOTOR_RPM * TICKS_PER_MOTOR_REV / 60.0;
        motor1.setVelocity(targetTicksPerSecond);
        motor2.setVelocity(targetTicksPerSecond);

        motor1Rpm = motor1.getVelocity() * 60.0 / TICKS_PER_MOTOR_REV;
        motor2Rpm = motor2.getVelocity() * 60.0 / TICKS_PER_MOTOR_REV;

        boolean bothAtSpeed = Math.abs(motor1Rpm - TARGET_MOTOR_RPM) <= RPM_TOLERANCE
                && Math.abs(motor2Rpm - TARGET_MOTOR_RPM) <= RPM_TOLERANCE;

        if (!bothAtSpeed) {
            speedTimer.reset();
        }

        return bothAtSpeed
                && speedTimer.seconds() >= SPEED_STABLE_SECONDS
                && hoodTimer.seconds() >= HOOD_SETTLE_SECONDS;
    }

    public void stop() {
        preparing = false;

        if (motor1 != null) {
            motor1.setPower(0.0);
        }
        if (motor2 != null) {
            motor2.setPower(0.0);
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        if (preparing) {
            telemetry.addData("Shooter target (motor RPM)", "%.0f", TARGET_MOTOR_RPM);
            telemetry.addData("Shooter actual (motor RPM)", "%.0f / %.0f",
                    motor1Rpm, motor2Rpm);
            telemetry.addData("Hood commands", "%.3f / %.3f", lastHood1, lastHood2);
        }
    }
}