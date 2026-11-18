// intakeTransfer.java
package org.firstinspires.ftc.teamcode.Comp.manipulatorTeleOP;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class intakeTransfer {
    private static final double ENCODER_TICKS_PER_MOTOR_REV = 28.0;

    // Verify the combined ratio from the motor shaft to the transfer roller.
    // Include any reduction between the gearbox output and the roller.
    private static final double MOTOR_REVS_PER_ROLLER_REV = 5.2;
    private static final double TICKS_PER_ROLLER_REV =
            ENCODER_TICKS_PER_MOTOR_REV * MOTOR_REVS_PER_ROLLER_REV;

    private static final double FORWARD_ROLLER_RPM = 700.0;
    private static final double REVERSE_ROLLER_RPM = 700.0;
    private static final double SHOOTER_FEED_MOTOR_RPM = 2000.0;
    private static final double INTAKE_FORWARD_POWER = 1.0;
    private static final double INTAKE_REVERSE_POWER = -0.6;

    // Existing transfer motor gains.
    private static final double TRANSFER_P = 3.0;
    private static final double TRANSFER_F = 12.0;

    private DcMotorEx transferMotor;
    private DcMotor intakeMotor;

    private Servo flowerServo1;

    private Servo flowerServo2;
    private double targetTicksPerSecond;

    public void init(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        flowerServo1 = hardwareMap.get(Servo.class, "flowerServo1");
        flowerServo2 = hardwareMap.get(Servo.class, "flowerServo2");
        flowerServo1.setDirection(Servo.Direction.FORWARD);
        flowerServo2.setDirection(Servo.Direction.REVERSE);

        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(TRANSFER_P, 0.0, 0.0, TRANSFER_F)
        );

        // The intake encoder port can be used to read the turret encoder.
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        stop();
    }

    public void feedIn() {
        spin(FORWARD_ROLLER_RPM * TICKS_PER_ROLLER_REV / 60.0, INTAKE_FORWARD_POWER);
    }

    public void feedOut() {
        spin(-REVERSE_ROLLER_RPM * TICKS_PER_ROLLER_REV / 60.0, INTAKE_REVERSE_POWER);
    }



    // Replace your existing feedShooter() with this method.
    public void feedShooter() {
        double targetTicksPerSecond =
                SHOOTER_FEED_MOTOR_RPM * ENCODER_TICKS_PER_MOTOR_REV / 60.0;

        spin(targetTicksPerSecond, 0.0);
    }


    public void spin(double transferTicksPerSecond, double intakePower) {
        targetTicksPerSecond = transferTicksPerSecond;
        transferMotor.setVelocity(transferTicksPerSecond);
        intakeMotor.setPower(intakePower);
    }

    public void smackDown(double radians){
        flowerServo1.setPosition(radians);
        flowerServo2.setPosition(radians);
    }

    public void smackUp(double radians){
        flowerServo1.setPosition(radians);
        flowerServo2.setPosition(radians);
    }

    public void stop() {
        targetTicksPerSecond = 0.0;

        if (transferMotor != null) {
            transferMotor.setPower(0.0);
        }
        if (intakeMotor != null) {
            intakeMotor.setPower(0.0);
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        double measuredTicksPerSecond = transferMotor.getVelocity();

        telemetry.addData("Transfer target (ticks/s)", "%.0f", targetTicksPerSecond);
        telemetry.addData("Transfer actual (ticks/s)", "%.0f", measuredTicksPerSecond);
        telemetry.addData("Transfer roller (RPM)", "%.0f",
                measuredTicksPerSecond * 60.0 / TICKS_PER_ROLLER_REV);
    }
}