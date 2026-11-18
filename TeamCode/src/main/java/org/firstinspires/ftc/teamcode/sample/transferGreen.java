package org.firstinspires.ftc.teamcode.sample;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class transferGreen {

    private static final double TRANSFER_RPM = 6000;
    private static final double PULSES_PER_REV = 28;
    private static final double TARGET_VELOCITY = (TRANSFER_RPM * PULSES_PER_REV) / 60.0;

    private DcMotorEx transferMotor;
    double F = 12;
    double P = 3;

    double velocity;

    public void init(HardwareMap hwMap) {
        transferMotor = hwMap.get(DcMotorEx.class, "transferMotor");
        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        transferMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);
    }
    public void spin(double speed) {
        velocity = speed;
        transferMotor.setVelocity(velocity);
    }
    public void feedIn() {
        spin(TARGET_VELOCITY);
    }
    public void feedOut() {
        spin(-TARGET_VELOCITY);
    }
    public void stop() {
        spin(0);
    }
}