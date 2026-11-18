package org.firstinspires.ftc.teamcode.sample;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;


public class intakeGreen {

    private static final double INTAKE_RPM = 6000;
    private static final double PULSES_PER_REV = 28;
    private static final double TARGET_VELOCITY = (INTAKE_RPM * PULSES_PER_REV) / 60.0;
    private DcMotorEx intakeMotor;
    double F = 12;//Mr. Linsane
    double P = 3;
    double velocity;

    public void init(HardwareMap hwMap) {

        intakeMotor = hwMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        intakeMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);
    }

    public void spin(double speed) {
        velocity = speed;
        intakeMotor.setVelocity(velocity);
    }

    public void intakeIn() {
        spin(TARGET_VELOCITY);
    }

    public void intakeOut() {
        spin(-TARGET_VELOCITY);
    }

    public void stop() {
        spin(0);
    }
}
