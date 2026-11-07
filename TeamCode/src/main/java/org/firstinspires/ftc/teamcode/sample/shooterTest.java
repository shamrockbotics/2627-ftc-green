package org.firstinspires.ftc.teamcode.sample;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.sample.shooterTest;

public class shooterTest {


    private DcMotorEx shooterMotor;

    private DcMotorEx shooterMotor2;
    private DcMotor intakeMotor;

    double F1 = 30;
    double P1 = 3;

    double F2 = 12;
    double P2 = 3;

    double Velocity;


    public void init(HardwareMap hwMap){
        shooterMotor = hwMap.get(DcMotorEx.class, "shooterMotor1");
        shooterMotor2 = hwMap.get(DcMotorEx.class, "shooterMotor2");
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P1, 0, 0, F1);
        shooterMotor2.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,pidfCoefficients);
        PIDFCoefficients pidfCoefficients2 = new PIDFCoefficients(P2, 0, 0, F2);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor2.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,pidfCoefficients2);
        intakeMotor = hwMap.get(DcMotor.class, "intakeMotor");
    }

    public void spinny(double speed){

        shooterMotor.setVelocity(speed);
        shooterMotor2.setVelocity(speed);


    }
    public void spinner(double speed){
        intakeMotor.setPower(speed);
    }


}
