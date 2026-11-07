package org.firstinspires.ftc.teamcode.sample;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp
public class PIDFtuneTest extends OpMode{

    transferServo tServo = new transferServo();
    shooterTest intake = new shooterTest();
    public DcMotorEx flywheelMotor;
    double highVelocity = 1500;
    double lowVelocity = 900;
    double curTargetVelocity = highVelocity;
    double F = 22.3;
    double P = 2.8;

    boolean intakeON = false;
    boolean lastaButtonState = false;

    double[] stepSizes = {10.0,1.0,0.1,0.001,0.0001};
    int stepIndex = 1;

    @Override
    public void init(){
        flywheelMotor=hardwareMap.get(DcMotorEx.class, "shooterMotor");
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        tServo.init(hardwareMap);
        intake.init(hardwareMap);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);
        telemetry.addLine("Init complete");
    }

    @Override
    public void loop() {

        boolean currentaButtonState = gamepad1.a;

        if (currentaButtonState && !lastaButtonState) {
            intakeON = !intakeON;
        }
        if (gamepad1.yWasPressed()){
            if(curTargetVelocity==highVelocity){
                curTargetVelocity=lowVelocity;
            } else {curTargetVelocity=highVelocity;}
        }

        if(gamepad1.bWasPressed()){
            stepIndex=(stepIndex+1)%stepSizes.length;
        }
        if(gamepad1.dpadLeftWasPressed()){
            F-=stepSizes[stepIndex];
        }
        if(gamepad1.dpadRightWasPressed()){
            F+=stepSizes[stepIndex];
        }

        if(gamepad1.dpadUpWasPressed()){
            P+=stepSizes[stepIndex];
        }
        if(gamepad1.dpadDownWasPressed()){
            P-=stepSizes[stepIndex];
        }

        if (intakeON) {
            intake.spinner(1);
            tServo.intake(1);
        } else {
            intake.spinner(0);
            tServo.intake(0);
        }

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);
        flywheelMotor.setVelocity(curTargetVelocity);

        double curVelocity = flywheelMotor.getVelocity();
        double error = curTargetVelocity - curVelocity;



        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", "%.2f", curVelocity);
        telemetry.addData("Error", "%.2f",error);
        telemetry.addLine("------------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning P", "%.4f (D-Pad L/R)", F);
        telemetry. addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);
    }

}
