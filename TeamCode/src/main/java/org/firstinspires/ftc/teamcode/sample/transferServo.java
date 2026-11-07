package org.firstinspires.ftc.teamcode.sample;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class transferServo {
    private CRServo tServo;

    public void init(HardwareMap hwMap){
        tServo = hwMap.get(CRServo.class, "tServo");

    }

    public void intake(double power){
        tServo.setPower(power);
    }
}
