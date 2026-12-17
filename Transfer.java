package org.firstinspires.ftc.teamcode.Test.dtf_base_libraries.HardwareControllers;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    CRServo[] intakeMechs;

    public Transfer(HardwareMap map, String[] names, boolean[] isReversed){
        intakeMechs = new CRServo[intakeMechs.length];
        for(int x = 0; x < intakeMechs.length; x++){
            intakeMechs[x] = map.get(CRServo.class, names[x]);
            if(isReversed[x]){
                intakeMechs[x].setDirection(DcMotorEx.Direction.REVERSE);
            }
        }

    }





    public void turnOn(){
        for(CRServo mech: intakeMechs){
            mech.setPower(1);
        }
    }

    public void turnOff(){
        for(CRServo mech: intakeMechs){
            mech.setPower(0);
        }
    }

}
