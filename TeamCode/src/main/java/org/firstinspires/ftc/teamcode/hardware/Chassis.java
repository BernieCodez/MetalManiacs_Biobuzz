
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.teamcode.Config.*;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Chassis {

    public DcMotorEx frontRight;
    public DcMotorEx frontLeft;
    public DcMotorEx backRight;
    public DcMotorEx backLeft;
    public Chassis(HardwareMap hardwareMap) {
        frontRight = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT_WHEEL);
        frontLeft = hardwareMap.get(DcMotorEx.class, FRONT_LEFT_WHEEL);
        backRight = hardwareMap.get(DcMotorEx.class, BACK_RIGHT_WHEEL);
        backLeft = hardwareMap.get(DcMotorEx.class, BACK_LEFT_WHEEL);

        frontLeft.setCurrentAlert(10, CurrentUnit.AMPS);
        frontRight.setCurrentAlert(10, CurrentUnit.AMPS);
        backRight.setCurrentAlert(10, CurrentUnit.AMPS);
        backLeft.setCurrentAlert(10, CurrentUnit.AMPS);

    }

    public double getFrontLeftCurrent(){
        return frontLeft.getCurrent(CurrentUnit.AMPS);
    }
    public double getFrontRightCurrent(){
        return frontRight.getCurrent(CurrentUnit.AMPS);
    }
    public double getBackLeftCurrent(){
        return backLeft.getCurrent(CurrentUnit.AMPS);
    }
    public double getBackRightCurrent(){
        return backRight.getCurrent(CurrentUnit.AMPS);
    }

    public double getFrontLeftVelocity(){return frontLeft.getVelocity();}
    public double getFrontRightVelocity(){return frontRight.getVelocity();}
    public double getBackLeftVelocity(){return backLeft.getVelocity();}
    public double getBackRightVelocity(){
        return backRight.getVelocity();
    }

    public double getFrontLeftPower(){return frontLeft.getPower();}
    public double getFrontRightPower(){return frontRight.getPower();}
    public double getBackLeftPower(){return backLeft.getPower();}
    public double getBackRightPower(){
        return backRight.getPower();
    }

    public boolean isJamming(){
        return frontRight.isOverCurrent() || frontLeft.isOverCurrent() || backLeft.isOverCurrent() || backRight.isOverCurrent();
    }
}