
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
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

    public double frontLeftCurrent(){
        return frontLeft.getCurrent(CurrentUnit.AMPS);
    }
    public double frontRightCurrent(){
        return frontRight.getCurrent(CurrentUnit.AMPS);
    }
    public double backLeftCurrent(){
        return backLeft.getCurrent(CurrentUnit.AMPS);
    }
    public double backRightCurrent(){
        return backRight.getCurrent(CurrentUnit.AMPS);
    }

    public boolean isJamming(){
        return frontRight.isOverCurrent() || frontLeft.isOverCurrent() || backLeft.isOverCurrent() || backRight.isOverCurrent();
    }
}