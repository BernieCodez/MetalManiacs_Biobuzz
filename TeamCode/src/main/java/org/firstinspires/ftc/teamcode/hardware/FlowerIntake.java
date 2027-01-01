
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import static org.firstinspires.ftc.teamcode.Config.*;

public class FlowerIntake {

    private Servo rightWedge;
    private Servo leftWedge;
    private boolean wedgeUp = true;
    private boolean locked = false;
    private boolean pressing = false;
    private double pressAmount = WEDGE_PRESS_AMOUNT;
    public FlowerIntake(HardwareMap hardwareMap) {
        rightWedge = hardwareMap.get(Servo.class, RIGHT_WEDGE);
        leftWedge = hardwareMap.get(Servo.class, LEFT_WEDGE);
    }

    public void down(){
        if (!locked) wedgeUp = false;
    }

    public void up(){
        if (!locked) wedgeUp = true;
    }

    public void lockDown(){
        locked = true;
        wedgeUp = false;
    }

    public void setPressing(boolean pressing){
        this.pressing = pressing;
    }

    public void setPressAmount(double pressAmount){
        this.pressAmount = pressAmount;
    }

    public void lockUp(){
        locked = true;
        pressing = false;
        wedgeUp = true;
    }

    public void toggle(){
        if (!locked) wedgeUp = !wedgeUp;
    }
    public void update(){
        double press = pressing ? pressAmount : 0;
        rightWedge.setPosition(wedgeUp ? RIGHT_WEDGE_UP : RIGHT_WEDGE_DOWN + press * Math.signum(RIGHT_WEDGE_DOWN - RIGHT_WEDGE_UP));
        leftWedge.setPosition(wedgeUp ? LEFT_WEDGE_UP : LEFT_WEDGE_DOWN + press * Math.signum(LEFT_WEDGE_DOWN - LEFT_WEDGE_UP));
    }

    public double getRightPosition(){
        return rightWedge.getPosition();
    }

    public double getLeftPosition(){
        return leftWedge.getPosition();
    }
}