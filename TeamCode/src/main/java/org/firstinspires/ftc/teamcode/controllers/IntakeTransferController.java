package org.firstinspires.ftc.teamcode.controllers;
import org.firstinspires.ftc.teamcode.teleop.BallCounter;
import static org.firstinspires.ftc.teamcode.Config.*;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.hardware.FlowerIntake;
import org.firstinspires.ftc.teamcode.hardware.IntakeTransfer;
public class IntakeTransferController {
    public BallCounter ballCounter;
    public IntakeTransfer intakeTransfer;
    public FlowerIntake flowerIntake;
    public double targetPower = 0;

    public double currentPower = 0;
    private double requestedPower = 0;

    private long lastUpdateTime = 0;


    public IntakeTransferController(HardwareMap hardwareMap, BallCounter ballCounter){
        intakeTransfer = new IntakeTransfer(hardwareMap);
        flowerIntake = new FlowerIntake(hardwareMap);
        this.ballCounter = ballCounter;
        lastUpdateTime = System.nanoTime();


    }



    public void update() {
        long currentTime = System.nanoTime();
        double deltaTime = (currentTime - lastUpdateTime) / 1_000_000_000.0;
        lastUpdateTime = currentTime;

        // Stop if the intake detects a jam.
        if (intakeTransfer.isJamming()) {
            stop();
        }

        // Stop forward intake when 4 balls are stored.
        // Keep requestedPower so it can resume after a shot.
        if (ballCounter.isFull() && requestedPower > 0) {
            targetPower = 0;
        } else {
            targetPower = requestedPower;
        }

        // Smoothly ramp motor power.
        double maxChange = RAMP_RATE * deltaTime;
        double difference = targetPower - currentPower;

        if (Math.abs(difference) <= maxChange) {
            currentPower = targetPower;
        } else {
            currentPower += Math.signum(difference) * maxChange;
        }

        intakeTransfer.setPower(currentPower);
        flowerIntake.update();
    }

    public void toggleForward() {
        if (requestedPower <= 0) {
            requestedPower = MAX_INTAKE_TRANSFER_POWER;
        } else {
            requestedPower = 0;
        }

        targetPower = requestedPower;
    }


    public void toggleReverse() {
        if (requestedPower >= 0) {
            requestedPower = -MAX_INTAKE_TRANSFER_POWER;
        } else {
            requestedPower = 0;
        }
        targetPower = requestedPower;
    }


    public void stop() {
        requestedPower = 0;
        targetPower = 0;
    }
    public void setPower(double power) {
        requestedPower = power;
        targetPower = power;
    }
    public boolean isOn(){return Math.abs(intakeTransfer.getPower())>0;}
    public double getPower(){return intakeTransfer.getPower();}
    public double getCurrent() {
        return intakeTransfer.getCurrent();
    }
    public void toggleFlowerIntake(){
        flowerIntake.toggle();
    }

    public void flowerIntakeDown(){
        flowerIntake.down();
    }

    public void flowerIntakeUp(){
        flowerIntake.up();
    }
}
