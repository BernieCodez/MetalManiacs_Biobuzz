package org.firstinspires.ftc.teamcode.controllers;
import static org.firstinspires.ftc.teamcode.Config.*;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.hardware.FlowerIntake;
import org.firstinspires.ftc.teamcode.hardware.IntakeTransfer;
public class IntakeTransferController {
    private static final double JAM_CONFIRM_MS = 150;
    private static final double JAM_STOP_MS = 100;
    private static final double JAM_REST_MS = 1000;
    private static final double JAM_REVERSE_MS = 300;
    private static final double JAM_REVERSE_POWER = 0.6;
    private static final double JAM_CLEAR_MS = 2000;
    private static final int JAMS_BEFORE_REST = 3;

    private enum JamState {RUNNING, STOPPED, REVERSING}

    private JamState jamState = JamState.RUNNING;
    private long jamStateStart = 0;
    private long overCurrentStart = 0;
    private boolean overCurrent = false;
    private long lastRecoveryEnd = 0;
    private int jamsInARow = 0;
    private int jamCount = 0;

    public IntakeTransfer intakeTransfer;
    public FlowerIntake flowerIntake;
    public double targetPower = 0;
    public double currentPower = 0;
    private long lastUpdateTime = 0;


    public IntakeTransferController(HardwareMap hardwareMap){
        intakeTransfer = new IntakeTransfer(hardwareMap);
        flowerIntake = new FlowerIntake(hardwareMap);
        lastUpdateTime = System.nanoTime();
    }

    public void update(){
        long currentTime = System.nanoTime();
        double deltaTime = (currentTime - lastUpdateTime) / 1_000_000_000.0;
        lastUpdateTime = currentTime;

        if (updateJamRecovery(currentTime)) {
            intakeTransfer.setPower(currentPower);
            flowerIntake.update();
            return;
        }

        double maxChange = RAMP_RATE * deltaTime;
        double difference = targetPower - currentPower;

        if (Math.abs(difference) <= maxChange) {
            currentPower = targetPower; //maintain speed because already there
        } else {
            currentPower += Math.signum(difference) * maxChange; //ramp if not there
        }
        intakeTransfer.setPower(currentPower);

        //update flower wedge
        flowerIntake.update();
    }

    private boolean updateJamRecovery(long now) {
        if (targetPower == 0) {
            jamState = JamState.RUNNING;
            overCurrent = false;
            return false;
        }

        switch (jamState) {
            case STOPPED:
                currentPower = 0;
                double stopMs = jamsInARow >= JAMS_BEFORE_REST ? JAM_REST_MS : JAM_STOP_MS;
                if (millisSince(jamStateStart, now) >= stopMs) {
                    if (jamsInARow >= JAMS_BEFORE_REST) jamsInARow = 0;
                    jamState = JamState.REVERSING;
                    jamStateStart = now;
                }
                return true;
            case REVERSING:
                currentPower = -Math.signum(targetPower) * JAM_REVERSE_POWER;
                if (millisSince(jamStateStart, now) >= JAM_REVERSE_MS) {
                    currentPower = 0;
                    jamState = JamState.RUNNING;
                    lastRecoveryEnd = now;
                }
                return true;
            default:
                if (!intakeTransfer.isJamming()) {
                    overCurrent = false;
                    if (millisSince(lastRecoveryEnd, now) >= JAM_CLEAR_MS) jamsInARow = 0;
                    return false;
                }
                if (!overCurrent) {
                    overCurrent = true;
                    overCurrentStart = now;
                }
                if (millisSince(overCurrentStart, now) < JAM_CONFIRM_MS) return false;
                overCurrent = false;
                jamsInARow++;
                jamCount++;
                jamState = JamState.STOPPED;
                jamStateStart = now;
                currentPower = 0;
                return true;
        }
    }

    private double millisSince(long start, long now) {
        return (now - start) / 1_000_000.0;
    }

    private double requestedPower() {
        return jamState == JamState.RUNNING ? intakeTransfer.getPower() : targetPower;
    }

    public int getJamCount(){return jamCount;}

    public boolean isClearingJam(){return jamState != JamState.RUNNING;}

    public double getCurrent(){return intakeTransfer.getCurrent();}

    public void toggleForward(){
        if (requestedPower() <= 0){ //if its in reverse cut immediately to forward
            targetPower = MAX_INTAKE_TRANSFER_POWER;
        } else {
            targetPower = 0;
        }
    }

    public void toggleReverse(){
        if (requestedPower() >= 0){
            targetPower = -MAX_INTAKE_TRANSFER_POWER;
        } else {
            targetPower = 0;
        }
    }

    public void stop(){targetPower = 0;}
    public void setPower(double power){
        targetPower = power;
    }
    public boolean isOn(){return Math.abs(intakeTransfer.getPower())>0;}
    public double getPower(){return intakeTransfer.getPower();}
    public void toggleFlowerIntake(){
        flowerIntake.toggle();
    }

    public void flowerIntakeDown(){
        flowerIntake.down();
    }

    public void flowerIntakeUp(){
        flowerIntake.up();
    }

    public void lockFlowerIntakeDown(){
        flowerIntake.lockDown();
    }

    public void setFlowerIntakePressing(boolean pressing){
        flowerIntake.setPressing(pressing);
    }

    public void lockFlowerIntakeUp(){
        flowerIntake.lockUp();
    }
}
