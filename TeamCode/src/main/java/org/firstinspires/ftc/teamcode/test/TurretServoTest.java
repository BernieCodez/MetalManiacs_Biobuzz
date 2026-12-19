package org.firstinspires.ftc.teamcode.test;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.RumbleGamepad;

@TeleOp(name = "Turret Tester", group = "A - Test")
public class TurretServoTest extends LinearOpMode {
    public Servo hood;
    public Servo turret;
    public RumbleGamepad driver;


    @Override
    public void runOpMode() throws InterruptedException {
        hood = hardwareMap.get(Servo.class, "hood");
        turret = hardwareMap.get(Servo.class, "turret");
        driver = new RumbleGamepad(gamepad1);

        waitForStart();
        while (opModeIsActive()) {
            double hoodPosition = driver.leftX() * 0.5 + 0.5;
            double turretPosition = driver.rightX() * 0.5 + 0.5;

            hood.setPosition(hoodPosition);
            turret.setPosition(turretPosition);

            telemetry.addData("Hood Position", hood.getPosition());
            telemetry.addData("Turret Position", turret.getPosition());
            telemetry.update();
        }
    }
}
