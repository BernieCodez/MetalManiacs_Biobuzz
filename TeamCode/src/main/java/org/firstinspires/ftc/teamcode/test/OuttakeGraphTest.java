package org.firstinspires.ftc.teamcode.test;
import org.firstinspires.ftc.teamcode.teleop.BallCounter;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.panels.Panels;
import com.bylazar.telemetry.Plugin;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import static org.firstinspires.ftc.teamcode.Config.*;
import static org.firstinspires.ftc.teamcode.Config.FLYWHEEL_KD;
import static org.firstinspires.ftc.teamcode.Config.FLYWHEEL_KF;

import org.firstinspires.ftc.teamcode.controllers.OuttakeController;
import org.firstinspires.ftc.teamcode.hardware.Flywheel;
import org.firstinspires.ftc.teamcode.hardware.Gate;
import org.firstinspires.ftc.teamcode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.util.RumbleGamepad;

//v uncommenting this will hide it on the driver station
//@Disabled
@Configurable
@TeleOp(name = "Outtake Graph Test", group = "A - Test")
public class OuttakeGraphTest extends LinearOpMode {
    private BallCounter ballCounter;
    private OuttakeController outtake;
    private RumbleGamepad driver;
    private IntakeTransfer intakeTransfer;
    public static double TARGET_VELOCITY;
    private final TelemetryManager panelsTelemetry =
            Plugin.INSTANCE.getManager();

    @Override
    public void runOpMode() {
        ballCounter = new BallCounter(hardwareMap);

        driver = new RumbleGamepad(gamepad1);
        outtake = new OuttakeController(hardwareMap,ballCounter);
        intakeTransfer = new IntakeTransfer(hardwareMap);

        telemetry.addLine("Outtake Controller");

        waitForStart();

        while (opModeIsActive()) {
            driver.update();

            if (driver.isDown(RumbleGamepad.Trigger.RIGHT_TRIGGER)){
                outtake.startBurst();
            }
            outtake.update();
            double currentVelocity = outtake.flywheel.getVelocity();

            double error = TARGET_VELOCITY - currentVelocity;

            intakeTransfer.setPower(1);

            panelsTelemetry.debug(
                    "Current Velocity: " + currentVelocity,
                    "Target Velocity: " + TARGET_VELOCITY,
                    "Error: " + error
            );

            //telemetry
            telemetry.addData("Target Velocity", "%.2f ticks/s", TARGET_VELOCITY);
            telemetry.addData("Current Velocity", "%.2f ticks/s", currentVelocity);
            telemetry.addData("Error", "%.2f ticks/s", error);
            telemetry.addData("Power", "%.3f", outtake.flywheel.getPower());
            telemetry.addLine("");
            telemetry.addData("kP", outtake.flywheel.CURRENT_FLYWHEEL_KP);
            telemetry.addData("kI", FLYWHEEL_KI);
            telemetry.addData("kD", FLYWHEEL_KD);
            telemetry.addData("kF", FLYWHEEL_KF);
            telemetry.addLine("");

            panelsTelemetry.update(telemetry);
        }
        outtake.flywheel.stop();
        intakeTransfer.stop();
    }
}
