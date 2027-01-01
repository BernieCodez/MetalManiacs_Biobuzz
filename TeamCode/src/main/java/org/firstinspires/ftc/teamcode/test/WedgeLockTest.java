package org.firstinspires.ftc.teamcode.test;

import static org.firstinspires.ftc.teamcode.Config.WEDGE_PRESS_AMOUNT;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.FlowerIntake;

@TeleOp(name = "Wedge Lock Test", group = "A - Test")
public class WedgeLockTest extends LinearOpMode {
    private static final double PRESS_STEP = 0.01;
    private static final double MAX_PRESS = 0.10;

    @Override
    public void runOpMode() {
        FlowerIntake wedge = new FlowerIntake(hardwareMap);
        ElapsedTime pressTimer = new ElapsedTime();
        double pressAmount = WEDGE_PRESS_AMOUNT;
        boolean pressing = false;
        String state = "UP, not locked";
        int raiseAttempts = 0;
        boolean lastA = false, lastB = false, lastX = false, lastY = false;
        boolean lastUp = false, lastDown = false;

        telemetry.addLine("The wedge goes UP when you press start.");
        telemetry.addLine("Only the wedge servos move in this test.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;

            if (a && !lastA) {
                wedge.lockDown();
                wedge.setPressing(true);
                if (!pressing) pressTimer.reset();
                pressing = true;
                raiseAttempts = 0;
                state = "LOCKED DOWN, pressing";
            }
            if (x && !lastX) {
                wedge.lockDown();
                wedge.setPressing(false);
                pressing = false;
                raiseAttempts = 0;
                state = "LOCKED DOWN, no press";
            }
            if (y && !lastY) {
                wedge.lockUp();
                pressing = false;
                raiseAttempts = 0;
                state = "LOCKED UP";
            }
            if (b && !lastB) {
                wedge.up();
                raiseAttempts++;
            }
            if (up && !lastUp) pressAmount = Math.min(MAX_PRESS, pressAmount + PRESS_STEP);
            if (down && !lastDown) pressAmount = Math.max(0, pressAmount - PRESS_STEP);
            wedge.setPressAmount(pressAmount);
            wedge.update();

            lastA = a;
            lastB = b;
            lastX = x;
            lastY = y;
            lastUp = up;
            lastDown = down;

            telemetry.addData("Wedge", state);
            telemetry.addData("Press amount", "%.2f", pressAmount);
            telemetry.addData("Pressing for", "%.0f s", pressing ? pressTimer.seconds() : 0);
            telemetry.addData("Normal raise tries", raiseAttempts);
            telemetry.addData("Right servo target", "%.2f", wedge.getRightPosition());
            telemetry.addData("Left servo target", "%.2f", wedge.getLeftPosition());
            telemetry.addLine();
            telemetry.addLine("A / Cross: lock down and press");
            telemetry.addLine("X / Square: lock down, no press");
            telemetry.addLine("B / Circle: try a normal raise");
            telemetry.addLine("Y / Triangle: raise the wedge");
            telemetry.addLine("Dpad up / down: press amount");
            telemetry.update();
        }
    }
}
