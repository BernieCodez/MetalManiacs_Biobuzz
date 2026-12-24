package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.controllers.OuttakeController;

@Configurable
public class AutoShooter {

    public static long SHOT_OPEN_MS = 1600;
    public static long SHOT_GAP_MS = 400;
    public static int GATE_OPENS_PER_SHOOT = 1;
    public static boolean NECTAR_GATE_ONLY = false;
    public static double SHOT_FLYWHEEL_VELOCITY = 1120;
    public static boolean RAMP_ENABLED = false;
    public static double RAMP_START_MS = 30;
    public static double RAMP_DURATION_MS = 5000;
    public static double RAMP_AMOUNT = 300;

    private final OuttakeController outtake;
    private final ElapsedTime gateTimer = new ElapsedTime();
    private boolean gateOpen = false;
    private Double baseVelocityOverride = null;

    public AutoShooter(OuttakeController outtake) {
        this.outtake = outtake;
    }

    public void setBaseVelocity(double velocity) {
        baseVelocityOverride = velocity;
    }

    public void clearBaseVelocity() {
        baseVelocityOverride = null;
    }

    public double baseVelocity() {
        return baseVelocityOverride != null ? baseVelocityOverride : SHOT_FLYWHEEL_VELOCITY;
    }

    public void openGate() {
        if (NECTAR_GATE_ONLY) {
            outtake.fireNectar();
        } else {
            outtake.fire();
        }
        gateOpen = true;
        gateTimer.reset();
    }

    public void closeGate() {
        outtake.close();
        gateOpen = false;
    }

    public double targetVelocity() {
        if (!RAMP_ENABLED || !gateOpen) return baseVelocity();
        double msIntoRamp = gateTimer.milliseconds() - RAMP_START_MS;
        if (msIntoRamp <= 0) return baseVelocity();
        double fraction = 1;
        if (RAMP_DURATION_MS > 0) {
            fraction = Math.min(1, msIntoRamp / RAMP_DURATION_MS);
        }
        return baseVelocity() + RAMP_AMOUNT * fraction;
    }

    public void update() {
        outtake.flywheel.setVelocity(targetVelocity());
        outtake.flywheel.update();
    }

    public double currentVelocity(){return outtake.flywheel.getAverageVelocity();}
    public double getRightVelocity(){return outtake.flywheel.getRightVelocity();}
    public double getLeftVelocity(){return outtake.flywheel.getLeftVelocity();}
}
