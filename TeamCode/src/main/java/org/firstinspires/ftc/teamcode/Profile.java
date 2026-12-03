package org.firstinspires.ftc.teamcode;
import org.firstinspires.ftc.teamcode.util.RumbleGamepad.*;
public class Profile {
    public Trigger FIRE = Trigger.RIGHT_TRIGGER;
    public Button ALLIANCE_COLOR = Button.START;
    public Button RESET_YAW = Button.Y; //triangle
    public Button FIELD_CENTRIC = Button.LEFT_STICK;
    public Button REMOVE_DRIFT = Button.X; //square
    public Button INTAKE_FORWARD = Button.RIGHT_BUMPER;
    public Button INTAKE_REVERSE = Button.LEFT_BUMPER;
    public Button TOGGLE_AUTOAIM = Button.A; //cross
    public Button TURN_180 = Button.B; //circle
    public Trigger INTAKE_FLOWER_TOGGLE = Trigger.LEFT_TRIGGER; //circle
    public Button TOGGLE_SPEED = Button.DPAD_LEFT;
    public Button TO_CLOSEST_RADIUS = Button.DPAD_DOWN;

    public String name;

    public Profile(){}

    public Profile(String name){
        this.name = name;
    }
}
