package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor.Direction;
import dev.nextftc.hardware.lynx.NextLynxModule;

public class RobotConfig {
    public static double robotWidth = 12.5;
    public static double robotLength = 17;
    public static boolean lastOpModeWasAuto = false;
    public static double driveSpeed = 1;
    public static Pose currentGoal = Aimer.goalBottom;
    public static Pose currentPreset = Aimer.presetBottom;
    public static Pose currentPose = new Pose(72, 72, 180);
    public static double aimAngle = 0;

    public static String frontLeftName = "fl";
    public static Direction frontLeftDirection = Direction.FORWARD;


    public static String frontRightName = "fr";
    public static Direction frontRightDirection = Direction.REVERSE;


    public static String backLeftName = "bl";
    public static Direction backLeftDirection = Direction.FORWARD;

    public static String backRightName = "br";
    public static Direction backRightDirection = Direction.REVERSE;

    public static String flywheelMotor = "fly";
    public static Direction flywheelDirection = Direction.FORWARD;

    public static String turretMotor = "turret";
    public static Direction turretDirection = Direction.FORWARD;

    public static String intakeMotorLeft = "il";
    public static Direction intakeDirectionLeft = Direction.FORWARD;

    public static String intakeMotorRight = "ir";
    public static Direction intakeDirectionRight = Direction.FORWARD;

    public static String flowerLeft = "fll";
    public static Direction flowerLeftDirection = Direction.REVERSE;
    public static String flowerRight = "flr";
    public static Direction flowerRightDirection = Direction.FORWARD;

    public static String gateServo = "gate";
    public static String angler = "angle";
}