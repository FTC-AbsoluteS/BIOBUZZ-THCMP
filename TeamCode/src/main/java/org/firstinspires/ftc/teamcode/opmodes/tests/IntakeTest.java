package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Intake Test", group = "Tests")
public class IntakeTest extends NextOpMode {
    private final Pose startPose = new Pose(72, 72, Math.toRadians(180));
    private final Robot robot;
    private CommandGamepad driver = new CommandGamepad(gamepad1);


    public IntakeTest(Robot robot) {
        super(robot);
        this.robot = robot;
    }

    @Override
    public void disabledPeriodic(){

    }

    @Override
    public void start() {
        TelemetryHandler.log("Status", "Running");
        driver.rightBumper().onTrue(instant(robot::intake));
        driver.leftBumper().onTrue(instant(robot::stopIntake));
    }

    @Override
    public void periodic() {
        TelemetryHandler.update();
    }
}
