package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Intake Gate Test", group = "Tests")
public class IntakeGateTest extends NextOpMode {
    private final Pose startPose = new Pose(72, 72, Math.toRadians(180));
    private final Robot robot;
    private CommandGamepad driver = new CommandGamepad(gamepad1);
    private double pos = 0;


    public IntakeGateTest(Robot robot) {
        super(robot);
        this.robot = robot;

        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic(){

    }

    @Override
    public void start() {
        TelemetryHandler.log("Status", "Running");
        driver.rightBumper().onTrue(instant(robot::intake));
        driver.leftBumper().onTrue(instant(robot::stopIntake));
        driver.a().onTrue(instant(() -> robot.setGatePosition(pos)));
        driver.dpadUp().onTrue(instant(() -> pos+=0.1));
        driver.dpadDown().onTrue(instant(() -> pos-=0.1));
        driver.dpadRight().onTrue(instant(() -> pos+=0.01));
        driver.dpadLeft().onTrue(instant(() -> pos-=0.01));
    }

    @Override
    public void periodic() {
        TelemetryHandler
                .log("Pos", pos)
                .update();
    }
}
