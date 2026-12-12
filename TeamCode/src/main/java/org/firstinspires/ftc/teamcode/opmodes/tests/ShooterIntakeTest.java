package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;

import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Shooter Intake Test", group = "Tests")
public class ShooterIntakeTest extends NextOpMode {
    private final Pose startPose = new Pose(72, 72, Math.toRadians(180));
    private final Robot robot;
    private CommandGamepad driver = new CommandGamepad(gamepad1);
    private double rpm = 3300;

    public ShooterIntakeTest(Robot robot) {
        super(robot);
        this.robot = robot;

        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic() {
        TelemetryHandler.update();
    }

    @Override
    public void start() {
        robot.closeGate();
        TelemetryHandler.log("Status", "Running");
        driver.rightBumper().onTrue(instant(robot::feed));
        driver.a().onTrue(instant(robot::intake));
        driver.leftBumper().onTrue(instant(robot::stopIntake));
        driver.start().onTrue(instant(robot::outtake));
        driver.x().onTrue(instant(() -> robot.spinRPM(rpm)));
        driver.y().onTrue(instant(robot::stopSpin));
        driver.dpadUp().onTrue(instant(() -> rpm += 50));
        driver.dpadDown().onTrue(instant(() -> rpm -= 50));
        driver.dpadLeft().onTrue(instant(robot::openGate));
        driver.b().onTrue(robot.shootAll());
    }

    @Override
    public void periodic() {
        TelemetryHandler
                .log("velocity (rpm)", rpm)
                .log("current rpm", robot.getFlywheel().getRPM())
                .update();
    }
}
