package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.commands.Commands.instant;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Shooter Test", group = "Tests")
public class ShooterTest extends NextOpMode {

    private final Robot robot;
    private final CommandGamepad gp1 = new CommandGamepad(gamepad1);
    private double rpm = 3000;

    public ShooterTest(Robot robot) {
        super(robot);
        this.robot = robot;

        TelemetryHandler.init(telemetry);
    }

    @Override
    public void start() {
        TelemetryHandler.log("Status", "Running");

        gp1.dpadUp().onTrue(instant(() -> rpm += 100));
        gp1.dpadDown().onTrue(instant(() -> rpm = Math.max(0, rpm - 100)));

        gp1.start().onTrue(instant(() -> robot.getFlywheel().spin(rpm)));
        gp1.a().onTrue(instant(() -> robot.getFlywheel().stop()));

        gp1.b().onTrue(robot.shootAll());
    }

    @Override
    public void periodic() {
        TelemetryHandler
                .log("Controls", "D-pad: RPM | START: Apply | A: Stop")
                .log("RPM Setting", rpm)
                .log("Flywheel Current RPM", robot.getFlywheel().getRPM())
                .update();
    }
}