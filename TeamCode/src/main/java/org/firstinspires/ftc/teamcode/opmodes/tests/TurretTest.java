package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Turret Test", group = "Tests")
public class TurretTest extends NextOpMode {
    private final Pose startPose = new Pose(62, 7.2, Math.toRadians(180));
    private final Robot robot;
    private CommandGamepad gp1 = new CommandGamepad(gamepad1);

    private double angle=0;

    public TurretTest(Robot robot) {
        super(robot);
        this.robot = robot;

        robot.getFollower().setPose(startPose);
        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic() {
        TelemetryHandler.update();
    }

    @Override
    public void start() {
        TelemetryHandler.log("Status", "Running");
        gp1.dpadUp().onTrue(instant(()->angle+=5));
        gp1.dpadDown().onTrue(instant(()->angle-=5));
        gp1.a().onTrue(instant(() -> robot.aim()));
    }

    @Override
    public void periodic() {
//        robot.getFollower().update();
        TelemetryHandler
                .log("control: dpad up/down angle, start move motor")
                .log("angle", angle)
//                .logf("i have this bs %s", "yea")
                .update();
    }
}
