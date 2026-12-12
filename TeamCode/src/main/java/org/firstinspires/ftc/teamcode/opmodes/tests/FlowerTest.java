package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Flower Test", group = "Tests")
public class FlowerTest extends NextOpMode {
    private final Pose startPose = new Pose(72, 72, Math.toRadians(180));
    private final Robot robot;
    private double pos = 0.5;
    private CommandGamepad driver = new CommandGamepad(gamepad1);

    public FlowerTest(Robot robot) {
        super(robot);
        this.robot=robot;

        robot.getFollower().setPose(startPose);
        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic(){
        TelemetryHandler.update();
    }

    @Override
    public void start() {
        TelemetryHandler.log("Status", "Running");
        driver.rightBumper().onTrue(instant(() -> robot.setFlowerPosition(pos)));
        driver.leftBumper().onTrue(instant(robot::toggleFlower));
        driver.dpadUp().onTrue(instant(() -> pos+=0.1));
        driver.dpadDown().onTrue(instant(() -> pos-=0.1));
        driver.dpadRight().onTrue(instant(() -> pos+=0.01));
        driver.dpadLeft().onTrue(instant(() -> pos-=0.01));
        //        robot.getFlywheel().activate().schedule();
        //        robot.getTurret().activate().schedule();
    }

    @Override
    public void periodic() {
        robot.getFollower().update();
        TelemetryHandler
                .logf("Position -> %.2f", pos)
                .update();
    }
}
