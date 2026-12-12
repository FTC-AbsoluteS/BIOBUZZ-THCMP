package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.Aimer;
import org.firstinspires.ftc.teamcode.utils.RobotConfig;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "TeleOp", group = "Game")
public class TeleOp extends NextOpMode {
    private final Robot robot;
    private CommandGamepad driver = new CommandGamepad(gamepad1);
    private CommandGamepad command = new CommandGamepad(gamepad2);
    private boolean disableAim = false;

    public TeleOp(Robot robot) {
        super(robot);
        this.robot = robot;

        if (RobotConfig.lastOpModeWasAuto) robot.getFollower().setPose(RobotConfig.currentPose);

        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic() {
        TelemetryHandler.update();
    }

    @Override
    public void start() {
        instant(robot.getTurret()::resetZero).schedule();
        robot.init();
        robot.intake();
        robot.preSpin().schedule();
        robot.startTimer();
//        robot.autoAim().schedule();
        TelemetryHandler.log("Status", "Running");
        robot.startDrive(gamepad1);
        driver.a().onTrue(robot.shootTele(gamepad1, disableAim));
        driver.b().onTrue(instant(robot::toggleIntake));
        driver.x().onTrue(instant(robot::outtake));
        driver.x().onFalse(instant(robot::intake));
        driver.y().onTrue(instant(robot::toggleFlower));
//        driver.dpadUp().onTrue(robot.resetPose());
        driver.rightBumper().onTrue(robot.goToPresetRight(gamepad1));
        driver.leftBumper().onTrue(robot.goToPresetLeft(gamepad1));

        command.dpadRight().whileTrue(robot.getTurret().holdNudge(15.0));
        command.dpadLeft().whileTrue(robot.getTurret().holdNudge(-15.0));
        command.start().onTrue(robot.resetPoseAuto());
        command.rightBumper().onTrue(robot.closeEarly());
        command.x().onTrue(instant(() -> robot.pedroOffsetX(-0.5)));
        command.b().onTrue(instant(() -> robot.pedroOffsetX(0.5)));
        command.a().onTrue(instant(() -> robot.pedroOffsetY(-0.5)));
        command.y().onTrue(instant(() -> robot.pedroOffsetY(0.5)));
        command.leftBumper().onTrue(instant(() -> disableAim=!disableAim));
    }

    @Override
    public void periodic() {
//        if (robot.isInShootingZone()) { robot.spinRPM(3100); }
        robot.getAimer().periodic(robot.getRobotZone());
        TelemetryHandler
                .log("Current Preset", RobotConfig.currentPreset)
                .log("Is in Zone", robot.isInShootingZone())
                .log("Aim Disabled", disableAim)
//                .log("disttogoal: ", Aimer.getDistToTarget(robot.getFollower().pose(), RobotConfig.currentGoal))
                .update();
    }
}
