package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Drivetrain Test", group = "Tests")
public class DrivetrainTest extends NextOpMode {
        private final Pose startPose = new Pose(72, 72, Math.toRadians(180));
        private final Robot robot;
        private CommandGamepad driver = new CommandGamepad(gamepad1);

        public DrivetrainTest(Robot robot) {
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
            robot.startDrive(gamepad1);
            driver.rightBumper().onTrue(instant(() -> robot.switchCentric(gamepad1)));
        }

        @Override
        public void periodic() {
            robot.getFollower().update();
            TelemetryHandler
                    .log("Pose", robot.getFollower().pose())
                    .update();
        }
}
