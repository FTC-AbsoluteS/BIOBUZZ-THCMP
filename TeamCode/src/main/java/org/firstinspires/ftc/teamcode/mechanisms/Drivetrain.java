package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.teamcode.pedro.Constants.drivetrainConfig;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.teamcode.utils.RobotConfig;
//import org.firstinspires.ftc.teamcode.helpers.Alliance;
//import org.firstinspires.ftc.teamcode.helpers.drivetrains.MecanumHeadingLock;
//import org.firstinspires.ftc.teamcode.opmodes.teleop.Tele;

import dev.nextftc.control.drive.DriveInput;
import dev.nextftc.control.drive.MecanumKinematics;
import dev.nextftc.control.drive.MecanumWheelPowers;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.v2.pedro.constants.NextMecanum;

public class Drivetrain implements Mechanism {
    private final PolygonZone robotZone = new PolygonZone(RobotConfig.robotWidth, RobotConfig.robotLength);

    public Drivetrain() {
        frontLeft.setDirection(RobotConfig.frontLeftDirection);
        frontRight.setDirection(RobotConfig.frontRightDirection);
        backLeft.setDirection(RobotConfig.backLeftDirection);
        backRight.setDirection(RobotConfig.backRightDirection);
    }

    public final NextMotor frontLeft = new NextMotor(RobotConfig.frontLeftName);
    public final NextMotor frontRight = new NextMotor(RobotConfig.frontRightName);
    public final NextMotor backLeft = new NextMotor(RobotConfig.backLeftName);
    public final NextMotor backRight = new NextMotor(RobotConfig.backRightName);

    private Command driveCommand;
    private boolean isCentric = false;

    private final MecanumKinematics kinematics = new MecanumKinematics();

    public void startDrive(Follower follower, Gamepad gamepad) {
        driveCommand = isCentric
                ? DriveCommands.mecanumDriveFieldCentric(frontLeft, frontRight, backLeft, backRight, gamepad, () -> follower.pose().heading())
                : infinite(() -> {
            MecanumWheelPowers p = kinematics.calculate(new DriveInput(-gamepad.left_stick_y, gamepad.left_stick_x, gamepad.right_stick_x * 0.85));
            frontLeft.setThrottle(p.getFrontLeft());
            frontRight.setThrottle(p.getFrontRight());
            backLeft.setThrottle(p.getBackLeft());
            backRight.setThrottle(p.getBackRight());
        });
        driveCommand.schedule();
    }

    public void stopDrive() {
        if (driveCommand != null) driveCommand.cancel();

        frontLeft.setThrottle(0.0);
        frontRight.setThrottle(0.0);
        backLeft.setThrottle(0.0);
        backRight.setThrottle(0.0);
    }

    public void switchCentric(Follower follower, Gamepad gamepad) {
        if (driveCommand != null) driveCommand.cancel();
        isCentric = !isCentric;
        startDrive(follower, gamepad);
    }

    public void updatePolygonPoses(Follower follower) {
        robotZone.setPosition(follower.pose().x(), follower.pose().y());
    }

    public PolygonZone getRobotZone() {
        return robotZone;
    }

//    public boolean canShoot() {
//        if (Alliance.color == Alliance.RED) {
//            return robotZone.isFullyInside(redUpperZone) || robotZone.isFullyInside(redLowerZone);
//        } else {
//            return robotZone.isFullyInside(blueUpperZone) || robotZone.isFullyInside(blueLowerZone);
//        }
//    }

    @Override
    public void periodic() {

//        Telemetry.log("Can shoot", canShoot());
    }
}