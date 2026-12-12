package org.firstinspires.ftc.teamcode.mechanisms;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.loop;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.utils.RobotConfig;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public class Intake implements Mechanism {
    private enum State { IDLE, INTAKE, FEED, OUTTAKE }

    public final NextMotor il = new NextMotor(RobotConfig.intakeMotorLeft);
    public final NextMotor ir = new NextMotor(RobotConfig.intakeMotorRight);

    private State current = State.IDLE;

    public Intake() {
        il.setDirection(RobotConfig.intakeDirectionLeft);
        ir.setDirection(RobotConfig.intakeDirectionRight);
    }

    public void setPower(double power) {
        il.setThrottle(power);
        ir.setThrottle(power);
    }

    public void intake() {
        setPower(0.8);
        current = State.INTAKE;
    }

    public void outtake() {
        setPower(-0.6);
        current = State.OUTTAKE;
    }

    public void feed() {
        setPower(0.6);
        current = State.FEED;
    }

    public void feedTele() {
        setPower(0.7);
        current = State.FEED;
    }

    public void feedHalf() {
        setPower(0.45);
        current = State.FEED;
    }

    public Command oFeed() {
        current = State.FEED;
        return sequential(
                instant(() -> setPower(-0.3)),
                waitMs(50),
                instant(this::feed),
                waitMs(2000),
                instant(this::stop)
//                repeat(sequential(
//                        instant(this::intake),
//                        waitMs(200),
//                        instant(this::stop),
//                        waitMs(100)
//                ), 5)
        );
    }

    public Command oFeedHalf() {
        current = State.FEED;
        return sequential(
                instant(() -> setPower(-0.3)),
                waitMs(100),
                instant(this::feedHalf),
                waitMs(500),
                instant(this::stop)
//                repeat(sequential(
//                        instant(this::intake),
//                        waitMs(200),
//                        instant(this::stop),
//                        waitMs(100)
//                ), 5)
        );
    }

    public void stop() {
        setPower(0);
        current = State.IDLE;
    }

    public void toggle() {
        switch (current) {
            case IDLE:
                intake();
                break;
            case INTAKE:
            case FEED:
            case OUTTAKE:
                stop();
                break;
        }
    }
}
