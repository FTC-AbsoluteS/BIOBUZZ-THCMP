package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import org.firstinspires.ftc.teamcode.utils.RobotConfig;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class Angler implements Mechanism {

    public final NextServo servo = new NextServo(RobotConfig.angler);

    public Angler() {}

    public void setPosition(double pos) {
        servo.setPosition(pos);
    }
}
