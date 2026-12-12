package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import org.firstinspires.ftc.teamcode.utils.RobotConfig;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class GateServo implements Mechanism {

    private NextServo servo = new NextServo(RobotConfig.gateServo);

    public GateServo() {}

    public void setPosition(double pos) {
        servo.setPosition(pos);
    }

    public void open() {
        servo.setPosition(0.5);
    }

    public void close() {
        servo.setPosition(0);
    }
}
