package org.firstinspires.ftc.teamcode.mechanisms;

import org.firstinspires.ftc.teamcode.utils.RobotConfig;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class Flower implements Mechanism {
    private enum State { UP, DOWN }

    private NextServo flowerLeft = new NextServo(RobotConfig.flowerLeft);
    private NextServo flowerRight = new NextServo(RobotConfig.flowerRight);

    private State state = State.UP;

    public Flower() {
        flowerLeft.setDirection(RobotConfig.flowerLeftDirection);
        flowerRight.setDirection(RobotConfig.flowerRightDirection);
    }

    public void setBoth(double pos) {
        flowerRight.setPosition(pos*2/3);
        flowerLeft.setPosition(pos);
    }

    public void toggle() {
        switch (state) {
            case UP:
                down();
                break;
            case DOWN:
                up();
                break;
        }
    }

    public void up() {
        setBoth(0.8);
        state = State.UP;
    }

    public void down() {
        setBoth(0.0);
        state = State.DOWN;
    }
}
