package org.firstinspires.ftc.teamcode.opmodes.widgets;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Manual Flywheel Tuning", group = "Widgets")
public class FlywheelTuning extends NextOpMode {
    Robot robot;
    CommandGamepad driver = new CommandGamepad(gamepad1);
    static double kS=0.033,kV=0.0003,kA=0,kP=0.007,kI=0,kD=0,increment=1;
    enum State { S,V,A,P,I,D }
    State current = State.S;
    double toApply=0, trpm=0;
    public FlywheelTuning(Robot robot) {
        super(robot);
        this.robot=robot;

        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic(){
        TelemetryHandler.update();
    }

    @Override
    public void start() {
        TelemetryHandler.log("Status", "Running");
        driver.dpadUp().onTrue(instant(() -> increment*=10));
        driver.dpadDown().onTrue(instant(() -> increment/=10));
        driver.dpadLeft().onTrue(instant(this::changePhase));
        driver.rightBumper().onTrue(instant(() -> toApply+=increment));
        driver.leftBumper().onTrue(instant(() -> toApply-=increment));
        driver.x().onTrue(instant(() -> {
            robot.spinRPM(3300);
            trpm=3300;
        }));
        driver.y().onTrue(instant(() -> {
            robot.spinRPM(2000);
            trpm=2000;
        }));
        driver.b().onTrue(instant(() -> {
            robot.spinRPM(1500);
            trpm=1500;
        }));
        driver.a().onTrue(instant(() -> {
            robot.spinRPM(900);
            trpm=900;
        }));
    }

    public void changePhase() {
        switch (current) {
            case S:
                current=State.V;
                break;
            case V:
                current=State.A;
                break;
            case A:
                current=State.P;
                break;
            case P:
                current=State.I;
                break;
            case I:
                current=State.D;
                break;
            case D:
                current=State.S;
                break;
        }
    }

    @Override
    public void periodic() {
        switch (current) {
            case A:
                kA+=toApply;
                break;
            case D:
                kD+=toApply;
                break;
            case I:
                kI+=toApply;
                break;
            case P:
                kP+=toApply;
                break;
            case S:
                kS+=toApply;
                break;
            case V:
                kV+=toApply;
                break;
        }
        toApply=0;
        robot.getFlywheel().motor.getVelocityConstants()
                        .withS(kS)
                        .withV(kV)
                        .withA(kA)
                        .withP(kP)
                        .withI(kI)
                        .withD(kD);
        TelemetryHandler
                .log("Current", current)
                .log("Increment", increment)
                .log("Target RPM", trpm)
                .log("RPM", robot.getFlywheel().getRPM())
                .log("kS", kS)
                .log("kV", kV)
                .log("kA", kA)
                .log("kP", kP)
                .log("kI", kI)
                .log("kD", kD)
                .update();
    }
}
