package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.utils.TelemetryHandler.log;
import static dev.nextftc.units.Units.Degrees;
import static dev.nextftc.units.Units.DegreesPerSecond;
import static dev.nextftc.units.Units.RotationsPerMinute;
import static dev.nextftc.units.Units.Volts;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.utils.RobotConfig;
import org.firstinspires.ftc.teamcode.utils.RobotConfig;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;
import dev.nextftc.units.measuretypes.AngularVelocity;
import dev.nextftc.units.unittypes.VoltageUnit;

public class Flywheel implements Mechanism {
    public final NextMotor motor = new NextMotor(RobotConfig.flywheelMotor, Degrees.of(360.0 / 28.0));
    private double rpm=0;

    public Flywheel() {
        motor.setDirection(RobotConfig.flywheelDirection);

        motor.getVelocityConstants()
                .withS(0.033)
                .withV(0.0003)
                .withA(0.0)
                .withP(0.008)
                .withI(0.0001)
                .withD(0);
    }

    public void spin(double RPM) {
        rpm = RPM;
        motor.setVelocitySetpoint(RotationsPerMinute.of(RPM));
    }

    public void spinPWR(double PWR) {
        motor.setThrottle(PWR);
    }
    public void spinV(double v) {
        motor.setVoltage(Volts.of(v));
    }

    public void stop() {
        motor.setThrottle(0);
    }

    public double getRPM() {
        return motor.getEncoderVelocity().into(RotationsPerMinute);
    }

    public boolean isReady() {
        return getRPM() > rpm;
    }

    @Override
    public void periodic() {
        log(1, TelemetryHandler.fText.of("=== Flywheel ===").bold().color("#00FFFF"));
        log("RPM", getRPM());
        log("Voltage", motor.getVoltage());
    }
}