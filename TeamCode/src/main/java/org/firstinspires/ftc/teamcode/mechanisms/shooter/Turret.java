package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static dev.nextftc.units.Units.Degrees;
import static org.firstinspires.ftc.teamcode.utils.RobotConfig.aimAngle;
import static org.firstinspires.ftc.teamcode.utils.RobotConfig.turretMotor;
import static org.firstinspires.ftc.teamcode.utils.TelemetryHandler.fText;
import static org.firstinspires.ftc.teamcode.utils.TelemetryHandler.log;
import static org.firstinspires.ftc.teamcode.utils.TelemetryHandler.logfi;

import androidx.annotation.NonNull;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.measuretypes.Angle;

public class Turret implements Mechanism {
    // Hardware & Gear Ratios
    private static final double MOTOR_TICKS_PER_REV = 28.0;
    // UltraPlanetary 5:1 (68/13) * 4:1 (76/21) = ~18.93:1
    private static final double GEARBOX_RATIO = (68.0 / 13.0) * (76.0 / 21.0);
    // 32T driving gear -> 100T turret gear (3.125:1 reduction)
    private static final double EXTERNAL_RATIO = 100.0 / 32.0;
    private static final double TOTAL_GEAR_RATIO = GEARBOX_RATIO * EXTERNAL_RATIO; // ~59.16:1

    private static final double DEGREES_PER_TICK = 360.0 / (MOTOR_TICKS_PER_REV * TOTAL_GEAR_RATIO);

    // Soft Limits, Hard Cutoff Limits, & Tolerance
    private static final double MIN_ANGLE_DEG = -5.0;
    private static final double MAX_ANGLE_DEG = 5.0;
    private static final double HARD_MIN_DEG = -10.0;
    private static final double HARD_MAX_DEG = 10.0;
    private static final double TOLERANCE_DEG = 0.5;
    private static final double MAX_NUDGE_DEG = 180.0; // Prevents runaway trim if held too long

    // Absolute Position Controller Gains (Throttle scale: -1.0 to 1.0)
    private static final double kP = 0.03;
    private static final double kD = 0.001;
    private static final double kS = 0.05;

    private final NextMotor motor;
    private double zeroOffsetDeg = 0.0;
    private double nudgeOffsetDeg = 0.0;
    private double baseTargetDeg = 0.0;
    private double targetAngleDeg = 0.0;

    // Loop state for derivative & dt calculation
    private double lastErrorDeg = 0.0;
    private long lastLoopTimeNs = System.nanoTime();
    private boolean enabled = true;

    public Turret() {
        motor = new NextMotor(turretMotor, Degrees.of(DEGREES_PER_TICK), 0.01);
        motor.setDirection(NextMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    // --- Core Control Methods ---

    public void setTargetAngle(@NonNull Angle angle) {
        setTargetAngle(angle.into(Degrees));
    }

    public void setTargetAngle(double angleDeg) {
        baseTargetDeg = angleDeg;
        targetAngleDeg = clamp(baseTargetDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        aimAngle = targetAngleDeg+nudgeOffsetDeg;
        enabled = true;
    }

    /**
     * Adjusts the persistent trim offset by deltaDeg (clamped to ±MAX_NUDGE_DEG).
     */
    public void nudgeAngle(double deltaDeg) {
        nudgeOffsetDeg = clamp(nudgeOffsetDeg + deltaDeg, -MAX_NUDGE_DEG, MAX_NUDGE_DEG);
        setTargetAngle(baseTargetDeg);
    }


    public void resetNudge() {
        nudgeOffsetDeg = 0.0;
        setTargetAngle(baseTargetDeg);
    }

    public void center() {
        setTargetAngle(0.0);
    }

    public void stop() {
        enabled = false;
        motor.setThrottle(0.0);
    }

    public void resetZero() {
        zeroOffsetDeg = motor.getEncoderPosition().into(Degrees);
        lastErrorDeg = 0.0;
    }

    // --- State Getters ---

    public double getCurrentAngleDeg() {
        return motor.getEncoderPosition().into(Degrees) - zeroOffsetDeg;
    }

    public double getTargetAngleDeg() {
        return targetAngleDeg;
    }

    public double getNudgeOffsetDeg() {
        return nudgeOffsetDeg;
    }

    public double getErrorDeg() {
        return targetAngleDeg - getCurrentAngleDeg();
    }

    public boolean isAtTarget() {
        return Math.abs(getErrorDeg()) <= TOLERANCE_DEG;
    }

    // --- Ivy / NextFTC Command Factories ---

    /**
     * Moves the turret to a target angle and finishes once within tolerance.
     */
    public Command rotateTo(double angleDeg) {
        return Commands.instant(() -> setTargetAngle(angleDeg))
                .then(Commands.waitUntil(this::isAtTarget))
                .requiring(this);
    }

    /**
     * Continuously tracks a dynamic angle supplier in degrees (used for auto-aim).
     */
    public Command trackAngleDeg(DoubleSupplier angleDegSupplier) {
        return Commands.infinite(() -> setTargetAngle(angleDegSupplier.getAsDouble()))
                .requiring(this);
    }

    /**
     * Single-tap nudge command: adds a fixed trim step once.
     */
    public Command nudge(double deltaDeg) {
        return Commands.instant(() -> nudgeAngle(deltaDeg));
    }

    /**
     * Continuous hold-to-nudge command: smoothly sweeps the trim offset at degreesPerSecond while held.
     * Does not require the Turret subsystem so it runs alongside autoAim().
     */
    public Command holdNudge(double degreesPerSecond) {
        final long[] prevTime = {System.nanoTime()};
        return Commands.instant(() -> prevTime[0] = System.nanoTime())
                .then(Commands.infinite(() -> {
                    long now = System.nanoTime();
                    double dt = Math.min((now - prevTime[0]) / 1e9, 0.1); // Cap dt at 100ms
                    prevTime[0] = now;

                    nudgeAngle(degreesPerSecond * dt);
                }));
    }

    /**
     * Resets the co-driver nudge offset back to 0 degrees.
     */
    public Command resetNudgeCommand() {
        return Commands.instant(this::resetNudge);
    }


    // --- Mechanism Lifecycle ---

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double dt = Math.max((now - lastLoopTimeNs) / 1e9, 1e-4);
        lastLoopTimeNs = now;

        // Sync if an external class modified RobotConfig.aimAngle directly
        if (Math.abs(aimAngle - targetAngleDeg) > 1e-4) {
            setTargetAngle(aimAngle);
        }

        double currentDeg = getCurrentAngleDeg();
        double errorDeg = targetAngleDeg - currentDeg;

        // Shift hard limits by nudgeOffsetDeg so nudging isn't blocked at ±10°
        double effectiveHardMax = HARD_MAX_DEG + Math.max(0.0, nudgeOffsetDeg);
        double effectiveHardMin = HARD_MIN_DEG + Math.min(0.0, nudgeOffsetDeg);

        if ((currentDeg >= effectiveHardMax && errorDeg > 0) ||
                (currentDeg <= effectiveHardMin && errorDeg < 0)) {
            motor.setThrottle(0.0);
            lastErrorDeg = errorDeg;
            logTelemetry(currentDeg);
            return;
        }

        // 2. Continuous absolute PD + kS controller
        if (enabled) {
            double derivative = (errorDeg - lastErrorDeg) / dt;
            double output = (kP * errorDeg) + (kD * derivative);

            if (Math.abs(errorDeg) > TOLERANCE_DEG) {
                output += Math.copySign(kS, errorDeg);
            } else {
                output = 0.0; // Hold cleanly with BRAKE mode once settled
            }

            motor.setThrottle(clamp(output, -0.3, 0.3));
        }

        lastErrorDeg = errorDeg;
        logTelemetry(currentDeg);
    }

    private void logTelemetry(double currentDeg) {
        log(2, fText.of("=== TURRET ===").bold().color("#00FFFF"));
        logfi(2, "Angle: %s / %.1f deg (Trim: %+.1f)",
                fText.of(currentDeg).decimals(1).boolColor(isAtTarget()).bold(),
                getTargetAngleDeg(),
                nudgeOffsetDeg);
    }

    private static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }
}