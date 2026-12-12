package org.firstinspires.ftc.teamcode.opmodes.widgets;

import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextMotor.ZeroPowerBehavior;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.units.Units;

/**
 * Controls
 *  READY/DONE : A = start sweep
 *  any stage  : B = emergency stop
 *  VERIFY     : A = spin on/off, dpad up/down = target RPM +-100,
 *               RB/LB = kP x1.25 / x0.8, X = feed, Y = stop intake,
 *               dpad left/right = open/close gate
 */
@NextTeleop(name = "Auto Flywheel Tuner", group = "Widgets")
public class AutoFlywheelTuner extends NextOpMode {

    // ===== Hardware facts: goBILDA 5202, 1:1 =====
    private static final double FREE_SPEED_RPM = 6000.0;   // no-load @ 12 V

    // ===== Test settings =====
    private static final double[] SWEEP_THROTTLE = {0.45, 0.55, 0.65, 0.75, 0.85, 0.92};
    private static final double MIN_FIT_RPS = 35.0;   // ~2100 RPM, fit only the shooting range
    private static final double SWEEP_SETTLE_SEC = 2.0;
    private static final double SWEEP_SAMPLE_SEC = 1.0;
    private static final double MAX_TEST_RPM = 4500.0;     // safety cap for sweep and verify
    // Raise to ~35 to fit only your shooting range.
    private static final double STEP_THROTTLE = 0.60;
    private static final double STEP_SEC = 3.0;
    private static final double COAST_TIMEOUT_SEC = 15.0;
    private static final double BAND_RPM = 50.0;           // "at speed" tolerance
    private static final double DIP_RPM = 100.0;           // drop that counts as a ball dip

    private enum Stage { READY, SWEEP, COAST, STEP, VERIFY, DONE }

    private final Robot robot;
    private final NextMotor motor;
    private VoltageSensor voltageSensor;

    private Stage stage = Stage.READY;
    private String message = "Clear the flywheel, then press A";
    private double now, stageStart;
    private double battery = 12.0, lastBatRead = -1, minBattery = 99;
    private final boolean[] prev = new boolean[9];

    // sweep data
    private int sweepIdx, sumN;
    private double sumRps, sumBat;
    private final List<double[]> sweepPts = new ArrayList<>();   // {volts, rot/s}

    // step data
    private final List<double[]> stepSamples = new ArrayList<>(); // {t, rot/s}

    // results
    private double kS, kV, kA, kP, tau, sweepR2, stepR2;

    // verify data
    private double verifyRpm = 3000;
    private boolean spinning, settled, inDip;
    private double spinStart, timeToSpeed = -1, dipStart, dipMin, lastDipDepth = -1, lastRecovery = -1, errAvg;

    public AutoFlywheelTuner(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.motor = robot.getFlywheel().motor;
        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic() {
        TelemetryHandler.log("Status", "Press PLAY, then A to start")
                .log("Warning", "Flywheel will spin up to ~" + (int) MAX_TEST_RPM + " RPM max")
                .update();
    }

    @Override
    public void start() {
        motor.setZeroPowerBehavior(ZeroPowerBehavior.FLOAT);
        motor.setThrottle(0);
    }

    @Override
    public void end() {
        motor.setThrottle(0);
    }

    @Override
    public void periodic() {
        now = System.nanoTime() / 1e9;
        double bat = readBattery();
        minBattery = Math.min(minBattery, bat);
        double rps = motor.getEncoderVelocity().into(Units.RotationsPerSecond);
        double rpm = rps * 60.0;

        boolean aP = edge(0, gamepad1.a), xP = edge(1, gamepad1.x), yP = edge(2, gamepad1.y);
        boolean upP = edge(3, gamepad1.dpad_up), downP = edge(4, gamepad1.dpad_down);
        boolean rbP = edge(5, gamepad1.right_bumper), lbP = edge(6, gamepad1.left_bumper);
        boolean leftP = edge(7, gamepad1.dpad_left), rightP = edge(8, gamepad1.dpad_right);

        if (gamepad1.b && stage != Stage.READY && stage != Stage.DONE) {
            abort("Stopped by driver (B). Press A to rerun.");
        }

        switch (stage) {
            case READY:
            case DONE:
                motor.setThrottle(0);
                if (aP) beginSweep();
                break;

            case SWEEP: {
                double t = now - stageStart;
                motor.setThrottle(SWEEP_THROTTLE[sweepIdx]);
                if (rpm > MAX_TEST_RPM) {
                    message = "Hit MAX_TEST_RPM, sweep ended early";
                    finishSweep();
                    break;
                }
                if (t >= SWEEP_SETTLE_SEC) {
                    if (rps < -2.0) {
                        abort("Velocity reads NEGATIVE: fix flywheelDirection / encoder sign");
                        break;
                    }
                    sumRps += rps; sumBat += bat; sumN++;
                }
                if (t >= SWEEP_SETTLE_SEC + SWEEP_SAMPLE_SEC) {
                    int n = Math.max(sumN, 1);
                    sweepPts.add(new double[]{SWEEP_THROTTLE[sweepIdx] * (sumBat / n), sumRps / n});
                    sweepIdx++;
                    if (sweepIdx >= SWEEP_THROTTLE.length) finishSweep();
                    else { resetLevel(); stageStart = now; }
                }
                break;
            }

            case COAST: {
                motor.setThrottle(0);
                if (Math.abs(rps) < 1.0) beginStep();
                else if (now - stageStart > COAST_TIMEOUT_SEC) abort("Wheel did not stop in time");
                break;
            }

            case STEP: {
                double t = now - stageStart;
                motor.setThrottle(STEP_THROTTLE);
                stepSamples.add(new double[]{t, rps});
                if (t >= STEP_SEC) finishStep();
                break;
            }

            case VERIFY: {
                if (upP) { verifyRpm = Math.min(verifyRpm + 100, MAX_TEST_RPM); if (spinning) startSpin(); }
                if (downP) { verifyRpm = Math.max(verifyRpm - 100, 0); if (spinning) startSpin(); }
                if (rbP) { kP *= 1.25; applyConstants(); }
                if (lbP) { kP /= 1.25; applyConstants(); }
                if (aP) { if (spinning) stopSpin(); else startSpin(); }
                if (xP) robot.feed();
                if (yP) robot.stopIntake();
                if (leftP) robot.openGate();
                if (rightP) robot.closeGate();
                if (spinning) trackResponse(rpm);
                break;
            }
        }

        showTelemetry(rpm, bat);
    }

    // ---------------- stage transitions ----------------

    private void beginSweep() {
        sweepPts.clear();
        stepSamples.clear();
        sweepIdx = 0;
        resetLevel();
        minBattery = 99;
        kS = kV = kA = kP = tau = 0;
        spinning = false;
        message = "Sweeping";
        stage = Stage.SWEEP;
        stageStart = now;
    }

    private void resetLevel() { sumRps = 0; sumBat = 0; sumN = 0; }

    private void finishSweep() {
        motor.setThrottle(0);
        List<double[]> pts = new ArrayList<>();
        for (double[] p : sweepPts) if (p[1] >= MIN_FIT_RPS) pts.add(new double[]{p[1], p[0]}); // x=rot/s, y=volts
        if (pts.size() < 3) {
            abort("Fewer than 3 usable points: motor/encoder not responding?");
            return;
        }
        double[] r = fit(pts);
        kV = r[0]; kS = r[1]; sweepR2 = r[2];
        if (kS < 0) { // curve is nonlinear: refit through the origin instead of a negative kS
            double num = 0, den = 0;
            for (double[] p : pts) { num += p[0] * p[1]; den += p[0] * p[0]; }
            kS = 0;
            kV = num / den;
        }
        if (kV <= 0) { abort("Fit gave kV <= 0, check encoder"); return; }
        stage = Stage.COAST;
        stageStart = now;
        message = "Coasting to a stop";
    }

    private void beginStep() {
        stepSamples.clear();
        stage = Stage.STEP;
        stageStart = now;
        message = "Step response";
    }

    private void finishStep() {
        motor.setThrottle(0);
        double sum = 0; int n = 0;
        for (double[] s : stepSamples) if (s[0] >= STEP_SEC - 0.5) { sum += s[1]; n++; }
        double wss = n > 0 ? sum / n : 0;

        List<double[]> pts = new ArrayList<>();
        for (double[] s : stepSamples)
            if (s[1] > 0.10 * wss && s[1] < 0.90 * wss)
                pts.add(new double[]{s[0], Math.log(1.0 - s[1] / wss)});

        tau = 0.25; stepR2 = 0; // fallback
        if (wss > MIN_FIT_RPS && pts.size() >= 5) {
            double[] r = fit(pts);
            if (r[0] < 0) { tau = -1.0 / r[0]; stepR2 = r[2]; }
        }
        kA = kV * tau;
        kP = 0.5 * kV;   // starting point, adjust live with bumpers
        applyConstants();
        message = "Verify: A spin, dpad RPM, bumpers kP, X feed";
        stage = Stage.VERIFY;
        startSpin();
    }

    private void abort(String msg) {
        motor.setThrottle(0);
        spinning = false;
        message = msg;
        stage = Stage.DONE;
    }

    // ---------------- verify helpers ----------------

    private void applyConstants() {
        motor.getVelocityConstants()
                .withS(kS).withV(kV).withA(kA).withP(kP).withI(0.0).withD(0.0);
    }

    private void startSpin() {
        spinning = true;
        motor.setVelocitySetpoint(Units.RotationsPerMinute.of(verifyRpm));
        spinStart = now;
        settled = false; inDip = false;
        timeToSpeed = -1; errAvg = 0;
    }

    private void stopSpin() {
        spinning = false;
        motor.setThrottle(0);
    }

    private void trackResponse(double rpm) {
        double err = rpm - verifyRpm;
        errAvg = 0.98 * errAvg + 0.02 * err;
        if (!settled) {
            if (Math.abs(err) <= BAND_RPM) { settled = true; timeToSpeed = now - spinStart; }
        } else if (!inDip) {
            if (err < -DIP_RPM) { inDip = true; dipStart = now; dipMin = rpm; }
        } else {
            dipMin = Math.min(dipMin, rpm);
            if (Math.abs(err) <= BAND_RPM) {
                inDip = false;
                lastDipDepth = verifyRpm - dipMin;
                lastRecovery = now - dipStart;
            }
        }
    }

    // ---------------- telemetry ----------------

    private void showTelemetry(double rpm, double bat) {
        TelemetryHandler.log("Stage", stage.name())
                .log("Message", message)
                .log("RPM", f(rpm, 0))
                .log("Battery V (now / min)", f(bat, 2) + " / " + f(minBattery, 2));

        if (stage == Stage.SWEEP) {
            TelemetryHandler.log("Sweep level", (sweepIdx + 1) + "/" + SWEEP_THROTTLE.length
                    + "  throttle " + f(SWEEP_THROTTLE[Math.min(sweepIdx, SWEEP_THROTTLE.length - 1)], 2));
        }

        if (stage == Stage.VERIFY || (stage == Stage.DONE && kV > 0)) {
            double idealKv = 12.0 / (FREE_SPEED_RPM / 60.0);
            double required = kS + kV * (verifyRpm / 60.0);
            double headroom = (bat - required) / bat * 100.0;

            TelemetryHandler.log("kS / kV / kA / kP",
                            f(kS, 4) + " / " + f(kV, 4) + " / " + f(kA, 4) + " / " + f(kP, 4))
                    .log("Paste", ".withS(" + f(kS, 4) + ").withV(" + f(kV, 4) + ").withA(" + f(kA, 4)
                            + ").withP(" + f(kP, 4) + ")")
                    .log("Fit R2 (sweep / step)", f(sweepR2, 3) + " / " + f(stepR2, 3) + "  tau " + f(tau, 3) + " s")
                    .log("kV vs ideal", f(kV / idealKv, 2) + "x (ideal " + f(idealKv, 3) + ")")
                    .log("Target RPM", f(verifyRpm, 0) + (spinning ? " (spinning)" : " (off)"))
                    .log("Error / avg error", f(rpm - verifyRpm, 0) + " / " + f(errAvg, 0))
                    .log("Time to speed (s)", timeToSpeed < 0 ? "-" : f(timeToSpeed, 2))
                    .log("Last dip depth (RPM) / recovery (s)",
                            lastDipDepth < 0 ? "-" : f(lastDipDepth, 0) + " / " + f(lastRecovery, 2))
                    .log("Volts needed at target", f(required, 2) + " V")
                    .log("Voltage headroom", f(headroom, 0) + "%");

            if (kV / idealKv > 1.3)
                TelemetryHandler.log("WARNING", "kV is far above ideal: check CPR/gearing/encoder or drag");
            if (headroom < 15)
                TelemetryHandler.log("WARNING", "Headroom < 15%: target needs too much of the battery");

            for (int i = 0; i < sweepPts.size(); i++) {
                double[] p = sweepPts.get(i);
                TelemetryHandler.log("Sweep pt " + (i + 1), f(p[0], 2) + " V -> " + f(p[1] * 60.0, 0) + " RPM");
            }
        }
        TelemetryHandler.update();
    }

    // ---------------- utils ----------------

    private double readBattery() {
        if (voltageSensor == null) voltageSensor = hardwareMap.voltageSensor.iterator().next();
        if (now - lastBatRead >= 0.1) { battery = voltageSensor.getVoltage(); lastBatRead = now; }
        return battery;
    }

    private boolean edge(int i, boolean pressed) {
        boolean r = pressed && !prev[i];
        prev[i] = pressed;
        return r;
    }

    private static String f(double v, int d) {
        return String.format(Locale.US, "%." + d + "f", v);
    }

    /** Least squares y = slope*x + intercept. Returns {slope, intercept, R2}. */
    private static double[] fit(List<double[]> pts) {
        int n = pts.size();
        double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
        for (double[] p : pts) {
            sx += p[0]; sy += p[1];
            sxx += p[0] * p[0]; sxy += p[0] * p[1]; syy += p[1] * p[1];
        }
        double den = n * sxx - sx * sx;
        if (Math.abs(den) < 1e-9) return new double[]{0, 0, 0};
        double slope = (n * sxy - sx * sy) / den;
        double icpt = (sy - slope * sx) / n;
        double ssTot = syy - sy * sy / n, ssRes = 0;
        for (double[] p : pts) {
            double e = p[1] - (slope * p[0] + icpt);
            ssRes += e * e;
        }
        return new double[]{slope, icpt, ssTot > 1e-12 ? 1.0 - ssRes / ssTot : 1.0};
    }
}