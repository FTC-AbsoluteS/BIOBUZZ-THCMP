package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.teamcode.utils.Aimer.goalBottom;
import static org.firstinspires.ftc.teamcode.utils.Aimer.goalTop;
import static org.firstinspires.ftc.teamcode.utils.Aimer.presetBottom;
import static org.firstinspires.ftc.teamcode.utils.Aimer.presetTop;
import static org.firstinspires.ftc.teamcode.utils.RobotConfig.currentGoal;
import static org.firstinspires.ftc.teamcode.utils.RobotConfig.currentPreset;
import static org.firstinspires.ftc.teamcode.utils.enums.MapZone.mapZone;

import androidx.annotation.NonNull;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.skeletonarmy.marrow.TimerEx;
import com.skeletonarmy.marrow.zones.PolygonZone;

//import org.firstinspires.ftc.teamcode.helpers.HivePoses;
//import org.firstinspires.ftc.teamcode.helpers.VelocityCompensationCalculator;
import org.firstinspires.ftc.teamcode.mechanisms.Flower;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Angler;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.GateServo;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.utils.Aimer;

import java.util.Set;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.v2.pedro.PedroMechanism;

import org.firstinspires.ftc.teamcode.utils.Aimer.*;
import org.firstinspires.ftc.teamcode.utils.RobotConfig;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;
import org.firstinspires.ftc.teamcode.utils.enums.Alliance;
import org.firstinspires.ftc.teamcode.utils.enums.MapZone;

public class Robot implements NextRobot {

    // Mechanisms
    public final PedroMechanism pedro = new PedroMechanism(Constants::create);
    private final Drivetrain drivetrain = new Drivetrain();
    private final Angler angler = new Angler();
    private final Turret turret = new Turret();
    private final Flywheel flywheel = new Flywheel();
    private final GateServo gateServo = new GateServo();
    private final Intake intake = new Intake();
    private final Aimer aimer = new Aimer();
    private final Flower flower = new Flower();
    private TimerEx teleTimer = new TimerEx(120);

    public Robot() {
    }

    public Follower getFollower() {
        return pedro.follower();
    }

    public Drivetrain getDrivetrain() {
        return drivetrain;
    }

    public Angler getAngler() {
        return angler;
    }

    public Aimer getAimer() {
        return aimer;
    }

    public Turret getTurret() {
        return turret;
    }

    public Flywheel getFlywheel() {
        return flywheel;
    }

    public GateServo getGateServo() {
        return gateServo;
    }

    public Intake getIntake() {
        return intake;
    }

    public Flower getFlower() {
        return flower;
    }

    // Drivetrain

    public void startDrive(Gamepad gamepad) {
        drivetrain.startDrive(getFollower(), gamepad);
    }

    public void stopDrive() {
        drivetrain.stopDrive();
    }

    public void switchCentric(Gamepad gamepad) {
        drivetrain.switchCentric(getFollower(), gamepad);
    }

    public PolygonZone getRobotZone() {
        return drivetrain.getRobotZone();
    }

    // Flywheels

    public void spinRPM(double rpm) {
        flywheel.spin(rpm);
    }

    public void spinPWR(double pwr) {
        flywheel.spinPWR(pwr);
    }

    public void spin() {
        flywheel.spin(3000);
    }

    public void spin(double v) {
        flywheel.spinV(v);
    }

    public void stopSpin() {
        flywheel.stop();
    }

    // Intake

    public void toggleIntake() {
        intake.toggle();
    }

    public void intake() {
        intake.intake();
    }

    public void feed() {
        intake.feed();
    }

    public void outtake() {
        intake.outtake();
    }

    public void stopIntake() {
        intake.stop();
    }

    // Flower

    public void toggleFlower() {
        flower.toggle();
    }

    public void upFlower() {
        flower.up();
    }

    public void downFlower() {
        flower.down();
    }

    public void setFlowerPosition(double pos) {
        flower.setBoth(pos);
    }

    // Gate

    public void openGate() {
        gateServo.open();
    }

    public void closeGate() {
        gateServo.close();
    }

    public void setGatePosition(double pos) {
        gateServo.setPosition(pos);
    }

    /*public Command shootAll() {
        return sequential(
            parallel(instant(gateServo::open),
                    instant(() -> flywheel.spin(2000))
                    ),
            waitMs(2000),
            intake.oFeed(),
            waitMs(2500),
            instant(flywheel::stop),
            instant(intake::stop),
            instant(gateServo::close)
        );
    }*/

    // --- Turret & Auto-Aimer ---
    public void aim() {
        turret.setTargetAngle(aimer.getAimAngle(getRobotZone(), getFollower().pose()));
    }

    public Command autoAim() {
        return turret.trackAngleDeg(() -> aimer.getAimAngle(getFollower().pose()));
    }

    public void centerAim() {
        turret.center();
    }

    public Command aimAndWait() {
        return turret.rotateTo(aimer.getAimAngle(getFollower().pose()));
    }

    // Aimer

    public boolean isInShootingZone() {
        return aimer.isInShootingZone(getRobotZone());
    }

    // Init & Other Utils

    public void init() {
        flywheel.stop();
        gateServo.close();
        flower.up();
    }

    public void startTimer() {
        teleTimer.start();
    }

    public double isOnSecondHalf() {
        return (teleTimer.isLessThan(60)) ? 1 : 0;
    }

    public void pedroOffsetX(double x) {
        getFollower().setPose(getFollower().pose().withX(getFollower().pose().x()+x));
    }
    public void pedroOffsetY(double y) {
        getFollower().setPose(getFollower().pose().withY(getFollower().pose().y()+y));
    }

    // Commands

    public Command shootTele(Gamepad gamepad, boolean disableAim) {
        return parallel(
//                instant(this::centerAim),
//                turnToTarget(gamepad),
                sequential(
                        instant(this::stopIntake),
                        parallel(
//                                instant(getDrivetrain()::stopDrive),
                                instant(gateServo::open),
//                                instant(() -> flywheel.spin(aimer.getTargetVelocity(getFollower().pose())+Math.abs(Math.sin(turret.getCurrentAngleDeg()))*100))
                                instant(() -> flywheel.spin(3100+isOnSecondHalf()*50))
                        ),
                        waitMs(200),
                        waitUntil(flywheel::isReady).raceWith(waitMs(1000)),
                        conditional(() -> disableAim, instant(this::centerAim), instant(this::aim)),
                        waitMs(200),
                        instant(() -> flywheel.spin(3150+isOnSecondHalf()*50)),
                        instant(this::intake),
                        waitMs(2000),
                        preSpin(),
                        instant(gateServo::close),
                        instant(this::centerAim)
//                        instant(() -> {
//                            getFollower().manual(0, 0, 0);
//                            startDrive(gamepad);
//                        })
                )
        );
    }

    public Command shootAll() {
        return parallel(
//                instant(this::centerAim),
                sequential(
//                        turnToTarget(),
//                        instant(this::aim)
                ),

                sequential(
                        parallel(
                                instant(gateServo::open),
                                instant(this::stopIntake),
//                                instant(() -> flywheel.spin(aimer.getTargetVelocity(getFollower().pose())+Math.abs(Math.sin(turret.getCurrentAngleDeg()))*100))
                                instant(() -> flywheel.spin(3070))
                        ),
                        waitUntil(flywheel::isReady),
                        waitMs(200),
                        instant(() -> flywheel.spin(3128)),
//                        instant(() -> flywheel.spin(3350)),
                        intake.oFeed(),
                        instant(flywheel::stop),
                        instant(gateServo::close),
                        instant(this::centerAim)
                )
        );
    }

    public Command shootHalf() {
        return parallel(
//                instant(this::centerAim),
                instant(this::aim),
                sequential(
                        parallel(
                                instant(gateServo::open),
                                instant(this::stopIntake),
//                                instant(() -> flywheel.spin(aimer.getTargetVelocity(getFollower().pose())+Math.abs(Math.sin(turret.getCurrentAngleDeg()))*100))
                                instant(() -> flywheel.spin(3100))
                        ),
                        waitUntil(flywheel::isReady),
                        waitMs(500),
//                        instant(() -> flywheel.spin(3350)),
                        intake.oFeedHalf(),
                        instant(flywheel::stop),
                        instant(gateServo::close),
                        instant(this::centerAim)
                )
        );
    }

    public Command closeEarly() {
        return sequential(
                preSpin(),
                instant(this::outtake),
                waitMs(50),
                instant(gateServo::close),
                instant(this::intake)
        );
    }

    public Command resetPose() {
        return instant(() -> getFollower().setPose(new Pose(6.25, 8, Math.toRadians(90))));
    }

    public Command resetPoseAuto() {
        return instant(() -> getFollower().setPose(new Pose(8.5, 135, Math.toRadians(0))));
    }

    public Command turnToTarget(Gamepad gamepad) {
        aimer.updateCurrentGoal(getRobotZone());
        Path path = line(getFollower().pose(), getFollower().pose()).linear(getFollower().pose(), currentPreset).with(
                Constants.foresightConfig.headingDriveRatio.at(0.9)
        );

        return Command.build()
                .setStart(() -> {
                    getDrivetrain().stopDrive();
                    getFollower().follow(path);
                })
                .setDone(() -> !gamepad.atRest())
                .setEnd(e -> {
                    getFollower().manual(0, 0, 0);
                    startDrive(gamepad);
                });
    }

    public Command goToPresetLeft(Gamepad gamepad) {
        aimer.updateCurrentGoal(getRobotZone());
        Path path = line(getFollower().pose(), presetTop).linear(getFollower().pose(), presetTop).with(
                Constants.foresightConfig.headingDriveRatio.at(0.9)
        );

        return Command.build()
                .setStart(() -> {
                    getDrivetrain().stopDrive();
                    getFollower().follow(path);
                })
                .setDone(() -> !gamepad.atRest())
                .setEnd(e -> {
                    getFollower().manual(0, 0, 0);
                    startDrive(gamepad);
                });
    }

    public Command goToPresetRight(Gamepad gamepad) {
        aimer.updateCurrentGoal(getRobotZone());
        Path path = line(getFollower().pose(), presetBottom).linear(getFollower().pose(), presetBottom).with(
                Constants.foresightConfig.headingDriveRatio.at(0.9)
        );

        return Command.build()
                .setStart(() -> {
                    getDrivetrain().stopDrive();
                    getFollower().follow(path);
                })
                .setDone(() -> !gamepad.atRest())
                .setEnd(e -> {
                    getFollower().manual(0, 0, 0);
                    startDrive(gamepad);
                });
    }

    public Command preSpin() {
        return instant(() -> flywheel.spin(1500));
    }

    @Override
    public void periodic() {
//        getFollower().update();
        getDrivetrain().updatePolygonPoses(getFollower());
        aimer.updateCurrentGoal(getRobotZone());
        TelemetryHandler.log("Current Target", currentGoal)
                .log("Current Target Power", aimer.getTargetVelocity(getFollower().pose()) + Math.sin(turret.getCurrentAngleDeg()) * 150)
                .log("Current Pose", getFollower().pose());
    }

    @Override
    public Set<Mechanism> getMechanisms() {
        return Set.of(
                pedro,
                drivetrain,
                angler,
                turret,
                flywheel,
                gateServo,
                intake,
                flower
        );
    }
}