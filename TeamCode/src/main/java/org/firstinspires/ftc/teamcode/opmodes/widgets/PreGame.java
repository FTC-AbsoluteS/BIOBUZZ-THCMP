package org.firstinspires.ftc.teamcode.opmodes.widgets;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.AutonomousHandler;
import org.firstinspires.ftc.teamcode.utils.RobotConfig;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;
import org.firstinspires.ftc.teamcode.utils.enums.Alliance;
import org.firstinspires.ftc.teamcode.utils.enums.AutoPath;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Pre Game ", group = "Game")
public class PreGame extends NextOpMode {
    private final Robot robot;
    private CommandGamepad gp1 = new CommandGamepad(gamepad1);
    private CommandGamepad gp2 = new CommandGamepad(gamepad2);

    private enum State {ALLIANCE, AUTO_PATH}

    private State currentState = State.ALLIANCE;
    private AutonomousHandler autonomousHandler = new AutonomousHandler();

    public PreGame(Robot robot) {
        super(robot);
        Scheduler.reset();
        this.robot = robot;

        robot.getTurret().resetZero();
        robot.getTurret().resetNudge();
        RobotConfig.lastOpModeWasAuto = false;

        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic() {
        TelemetryHandler
                .log("Ready!")
                .update();
    }

    @Override
    public void start() {
        gp1.a().onTrue(instant(() -> currentState = State.ALLIANCE));
        gp1.b().onTrue(instant(() -> currentState = State.AUTO_PATH));
        gp1.x().onTrue(instant(this::change));
    }

    public void change() {
        switch (currentState) {
            case ALLIANCE:
                switch (Alliance.alliance) {
                    case RED:
                        Alliance.alliance = Alliance.BLUE;
                        break;
                    case BLUE:
                        Alliance.alliance = Alliance.RED;
                        break;
                }
                break;
            case AUTO_PATH:
                switch (AutoPath.autoPath) {
                    case NONE:
                        AutoPath.autoPath = AutoPath.DEFAULT;
                        break;
                    case DEFAULT:
                        AutoPath.autoPath = AutoPath.SUPPORT1;
                        break;
                    case SUPPORT1:
                        AutoPath.autoPath = AutoPath.PARK_MINERVA;
                        break;
                    case PARK_MINERVA:
                        AutoPath.autoPath = AutoPath.SUPPORT_STRIVE;
                        break;
                    case SUPPORT_STRIVE:
                        AutoPath.autoPath = AutoPath.PARK_FACTORX;
                        break;
                    case PARK_FACTORX:
                        AutoPath.autoPath = AutoPath.NONE;
                        break;
                }
                break;
        }
        autonomousHandler.updateStartPose();
        robot.getFollower().setPose(RobotConfig.currentPose);
    }

    @Override
    public void periodic() {
        TelemetryHandler
                .log(TelemetryHandler.fText.of("====== Selected ======").bold().color("#00FFFF"))
                .logf("A - Alliance, B - Path, X - Cycle")
                .logf("Currently Changing -> %s", TelemetryHandler.fText.of(currentState).bold())
                .logf("Current Alliance -> %s", TelemetryHandler.fText.of(Alliance.alliance).bold())
                .logf("Current Path -> %s", TelemetryHandler.fText.of(AutoPath.autoPath).bold())
                .logf("Current Pose -> %s", TelemetryHandler.fText.of(RobotConfig.currentPose).bold())
                .update();
    }
}
