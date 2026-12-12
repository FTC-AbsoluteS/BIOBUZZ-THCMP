package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.paths.Default;
import org.firstinspires.ftc.teamcode.paths.Park_FACTORX;
import org.firstinspires.ftc.teamcode.paths.Park_MINERVA;
import org.firstinspires.ftc.teamcode.paths.Support1;
import org.firstinspires.ftc.teamcode.paths.Support_STRIVE;
import org.firstinspires.ftc.teamcode.utils.enums.Alliance;
import org.firstinspires.ftc.teamcode.utils.enums.AutoPath;

public class AutonomousHandler {
    public AutonomousHandler() {}

    public void updateStartPose() {
        switch (AutoPath.autoPath) {
            case DEFAULT:
                Default aDefault = new Default();
                RobotConfig.currentPose = aDefault.getStartPose();
                break;
            case SUPPORT1:
                Support1 support1 = new Support1();
                RobotConfig.currentPose = support1.getStartPose();
                break;
            case PARK_MINERVA:
                Park_MINERVA parkMinerva = new Park_MINERVA();
                RobotConfig.currentPose = parkMinerva.getStartPose();
                break;
            case SUPPORT_STRIVE:
                Support_STRIVE supportStrive = new Support_STRIVE();
                RobotConfig.currentPose = supportStrive.getStartPose();
                break;
            case PARK_FACTORX:
                Park_FACTORX parkFactorx = new Park_FACTORX();
                RobotConfig.currentPose = parkFactorx.getStartPose();
                break;
        }
    }

    public Command runSelectedPath(Robot r) {
        Command path = null;
        switch (AutoPath.autoPath) {
            case DEFAULT:
                Default aDefault = new Default();
                path = aDefault.runPath(r);
                break;
            case SUPPORT1:
                Support1 support1 = new Support1();
                path = support1.runPath(r);
                break;
            case PARK_MINERVA:
                Park_MINERVA parkMinerva = new Park_MINERVA();
                path = parkMinerva.runPath(r);
                break;
            case SUPPORT_STRIVE:
                Support_STRIVE supportStrive = new Support_STRIVE();
                path = supportStrive.runPath(r);
                break;
            case PARK_FACTORX:
                Park_FACTORX parkFactorx = new Park_FACTORX();
                path = parkFactorx.runPath(r);
                break;
        }

        return path;
    }
}
