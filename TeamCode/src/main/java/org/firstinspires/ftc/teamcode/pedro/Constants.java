package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

//        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.6599735049750866);
        c.yPodOffset.set(-1.0135764024389071);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                c.brakeAggression.set(1.08);
                c.maxBrakingPower.set(0.15);
                c.brakeAtEnd.set(true);
                c.cosineScale.set(false);

                c.maxPathSpeed.set(0.8);
                c.coastDownToVelocity.set(0.1);

                c.translationalDeviationTolerance.set(1.5);
                c.headingDeviationTolerance.set(Math.toRadians(5));
                c.headingDriveRatio.set(0.7);


                Controller primaryTranslationalForward = Controller.proportional(0.3054743362681416);
                Controller secondaryTranslationalForward = Controller.proportional(0.11286460482648371);
                Controller primaryTranslationalLateral = Controller.proportional(0.46389750909920485);
                Controller secondaryTranslationalLateral = Controller.proportional(0.17139773404242062);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012147679894101551));
                c.brake.set(Controller.proportionalFeedforward(0.010325527909986318));

                c.headingFeedback.set(Controller.proportional(4.828164173968712));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06619586537771076, 0.005417904819633574));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1494826468438283, 0.05718105584467619));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.00107423374211561, 0.0022237040562526917));

                c.maxAchievableForwardVelocity.set(79.69570596430474);
                c.maxAchievableStrafeVelocity.set(64.10544128135166);
                c.naturalForwardDeceleration.set(33.88051600747664);
                c.naturalStrafeDeceleration.set(66.47332594093933);
            }
    );



    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}