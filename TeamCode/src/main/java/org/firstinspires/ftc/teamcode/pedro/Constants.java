package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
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

/**
 * Pedro Pathing configuration. Hardware names match the existing TeleOp/Auto code.
 *
 * TODO (run the tuners at http://192.168.43.1:10158 after deploying):
 *  1. Mecanum Tuner  -> confirm motor directions below.
 *  2. Pinpoint Tuner -> replace pod directions and X/Y offsets below.
 *  3. Foresight Tuner -> build the Algorithm in algorithm() and uncomment create().
 */
public class Constants {
    public static MecanumConfig driveConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontleft");
        c.frontRightName.set("frontright");
        c.backLeftName.set("backleft");
        c.backRightName.set("backright");
        // Same as AutoMeet3: left side reversed.
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // PLACEHOLDER pod directions/offsets until the Pinpoint Tuner has been run.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.05462533593604607);
        c.yPodOffset.set(4.417708525483921);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static Drivetrain drivetrain(HardwareMap h) {
        return new Mecanum(h, driveConfig);
    }

    public static Localizer localizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    /** Fill in with the Foresight config printed by the Foresight Tuner. */
    public static Algorithm algorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(localizer(h), drivetrain(h), algorithm());
    }
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.334946281083174);
                Controller secondaryTranslationalForward = Controller.proportional(0.12375370093076903);
                Controller primaryTranslationalLateral = Controller.proportional(0.5702395018241377);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21068825884390488);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012189683863031103));
                c.brake.set(Controller.proportionalFeedforward(0.010361231283576437));

                c.headingFeedback.set(Controller.proportional(2.4069629409470314));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0600991557397185, 0.004254847804583552));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09534816541347847, 0.034651972509732364));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016693395969512442, 0.002544233081930738));

                c.maxAchievableForwardVelocity.set(36.343559748904894);
                c.maxAchievableStrafeVelocity.set(31.21990750805142);
                c.naturalForwardDeceleration.set(31.653391812520816);
                c.naturalStrafeDeceleration.set(60.04174467453275);
            }
    );
}
