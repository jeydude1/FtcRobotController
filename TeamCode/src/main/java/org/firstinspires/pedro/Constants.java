package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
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
        c.name.set("pinpoint"); // must match the Driver Hub config name
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.xPodOffset.set(0.0);
        c.yPodOffset.set(0.0);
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
        throw new UnsupportedOperationException("Run the Foresight Tuner and build the algorithm here");
    }

    public static Follower create(HardwareMap h) {
        return new Follower(localizer(h), drivetrain(h), algorithm());
    }
}
