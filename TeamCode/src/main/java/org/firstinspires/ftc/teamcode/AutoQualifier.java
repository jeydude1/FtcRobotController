package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Qualifier autonomous: AutoMeet3's shooter / feeder / blocker logic, with the
 * drivetrain moved onto Pedro Pathing.
 *
 * Pedro frame (inches, radians): +x = forward, +y = left, heading 0 = robot facing forward.
 * The drive route mirrors AutoMeet3's moves:
 *   forward 9 -> shoot -> right 36 -> forward 85 -> right 23 -> left 2
 *
 * Pedro owns the drive motors while this OpMode runs, so the drive motors are
 * not configured here (Constants.create() handles them).
 */
@Autonomous(name = "Auto Qualifier", group = "Autonomous")
public class AutoQualifier extends LinearOpMode {

    // ================= ROUTE (Pedro frame, inches) =================
    // Index 0 is the shooting position; the robot shoots once it arrives there.
    private static final Pose[] ROUTE = {
            new Pose(9, 0, 0),      // forward 9 (shoot here)
            new Pose(9, -36, 0),    // right 36
            new Pose(94, -36, 0),   // forward 85
            new Pose(94, -59, 0),   // right 23 (park)
            new Pose(94, -57, 0)    // left 2 (final stop)
    };
    private static final int SHOOT_INDEX = 0;

    // ================= SERVO =================
    private static final double BLOCKER_UP = 0.5;
    private static final double BLOCKER_DOWN = 0.2;

    // ================= SHOOTER (same as AutoMeet3) =================
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double MAX_ACHIEVABLE_RPM = 5200.0;

    private static final double kV = 1.0 / MAX_ACHIEVABLE_RPM;
    private static final double kS = 0.04;
    private static final double kP = 0.0012;

    private static final double TARGET_RPM = 2080;
    private static final double RPM_TOLERANCE = 90.0;

    private static final double FEEDER_POWER = 0.85;

    private static final double SHOOTER_READY_TIMEOUT = 3000;
    private static final double SHOOTING_TIME = 3000;

    // ================= HARDWARE =================
    private DcMotorEx intake;
    private DcMotorEx shooter;
    private DcMotorEx spinner;
    private Servo blocker;
    private VoltageSensor batteryVoltageSensor;
    private List<LynxModule> hubs;
    private Follower follower;

    private boolean shooterEnabled = false;
    private boolean atTargetSpeed = false;

    private double currentRPM = 0;
    private double rpmError = 0;
    private double shooterPower = 0;

    // ================= STATE =================
    private final ElapsedTime runtime = new ElapsedTime();
    private boolean shootingTimerStarted = false;

    private enum AutoState {
        START,      // spin up shooter
        DRIVE,      // follow Pedro path to ROUTE[routeIndex]
        SHOOT,      // feed while at target speed
        DONE        // hold final pose
    }

    private AutoState state = AutoState.START;
    private int routeIndex = 0;

    // ================= MAIN =================
    @Override
    public void runOpMode() {

        initHardware();

        telemetry.addLine("Auto Qualifier Ready");
        telemetry.addLine("Pedro Pathing + Velocity Shooter");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopAll();
            return;
        }

        runtime.reset();

        while (opModeIsActive() && state != AutoState.DONE) {

            // One bulk read per hub per loop
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            follower.update();

            boolean feedRequested = false;

            switch (state) {

                case START:
                    shooterEnabled = true;
                    blocker.setPosition(BLOCKER_UP);

                    if (atTargetSpeed || runtime.milliseconds() > SHOOTER_READY_TIMEOUT) {
                        routeIndex = 0;
                        followTo(ROUTE[routeIndex]);
                        state = AutoState.DRIVE;
                    }
                    break;

                case DRIVE:
                    if (!follower.isBusy()) {
                        if (routeIndex == SHOOT_INDEX) {
                            state = AutoState.SHOOT;
                            runtime.reset();
                            shootingTimerStarted = false;
                        } else if (routeIndex == ROUTE.length - 1) {
                            state = AutoState.DONE;
                        } else {
                            routeIndex++;
                            followTo(ROUTE[routeIndex]);
                        }
                    }
                    break;

                case SHOOT:
                    feedRequested = true;

                    if (atTargetSpeed && !shootingTimerStarted) {
                        runtime.reset();
                        shootingTimerStarted = true;
                    }

                    if (shootingTimerStarted && runtime.milliseconds() > SHOOTING_TIME) {
                        shooterEnabled = false;
                        stopIntake();
                        routeIndex++;
                        followTo(ROUTE[routeIndex]);
                        state = AutoState.DRIVE;
                    }
                    break;

                case DONE:
                    break;
            }

            updateShooter(feedRequested);

            telemetry.addLine("===== AUTONOMOUS =====");
            telemetry.addData("State", state);
            telemetry.addData("Route Step", "%d / %d", routeIndex + 1, ROUTE.length);

            Pose pose = follower.pose();
            telemetry.addLine("===== POSE =====");
            telemetry.addData("x", "%.1f", pose.x());
            telemetry.addData("y", "%.1f", pose.y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));

            telemetry.addLine("===== SHOOTER =====");
            telemetry.addData("Shooter Enabled", shooterEnabled);
            telemetry.addData("Target RPM", "%.0f", TARGET_RPM);
            telemetry.addData("Current RPM", "%.0f", currentRPM);
            telemetry.addData("RPM Error", "%.0f", rpmError);
            telemetry.addData("Shooter Power", "%.3f", shooterPower);
            telemetry.addData("Shooter Status",
                    atTargetSpeed ? "READY TO FIRE" : "SPINNING UP / RECOVERING");
            telemetry.addData("Feeder",
                    feedRequested && shooterEnabled && atTargetSpeed ? "FEEDING" : "OFF");
            telemetry.addData("Battery Voltage", "%.2f V", batteryVoltageSensor.getVoltage());

            telemetry.update();
        }

        // Hold the final pose and keep shooter/feeder off until the OpMode ends
        stopAll();
        Pose finalPose = ROUTE[ROUTE.length - 1];
        follower.hold(finalPose);
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            follower.update();
        }

        telemetry.addLine("Path Complete");
        telemetry.update();
    }

    // ================= PEDRO =================
    /** Build a straight, constant-heading path from the current pose to the target and follow it. */
    private void followTo(Pose target) {
        Pose current = follower.pose();
        Path path = line(current, target).constant(0);
        follower.follow(path);
    }

    // ================= SHOOTER =================
    private void updateShooter(boolean feedRequested) {

        double currentTicksPerSec = shooter.getVelocity();

        currentRPM = (currentTicksPerSec * 60.0) / SHOOTER_TICKS_PER_REV;
        rpmError = TARGET_RPM - currentRPM;
        atTargetSpeed = Math.abs(rpmError) <= RPM_TOLERANCE;

        shooterPower = 0;

        if (shooterEnabled) {
            double feedforward = (TARGET_RPM * kV) + kS;
            double proportional = rpmError * kP;
            double desired12VPower = feedforward + proportional;

            double currentVoltage = batteryVoltageSensor.getVoltage();
            double voltageScale = currentVoltage > 8.0 ? 12.0 / currentVoltage : 1.0;

            shooterPower = Range.clip(desired12VPower * voltageScale, 0.0, 1.0);
        }

        shooter.setPower(shooterPower);

        // RPM-gated feeder
        if (feedRequested && shooterEnabled && atTargetSpeed) {
            spinner.setPower(FEEDER_POWER);
            intake.setPower(1.0);
        } else {
            spinner.setPower(0.0);
            intake.setPower(0.0);
        }
    }

    // ================= HARDWARE INIT =================
    private void initHardware() {

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Pedro builds the drivetrain (frontleft/frontright/backleft/backright) and localizer
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        spinner = hardwareMap.get(DcMotorEx.class, "spinner");
        blocker = hardwareMap.get(Servo.class, "blocker");

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        spinner.setDirection(DcMotorSimple.Direction.FORWARD);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        spinner.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setPower(0);
        shooter.setPower(0);
        spinner.setPower(0);
    }

    // ================= STOP =================
    private void stopIntake() {
        if (shooter != null) shooter.setPower(0);
        if (intake != null) intake.setPower(0);
        if (spinner != null) spinner.setPower(0);
    }

    private void stopAll() {
        shooterEnabled = false;
        stopIntake();
    }
}
