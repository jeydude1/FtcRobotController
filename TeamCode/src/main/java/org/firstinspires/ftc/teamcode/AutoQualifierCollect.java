package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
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

import java.util.ArrayList;
import java.util.List;

/**
 * Qualifier autonomous with a second shot after collecting a ball from the flower.
 *
 * Pedro frame (inches, radians): +x = forward, +y = left, heading 0 = facing forward.
 *
 * Sequence:
 *   forward 9 -> SHOOT -> right 36 -> turn to COLLECT_HEADING -> forward COLLECT_FORWARD
 *   -> INTAKE for COLLECT_MS -> drive back COLLECT_FORWARD -> turn to RETURN_HEADING
 *   -> forward RETURN_FORWARD -> turn to SHOOT_HEADING -> SHOOT -> hold
 *
 * The steps run in order from one list (buildSteps), so adding more cycles means
 * adding entries there. Every value marked TUNE is a guess until measured on the field.
 */
@Autonomous(name = "Auto Qualifier Collect", group = "Autonomous")
public class AutoQualifierCollect extends LinearOpMode {

    // ================= TUNE: FLOWER COLLECTION =================
    private static final double COLLECT_HEADING = Math.toRadians(90);   // TUNE: turn to face the flower
    private static final double COLLECT_FORWARD = 12;                   // TUNE: inches forward to the ball
    private static final double COLLECT_MS = 1000;                      // TUNE: intake run time to grab the ball

    // ================= TUNE: RETURN TO SHOOT =================
    private static final double RETURN_HEADING = Math.toRadians(-90);   // TUNE: turn before the forward move
    private static final double RETURN_FORWARD = 12;                    // TUNE: inches forward to shoot spot
    private static final double SHOOT_HEADING = 0;                      // TUNE: heading to shoot from

    // Short constant-heading path used to rotate in place
    private static final double TURN_NUDGE_IN = 1.0;

    // ================= SERVO =================
    private static final double BLOCKER_UP = 0.5;     // holds balls back from the shooter
    private static final double BLOCKER_DOWN = 0.2;   // lets the ball roll in without touching the shooter

    // Flower servo positions (same as AutoRedTeleOp)
    private static final double LEFT_FLOWER_UP = 0.28;
    private static final double LEFT_FLOWER_DOWN = 0.78;
    private static final double RIGHT_FLOWER_UP = 0.7;
    private static final double RIGHT_FLOWER_DOWN = 0.18;

    // Same spin-up wait as AutoQualifier's START state
    private static final double SHOOTER_READY_TIMEOUT = 3000;

    // ================= SHOOTER (same as AutoQualifier) =================
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double MAX_ACHIEVABLE_RPM = 5200.0;

    private static final double kV = 1.0 / MAX_ACHIEVABLE_RPM;
    private static final double kS = 0.04;
    private static final double kP = 0.0012;

    private static final double TARGET_RPM = 2080;
    private static final double RPM_TOLERANCE = 90.0;

    private static final double FEEDER_POWER = 0.85;
    private static final double SHOOTING_TIME = 3000;

    // ================= HARDWARE =================
    private DcMotorEx intake;
    private DcMotorEx shooter;
    private DcMotorEx spinner;
    private Servo blocker;
    private Servo leftFlower;
    private Servo rightFlower;
    private VoltageSensor batteryVoltageSensor;
    private List<LynxModule> hubs;
    private Follower follower;

    private boolean atTargetSpeed = false;
    private double currentRPM = 0;
    private double rpmError = 0;
    private double shooterPower = 0;

    // ================= STEPS =================
    private enum StepType {
        DRIVE,         // Pedro path to pose, heading held at pose.heading()
        TURN,          // rotate in place to pose.heading()
        INTAKE,        // run intake for ms (blocker must be DOWN)
        BLOCKER_DOWN,  // instant: lower blocker so the ball can come in
        FLOWER_DOWN,   // instant: lower flower intake servos to collect
        FLOWER_UP,     // instant: raise flower intake servos after collecting
        BLOCKER_UP,    // instant: raise blocker before shooting
        SPIN_UP,       // blocker UP, wait for target RPM (or timeout), no feeding yet
        SHOOT          // wait for target RPM, then feed for SHOOTING_TIME
    }

    private static class Step {
        final StepType type;
        final Pose pose;
        final double ms;

        Step(StepType type, Pose pose, double ms) {
            this.type = type;
            this.pose = pose;
            this.ms = ms;
        }
    }

    // ================= STATE =================
    private final ElapsedTime runtime = new ElapsedTime();
    private List<Step> steps;
    private int stepIndex = 0;
    private boolean stepStarted = false;
    private boolean shootingTimerStarted = false;
    private boolean intakeOn = false;
    private Pose finalPose;

    // ================= MAIN =================
    @Override
    public void runOpMode() {

        initHardware();
        steps = buildSteps();
        finalPose = steps.get(steps.size() - 1).pose;

        telemetry.addLine("Auto Qualifier Collect Ready");
        telemetry.addData("Steps", steps.size());
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopAll();
            return;
        }

        runtime.reset();

        while (opModeIsActive() && stepIndex < steps.size()) {

            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            follower.update();

            Step step = steps.get(stepIndex);

            if (!stepStarted) {
                beginStep(step);
                stepStarted = true;
            }

            boolean feedRequested = false;
            boolean spinRequested = false;
            intakeOn = false;
            boolean done = false;

            switch (step.type) {

                case DRIVE:
                case TURN:
                    done = !follower.isBusy();
                    break;

                case INTAKE:
                    intakeOn = true;
                    spinRequested = true;   // spinner also runs while collecting
                    done = runtime.milliseconds() > step.ms;
                    break;

                case BLOCKER_DOWN:
                case BLOCKER_UP:
                case FLOWER_DOWN:
                case FLOWER_UP:
                    done = true;
                    break;

                case SPIN_UP:
                    done = atTargetSpeed || runtime.milliseconds() > step.ms;
                    break;

                case SHOOT:
                    feedRequested = true;
                    if (atTargetSpeed && !shootingTimerStarted) {
                        runtime.reset();
                        shootingTimerStarted = true;
                    }
                    done = shootingTimerStarted && runtime.milliseconds() > SHOOTING_TIME;
                    break;
            }

            updateShooter(feedRequested, intakeOn, spinRequested);

            if (done) {
                stepIndex++;
                stepStarted = false;
            }

            telemetry.addLine("===== AUTONOMOUS =====");
            telemetry.addData("Step", "%d / %d  %s", stepIndex + 1, steps.size(),
                    stepIndex < steps.size() ? steps.get(stepIndex).type : "DONE");
            Pose pose = follower.pose();
            telemetry.addData("x", "%.1f", pose.x());
            telemetry.addData("y", "%.1f", pose.y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
            telemetry.addData("Shooter", atTargetSpeed ? "READY" : "SPINNING UP");
            telemetry.addData("Current RPM", "%.0f", currentRPM);
            telemetry.addData("Battery Voltage", "%.2f V", batteryVoltageSensor.getVoltage());
            telemetry.update();
        }

        // Hold the last pose and turn everything off until the OpMode ends
        stopAll();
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

    // ================= STEP LIST =================
    private List<Step> buildSteps() {
        List<Step> s = new ArrayList<>();

        // Start -> spin up (blocker up, wait for RPM) -> drive -> shoot 1
        s.add(new Step(StepType.SPIN_UP, null, SHOOTER_READY_TIMEOUT));
        s.add(new Step(StepType.DRIVE, new Pose(-9, 0, 0), 0));
        s.add(new Step(StepType.SHOOT, null, 0));

        // Lower blocker, strafe right to the flower
        s.add(new Step(StepType.BLOCKER_DOWN, null, 0));
        s.add(new Step(StepType.DRIVE, new Pose(-9, -20, 0), 0));

        // Turn, lower flower servos, drive to the ball, collect with blocker down
        s.add(new Step(StepType.TURN, new Pose(-9, -20, -COLLECT_HEADING), 0));
        s.add(new Step(StepType.FLOWER_DOWN, null, 0));
        s.add(new Step(StepType.DRIVE, new Pose(-30, -20,  -COLLECT_HEADING), 0));
        Pose ballPose = forward(-30, -26, -COLLECT_HEADING, COLLECT_FORWARD);
        s.add(new Step(StepType.DRIVE, ballPose, 0));
        s.add(new Step(StepType.INTAKE, null, COLLECT_MS));
        // go back little to collect missing ball
        s.add(new Step(StepType.DRIVE, new Pose(-30, -25,  -COLLECT_HEADING), 0));
        // drive forward to collect the missing balls
        s.add(new Step(StepType.DRIVE, ballPose, 0));
        s.add(new Step(StepType.INTAKE, null, COLLECT_MS));

        // drive backward to shoot
        s.add(new Step(StepType.DRIVE, new Pose(-30, -20,  -COLLECT_HEADING), 0));
        s.add(new Step(StepType.FLOWER_UP, null, 0));

        //turn 90 degree and drive forward towards hive
        s.add(new Step(StepType.TURN, new Pose(-30, -20, Math.toRadians(-180)), 0));
        Pose hivePose = forward(-30, -20, Math.toRadians(-180), 65);
        s.add(new Step(StepType.DRIVE, hivePose, 0));

        //Ready to shoot to the hive - strafe 18 inches in X direction - not working why?
        s.add(new Step(StepType.DRIVE, new Pose(-95, 5, Math.toRadians(-180)), 0));

        //turn to shoot
        //s.add(new Step(StepType.TURN, new Pose(-95, -20, -COLLECT_HEADING), 0));


//        // Drive back, turn, drive forward, turn to shoot (blocker still down)
        //s.add(new Step(StepType.DRIVE, new Pose(-9, -36, COLLECT_HEADING), 0));
//        s.add(new Step(StepType.FLOWER_UP, null, 0));
//        s.add(new Step(StepType.TURN, new Pose(-9, -36, RETURN_HEADING), 0));
//        Pose returnPose = forward(-9, -36, RETURN_HEADING, RETURN_FORWARD);
//        s.add(new Step(StepType.DRIVE, returnPose, 0));
//        s.add(new Step(StepType.TURN, new Pose(returnPose.x(), returnPose.y(), SHOOT_HEADING), 0));
//
//        // Blocker up, spin spinner + intake, then shoot 2
//        s.add(new Step(StepType.PREP, null, PREP_MS));
//        s.add(new Step(StepType.SHOOT, null, 0));

        return s;
    }

    /** Point ahead of (x, y) along heading h by distance d. */
    private static Pose forward(double x, double y, double h, double d) {
        return new Pose(x + d * Math.cos(h), y + d * Math.sin(h), h);
    }

    private void beginStep(Step step) {
        switch (step.type) {
            case DRIVE:
                followTo(step.pose);
                break;
            case TURN:
                turnTo(step.pose.heading());
                break;
            case INTAKE:
                runtime.reset();
                break;
            case BLOCKER_DOWN:
                blocker.setPosition(BLOCKER_DOWN);
                break;
            case FLOWER_DOWN:
                leftFlower.setPosition(LEFT_FLOWER_DOWN);
                rightFlower.setPosition(RIGHT_FLOWER_DOWN);
                break;
            case FLOWER_UP:
                leftFlower.setPosition(LEFT_FLOWER_UP);
                rightFlower.setPosition(RIGHT_FLOWER_UP);
                break;
            case BLOCKER_UP:
                blocker.setPosition(BLOCKER_UP);
                break;
            case SPIN_UP:
                blocker.setPosition(BLOCKER_UP);
                runtime.reset();
                break;
            case SHOOT:
                runtime.reset();
                shootingTimerStarted = false;
                break;
        }
    }

    // ================= PEDRO =================
    /** Constant-heading path from the current pose to the target. */
    private void followTo(Pose target) {
        Pose current = follower.pose();
        follower.follow(line(current, target).constant(target.heading()));
    }

    /**
     * Rotate in place: a very short constant-heading path that ends at the same spot
     * but holds the new heading.
     */
    private void turnTo(double heading) {
        Pose current = follower.pose();
        Pose nudge = forward(current.x(), current.y(), current.heading(), TURN_NUDGE_IN);
        follower.follow(line(current, nudge).constant(heading));
    }

    // ================= SHOOTER =================
    private void updateShooter(boolean feedRequested, boolean intakeRequested, boolean spinRequested) {

        double currentTicksPerSec = shooter.getVelocity();

        currentRPM = (currentTicksPerSec * 60.0) / SHOOTER_TICKS_PER_REV;
        rpmError = TARGET_RPM - currentRPM;
        atTargetSpeed = Math.abs(rpmError) <= RPM_TOLERANCE;

        double feedforward = (TARGET_RPM * kV) + kS;
        double proportional = rpmError * kP;
        double desired12VPower = feedforward + proportional;

        double currentVoltage = batteryVoltageSensor.getVoltage();
        double voltageScale = currentVoltage > 8.0 ? 12.0 / currentVoltage : 1.0;

        shooterPower = Range.clip(desired12VPower * voltageScale, 0.0, 1.0);
        shooter.setPower(shooterPower);

        // Feeder runs when shooting at target speed, or during the pre-shot push
        boolean feeding = feedRequested && atTargetSpeed;
        spinner.setPower((feeding || spinRequested) ? FEEDER_POWER : 0.0);

        // Intake runs while feeding, pushing before a shot, or collecting
        intake.setPower((feeding || spinRequested || intakeRequested) ? 1.0 : 0.0);
    }

    // ================= HARDWARE INIT =================
    private void initHardware() {

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Pedro builds the drivetrain and localizer
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        spinner = hardwareMap.get(DcMotorEx.class, "spinner");
        blocker = hardwareMap.get(Servo.class, "blocker");
        leftFlower = hardwareMap.get(Servo.class, "leftflower");
        rightFlower = hardwareMap.get(Servo.class, "rightflower");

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

        // Blocker up and shooter on for the whole run, so the second shot needs no spin-up wait
        blocker.setPosition(BLOCKER_UP);
        leftFlower.setPosition(LEFT_FLOWER_UP);
        rightFlower.setPosition(RIGHT_FLOWER_UP);
    }

    // ================= STOP =================
    private void stopAll() {
        shooter.setPower(0);
        intake.setPower(0);
        spinner.setPower(0);
    }
}
