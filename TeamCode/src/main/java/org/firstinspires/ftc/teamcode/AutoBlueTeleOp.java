package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.hardware.lynx.LynxModule;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

@TeleOp(name = "Auto Blue", group = "TeleOp")

public class AutoBlueTeleOp extends LinearOpMode {

    // ================= HARDWARE =================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotor intake;
    private DcMotorEx shooter;
    private DcMotor spinner;

    private Servo blocker;
    private Servo leftflower;
    private Servo rightflower;
    private ServoImplEx indicator;   // goBILDA RGB indicator light (PWM)

    private VoltageSensor batteryVoltageSensor;

    private Limelight3A limelight;

    private List<LynxModule> hubs;

    // ================= SERVO =================

    private static final double BLOCKER_UP = 0.5;
    private static final double BLOCKER_DOWN = 0.2;
    private static final double LEFT_FLOWER_UP = 0.04;
    private static final double LEFT_FLOWER_DOWN = 0.645;
    private static final double RIGHT_FLOWER_UP = 0.75;
    private static final double RIGHT_FLOWER_DOWN = 0.135;

    // goBILDA RGB indicator light: servo position -> color (PWM range 500-2500 us).
    // Shows which side the robot thinks it is on.
    private static final double INDICATOR_FAR = 0.500;        // green
    private static final double INDICATOR_AUDIENCE = 0.666;   // purple
    private static final double INDICATOR_OFF = 0.0;


    // ================= SHOOTER =================

    private static final double TICKS_PER_REV = 28.0;
    private static final double MAX_ACHIEVABLE_RPM = 5200.0;

    private double targetRPM = 2250.0;
    private double rpmTolerance = 95.0;

    private static final double kV = 1.0 / MAX_ACHIEVABLE_RPM;
    private static final double kS = 0.04;
    private static final double kP = 0.0012;

    private boolean shooterEnabled = false;

    private static final double FEEDER_POWER = 0.90;

    // Time to let the blocker servo reach BLOCKER_UP before feeding
    private static final double BLOCKER_RAISE_MS = 500.0;
    private ElapsedTime blockerTimer = new ElapsedTime();
    private boolean autoRpm = true;

    // ================= BLUE CELL TAGS =================

    private static final int[] BLUE_AUDIENCE_CELL_TAGS = {
            38, 39, 40, 41
    };

    private static final int[] BLUE_FAR_CELL_TAGS = {
            42, 43, 44, 45
    };

    private boolean farCell = false;

    private int[] targetTags = BLUE_AUDIENCE_CELL_TAGS;

    // ================= AUTO SIDE SELECT =================
    // The robot switches FAR/AUDIENCE by itself from the tags the camera sees.
    // GP2 DPAD UP turns this on/off. DPAD LEFT/RIGHT still sets the side manually.

    private boolean autoSide = true;

    // Camera must keep seeing the other side this long before we switch (filters flicker)
    private static final double SIDE_SWITCH_CONFIRM_MS = 200.0;
    private ElapsedTime sideTimer = new ElapsedTime();
    private Boolean pendingSideFar = null;

    // ================= DISTANCE =================

    private static final double CAMERA_HEIGHT_IN = 16.25;
    private static final double CAMERA_ANGLE_DEG = 21.5;
    private static final double GOAL_TAG_HEIGHT_IN = 50;

    // ================= RPM TABLE =================

    // step 5
    private static final double[] RPM_TABLE_DIST_IN = {
            40, 45, 50, 55, 60, 65, 70, 75, 80, 85
    };

    // step 32
    private static final double[] RPM_TABLE_RPM = {
            2080, 2110, 2180, 2220, 2270, 2340, 2360, 2490, 2570, 2610
    };

    // ================= INITIALIZATION =================

    @Override
    public void runOpMode() {

        // Hardware mapping

        frontLeft = hardwareMap.get(DcMotor.class, "frontleft");
        frontRight = hardwareMap.get(DcMotor.class, "frontright");
        backLeft = hardwareMap.get(DcMotor.class, "backleft");
        backRight = hardwareMap.get(DcMotor.class, "backright");

        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        spinner = hardwareMap.get(DcMotor.class, "spinner");

        blocker = hardwareMap.get(Servo.class, "blocker");
        leftflower = hardwareMap.get(Servo.class, "leftflower");
        rightflower = hardwareMap.get(Servo.class, "rightflower");
        batteryVoltageSensor =
                hardwareMap.voltageSensor.iterator().next();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.setPollRateHz(50);
        limelight.pipelineSwitch(0);
        limelight.start();

        // Hub bulk caching: read all motor/encoder/sensor data from each hub in
        // ONE request per loop instead of one request per call, so the loop runs
        // faster. The cache is cleared at the top of every loop (init and main).
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Motor directions

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        shooter.setDirection(DcMotorSimple.Direction.FORWARD);

        // Motor modes

        frontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Brake behavior

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        blocker.setPosition(BLOCKER_DOWN);

        // Optional: robot still runs if "indicator" is not in the hardware config
        indicator = hardwareMap.tryGet(ServoImplEx.class, "indicator");
        if (indicator != null) {
            indicator.setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        updateIndicator();

        // ================= INIT: SELECT BLUE CELL =================

        while (opModeInInit()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            GoalTarget preview = findGoal();
            updateIndicator();
            
            telemetry.addLine("MEET 3 BLUE DISTANCE RPM");
            telemetry.addLine("BLUE ALLIANCE ONLY");
            telemetry.addLine("STARTS ON ALLIANCE CELL");
            telemetry.addLine("SIDE IS AUTO FROM CAMERA TAGS (GP2 DPAD UP = AUTO ON/OFF)");
            telemetry.addLine("MANUAL: GP2 DPAD LEFT/RIGHT = FAR/AUDIENCE");

            telemetry.addData("Target", targetName());
            telemetry.addData("Tags Seen", "%d (%s)", preview.tagCount, preview.targetIds);
            telemetry.addData("All Tags In View", preview.allIds);
            telemetry.addData("Limelight Connected",
                    limelight.isConnected());
            if (indicator != null) {
                telemetry.addData("Indicator found", indicator.getPosition());
            } else {
                telemetry.addData("Indicator NOT found","");

            }

            telemetry.update();
        }

        // ================= MAIN LOOP =================

        while (opModeIsActive()) {

            // Fresh sensor readings for this loop (one bulk read per hub)
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            // ================= DRIVE =================

            double speed = gamepad1.left_bumper ? 0.4 : 1.0;

            double y = -gamepad1.left_stick_y * speed;
            double x = gamepad1.left_stick_x * speed;
            double rx = gamepad1.right_stick_x * speed;

            double fl = y + x + rx;
            double bl = y - x + rx;
            double fr = y - x - rx;
            double br = y + x - rx;

            double max = Math.max(1.0, Math.max(
                    Math.max(Math.abs(fl), Math.abs(bl)),
                    Math.max(Math.abs(fr), Math.abs(br))
            ));

            frontLeft.setPower(fl / max);
            backLeft.setPower(bl / max);
            frontRight.setPower(fr / max);
            backRight.setPower(br / max);

            // ================= SHOOTER CONTROLS =================

            if (gamepad2.leftBumperWasPressed()) {
                shooterEnabled = !shooterEnabled;
            }

    
            // ================= SELECT BLUE CELL (TELEOP) =================
            // Driver tells the robot which side it is on.
            // Distance is then computed only from that cell's tags.

            if (gamepad2.dpadLeftWasPressed()) {
                farCell = true;           // FAR side  -> tags 42-45
                selectTargetCell();
                autoRpm = true;
            }

            if (gamepad2.dpadRightWasPressed()) {
                farCell = false;          // AUDIENCE side -> tags 38-41
                selectTargetCell();
                autoRpm = true;
            }

            // Turn automatic side detection on/off
            if (gamepad2.dpadUpWasPressed()) {
                autoSide = !autoSide;
                pendingSideFar = null;
            }

            // Find the correct goal AFTER selecting the location
            GoalTarget goal = findGoal();
            updateIndicator();

            if (gamepad2.leftTriggerWasPressed()) {
                shooterEnabled = false;
                shooter.setPower(0);
                spinner.setPower(0);
                intake.setPower(0);
                blocker.setPosition(BLOCKER_DOWN);
            }

            // ================= AUTO RPM =================

            if (autoRpm && goal.visible && goal.distanceIn > 0) {
                targetRPM = rpmForDistance(goal.distanceIn);
            }

            targetRPM = Range.clip(
                    targetRPM, 0, MAX_ACHIEVABLE_RPM);

            // ================= SHOOTER RPM =================

            double currentRPM =
                    (shooter.getVelocity() * 60.0) / TICKS_PER_REV;

            double rpmError = targetRPM - currentRPM;

            boolean atTargetSpeed =
                    Math.abs(rpmError) <= rpmTolerance;

            double shooterPower = 0;

            if (shooterEnabled) {

                double feedforward = targetRPM * kV + kS;
                double proportional = rpmError * kP;

                double desiredPower = feedforward + proportional;

                double voltage = batteryVoltageSensor.getVoltage();

                double voltageScale =
                        voltage > 8.0 ? 12.0 / voltage : 1.0;

                shooterPower = Range.clip(
                        desiredPower * voltageScale, 0, 1);
            }

            // ================= INTAKE CONTROLS =================

            if (gamepad1.rightBumperWasPressed()) {
                intake.setPower(1.0);
                spinner.setPower(1.0);
            }

            if (gamepad1.rightBumperWasReleased()) {
                intake.setPower(0);
                spinner.setPower(0);
            }

            if (gamepad1.rightTriggerWasPressed()) {
                intake.setPower(-1.0);
            }

            if (gamepad1.rightTriggerWasReleased()) {
                intake.setPower(0);
            }
            if (gamepad1.dpadUpWasPressed()) {
                leftflower.setPosition(LEFT_FLOWER_UP);
                rightflower.setPosition(RIGHT_FLOWER_UP);
            }
            if (gamepad1.dpadDownWasPressed()) {
                leftflower.setPosition(LEFT_FLOWER_DOWN);
                rightflower.setPosition(RIGHT_FLOWER_DOWN);
            }
            // ================= SPINNER REVERSE =================

            if (gamepad2.rightBumperWasPressed()) {
                spinner.setPower(-1.0);
            }

            if (gamepad2.rightBumperWasReleased()) {
                spinner.setPower(0);
            }

            // ================= UNJAM =================

            if (gamepad2.backWasPressed()) {

                spinner.setPower(-1.0);
                intake.setPower(-1.0);
                shooter.setPower(-1.0);

                sleep(200);

                stopAllMotors();

                shooterEnabled = false;
            }

            // ================= SHOOTER POWER =================

            // Normal shooter power, unless unjam or stop was requested.
            if (shooterEnabled) {
                shooter.setPower(shooterPower);
            } else if (gamepad2.right_trigger > 0.1) {
                shooter.setPower(-0.5);
            } else {
                shooter.setPower(0);
            }

            // ================= FEEDER =================

            if (gamepad2.bWasPressed()) {
                blocker.setPosition(BLOCKER_UP);
                blockerTimer.reset();
            }

            boolean blockerRaised =
                    blockerTimer.milliseconds() >= BLOCKER_RAISE_MS;

            if (gamepad2.b && blockerRaised && shooterEnabled && atTargetSpeed) {
                spinner.setPower(FEEDER_POWER);
                intake.setPower(1.0);
            } else if (gamepad2.b) {
                spinner.setPower(0);
                intake.setPower(0);
            }

                // ================= TELEMETRY =================

            telemetry.addLine("===== BLUE LIMELIGHT =====");

            telemetry.addData("Connected",
                    limelight.isConnected());

            telemetry.addData("Target", targetName());

            telemetry.addData("Side Select",
                    autoSide ? "AUTO (camera)" : "MANUAL (dpad)");

            telemetry.addData("Tags Seen", "%d (%s)", goal.tagCount, goal.targetIds);

            telemetry.addData("All Tags In View", goal.allIds);

            telemetry.addData("Goal Visible", goal.visible);

            telemetry.addData("Distance",
                    "%.1f inches", goal.distanceIn);

            telemetry.addData("Auto RPM",
                    autoRpm ? "ON" : "OFF");

            telemetry.addLine("===== SHOOTER =====");

            telemetry.addData("Shooter",
                    shooterEnabled ? "ON" : "OFF");

            telemetry.addData("Target RPM",
                    "%.0f", targetRPM);

            telemetry.addData("Current RPM",
                    "%.0f", currentRPM);

            telemetry.addData("Shooter Power",
                    "%.3f", shooterPower);

            telemetry.addData("At Target Speed",
                    atTargetSpeed);

            telemetry.addData("Battery",
                    "%.2f V", batteryVoltageSensor.getVoltage());

            telemetry.addData("Feeder",
                    gamepad2.b
                            ? (shooterEnabled && atTargetSpeed
                            ? "FEEDING" : "WAITING FOR RPM")
                            : "OFF");

            telemetry.update();
        }

        stopAllMotors();
        if (indicator != null) indicator.setPosition(INDICATOR_OFF);
        limelight.stop();
    }

    // ================= LIMELIGHT HELPERS =================

    private static class GoalTarget {
        boolean visible = false;
        int tagCount = 0;
        double ty = 0;
        double distanceIn = 0;
        String targetIds = "none";   // ids of the tags used for the goal
        String allIds = "none";      // ids of every tag in view
    }

    private void selectTargetCell() {

        targetTags = farCell
                ? BLUE_FAR_CELL_TAGS
                : BLUE_AUDIENCE_CELL_TAGS;
    }

    private String targetName() {

        return farCell
                ? "BLUE FAR CELL (42-45)"
                : "BLUE AUDIENCE CELL (38-41)";
    }

    private static boolean inList(int[] list, int id) {

        for (int tag : list) {
            if (tag == id) return true;
        }

        return false;
    }

    // Switch FAR/AUDIENCE from the tags the camera sees.
    // The side with more tags in view wins. A tie (or no red tags) changes nothing.
    // The new side must be seen for SIDE_SWITCH_CONFIRM_MS before we switch.
    private void updateSideFromTags(List<LLResultTypes.FiducialResult> tags) {

        if (!autoSide) {
            pendingSideFar = null;
            return;
        }

        int farSeen = 0;
        int audienceSeen = 0;

        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            if (inList(BLUE_FAR_CELL_TAGS, id)) farSeen++;
            if (inList(BLUE_AUDIENCE_CELL_TAGS, id)) audienceSeen++;
        }

        if (farSeen == audienceSeen) {
            pendingSideFar = null;       // nothing seen, or can't tell
            return;
        }

        boolean wantFar = farSeen > audienceSeen;

        if (wantFar == farCell) {
            pendingSideFar = null;       // already on the right side
            return;
        }

        if (pendingSideFar == null || pendingSideFar != wantFar) {
            pendingSideFar = wantFar;    // start confirming the new side
            sideTimer.reset();
            return;
        }

        if (sideTimer.milliseconds() >= SIDE_SWITCH_CONFIRM_MS) {
            farCell = wantFar;
            selectTargetCell();
            autoRpm = true;
            pendingSideFar = null;
        }
    }

    private boolean isTargetTag(int id) {

        for (int tag : targetTags) {
            if (tag == id) return true;
        }

        return false;
    }

    private GoalTarget findGoal() {

        GoalTarget goal = new GoalTarget();

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            pendingSideFar = null;
            return goal;
        }

        double tySum = 0;

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        // Decide FAR or AUDIENCE from ALL Blue tags in view, before filtering.
        updateSideFromTags(tags);

        StringBuilder allIds = new StringBuilder();
        StringBuilder targetIds = new StringBuilder();

        for (LLResultTypes.FiducialResult tag : tags) {

            int id = tag.getFiducialId();

            if (allIds.length() > 0) allIds.append(", ");
            allIds.append(id);

            if (isTargetTag(id)) {
                tySum += tag.getTargetYDegrees();
                goal.tagCount++;

                if (targetIds.length() > 0) targetIds.append(", ");
                targetIds.append(id);
            }
        }

        if (allIds.length() > 0) goal.allIds = allIds.toString();
        if (targetIds.length() > 0) goal.targetIds = targetIds.toString();

        if (goal.tagCount > 0) {
            goal.visible = true;
            goal.ty = tySum / goal.tagCount;
            goal.distanceIn = distanceToGoal(goal.ty);
        }

        return goal;
    }

    // ================= DISTANCE =================

    private double distanceToGoal(double tyDeg) {

        double angleRad = Math.toRadians(
                CAMERA_ANGLE_DEG + tyDeg);

        if (angleRad <= 0.01) return 0;

        return (GOAL_TAG_HEIGHT_IN - CAMERA_HEIGHT_IN)
                / Math.tan(angleRad);
    }

    // ================= RPM TABLE =================

    private double rpmForDistance(double distanceIn) {

        if (distanceIn <= RPM_TABLE_DIST_IN[0]) {
            return RPM_TABLE_RPM[0];
        }

        int last = RPM_TABLE_DIST_IN.length - 1;

        if (distanceIn >= RPM_TABLE_DIST_IN[last]) {
            return RPM_TABLE_RPM[last];
        }

        for (int i = 0; i < last; i++) {

            double d0 = RPM_TABLE_DIST_IN[i];
            double d1 = RPM_TABLE_DIST_IN[i + 1];

            if (distanceIn <= d1) {

                double t = (distanceIn - d0) / (d1 - d0);

                return RPM_TABLE_RPM[i]
                        + t * (RPM_TABLE_RPM[i + 1]
                        - RPM_TABLE_RPM[i]);
            }
        }

        return RPM_TABLE_RPM[last];
    }

    // ================= STOP MOTORS =================

    private void updateIndicator() {

        if (indicator == null) return;

        indicator.setPosition(farCell
                ? INDICATOR_FAR
                : INDICATOR_AUDIENCE);
    }

    private void stopAllMotors() {

        if (shooter != null) shooter.setPower(0);
        if (intake != null) intake.setPower(0);
        if (spinner != null) spinner.setPower(0);
    }
}