
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Servo Test", group = "TeleOp")
public class ServoTest extends LinearOpMode {

    // ================= HARDWARE =================

    private Servo rightflower;
    private Servo leftflower;

    private static double left_servo = 0.5;
    private static double right_servo = 0.5;

    // ================= SHOOTER CONSTANTS =================

    private static final double TICKS_PER_REV = 28.0;
    private static final double MAX_ACHIEVABLE_RPM = 5200.0;

    private double targetRPM = 2250.0;
    private double rpmTolerance = 90.0;

    private static final double kV = 1.0 / MAX_ACHIEVABLE_RPM;
    private static final double kS = 0.04;
    private static final double kP = 0.0012;

    private static final double FEEDER_POWER = 0.85;

    private boolean shooterEnabled = false;

    // ================= DRIVE =================

    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        // ================= HARDWARE INITIALIZATION =================

        leftflower = hardwareMap.get(Servo.class, "leftflower");
        rightflower = hardwareMap.get(Servo.class, "rightflower");

        // ================= MOTOR DIRECTIONS =================

        telemetry.addLine("Servo TeleOp Ready");
        telemetry.update();

        waitForStart();

        // ================= MAIN LOOP =================

        while (opModeIsActive()) {
            if(gamepad1.aWasPressed()){
                leftflower.setPosition(left_servo);
                left_servo = left_servo + 0.01;
                rightflower.setPosition(right_servo);
                right_servo = right_servo - 0.01;
                sleep(500);
            }
            if(gamepad1.bWasPressed()) {
                leftflower.setPosition(left_servo);
                left_servo = left_servo - 0.01;
                rightflower.setPosition(right_servo);
                right_servo = right_servo + 0.01;
                sleep(500);
            }
            if(gamepad1.xWasPressed()){
                double LEFT_FLOWER_UP = 0.28;
                double RIGHT_FLOWER_UP = 0.7;
                leftflower.setPosition(LEFT_FLOWER_UP);
                rightflower.setPosition(RIGHT_FLOWER_UP);
                sleep(500);
            }
            if(gamepad1.yWasPressed()) {
                double LEFT_FLOWER_DOWN = 0.78;
                double RIGHT_FLOWER_DOWN = 0.18;

                leftflower.setPosition(LEFT_FLOWER_DOWN);
                rightflower.setPosition(RIGHT_FLOWER_DOWN);
                sleep(500);
            }

            telemetry.addLine("Left Position: "+leftflower.getPosition());
            telemetry.addLine("Right Position: "+rightflower.getPosition());
            telemetry.update();
        }
    }


}
