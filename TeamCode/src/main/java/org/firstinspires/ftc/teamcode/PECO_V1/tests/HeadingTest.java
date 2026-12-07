package org.firstinspires.ftc.teamcode.PECO_V1.tests;

import com.arcrobotics.ftclib.controller.PIDFController;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.PecosHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Heading PID Tuner")
public class HeadingTest extends LinearOpMode {

    private DcMotorEx fL, fR, bL, bR;
    private Follower follower;
    private PecosHardware hardware;

    private final double Hive_X = 60.0;
    private final double Hive_Y = 60.0;
    private double activeHiveY = Hive_Y;

    private double rx;

    // ================= PID CONSTANTS =================
    // Scaled for radian error (1 rad ≈ 57.3 deg)
    private double p = 0.60;
    private double i = 0.0;
    private double d = 0.0;
    private double f = 0.0;

    private double step = 0.01;

    // PID LIMITS
    private final double MAX_TURN = 0.7;
    private final double DEADBAND = Math.toRadians(1.0);

    // BUTTON STATES
    private boolean lastUp, lastDown;
    private boolean lastLeft, lastRight;
    private boolean lastA, lastB;
    private boolean lastX, lastY;

    private boolean lastPidActive = false;

    @Override
    public void runOpMode() throws InterruptedException {

        PIDFController headingpid = new PIDFController(p, i, d, f);

        hardware = new PecosHardware(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(72, 72, 0));

        // ================= MECANUM INIT =================

        fL = hardwareMap.get(DcMotorEx.class, "frontLeft");
        fR = hardwareMap.get(DcMotorEx.class, "frontRight");
        bL = hardwareMap.get(DcMotorEx.class, "backLeft");
        bR = hardwareMap.get(DcMotorEx.class, "backRight");

        fL.setDirection(DcMotorSimple.Direction.FORWARD);
        fR.setDirection(DcMotorSimple.Direction.REVERSE);
        bL.setDirection(DcMotorSimple.Direction.REVERSE);
        bR.setDirection(DcMotorSimple.Direction.REVERSE);

        fL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            follower.update();

            // ================= PID TUNING =================

            if (gamepad2.right_bumper) step = 0.05;
            else if (gamepad2.left_bumper) step = 0.001;
            else step = 0.01;

            if (gamepad2.dpad_up && !lastUp) p += step;
            if (gamepad2.dpad_down && !lastDown) p -= step;

            if (gamepad2.dpad_right && !lastRight) d += step;
            if (gamepad2.dpad_left && !lastLeft) d -= step;

            if (gamepad2.a && !lastA) i += step;
            if (gamepad2.b && !lastB) i -= step;

            if (gamepad2.x && !lastX) f += step;
            if (gamepad2.y && !lastY) f -= step;

            p = Math.max(0, p);
            i = Math.max(0, i);
            d = Math.max(0, d);
            f = Math.max(0, f);

            lastUp = gamepad2.dpad_up;
            lastDown = gamepad2.dpad_down;
            lastLeft = gamepad2.dpad_left;
            lastRight = gamepad2.dpad_right;
            lastA = gamepad2.a;
            lastB = gamepad2.b;
            lastX = gamepad2.x;
            lastY = gamepad2.y;

            headingpid.setPIDF(p, i, d, f);

            // ================= HEADING & DYNAMIC TARGET =================

            Pose currentPose = follower.pose();
            double heading = currentPose.heading();

            // Add +24 to Hive_Y when crossing the Y = 72 line (with 1-inch hysteresis)
            if (currentPose.y() > 73.0) {
                activeHiveY = Hive_Y + 24.0;
            } else if (currentPose.y() < 71.0) {
                activeHiveY = Hive_Y;
            }

            double targetHeading = Math.atan2(
                    activeHiveY - currentPose.y(),
                    Hive_X - currentPose.x()
            );

            double aux = targetHeading - heading;

            double error = Math.atan2(
                    Math.sin(aux),
                    Math.cos(aux)
            );

            // ================= PID CONTROL =================

            boolean pidActive = gamepad1.right_bumper;

            if (pidActive && !lastPidActive) {
                headingpid.reset();
            }

            double turn = 0;

            if (pidActive) {
                // Negate output: +rx turns clockwise (-heading), while +error requires counter-clockwise (+heading)
                turn = -headingpid.calculate(0, error);

                turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, turn));

                if (Math.abs(error) < DEADBAND) {
                    turn = 0;
                }
            } else {
                headingpid.reset();
            }

            lastPidActive = pidActive;

            // ================= GAMEPAD 1 - MECANUM =================

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1;

            double rotx = x * Math.cos(-heading) - y * Math.sin(-heading);
            double roty = x * Math.sin(-heading) + y * Math.cos(-heading);

            if (pidActive) {
                rx = turn;
            } else {
                rx = gamepad1.right_stick_x;
            }

            double denominator = Math.max(
                    Math.abs(roty) + Math.abs(rotx) + Math.abs(rx),
                    1.0
            );

            double frontLeftPower = (roty + rotx + rx) / denominator;
            double backLeftPower = (roty - rotx + rx) / denominator;
            double frontRightPower = (roty - rotx - rx) / denominator;
            double backRightPower = (roty + rotx - rx) / denominator;

            fL.setPower(frontLeftPower);
            bL.setPower(backLeftPower);
            fR.setPower(frontRightPower);
            bR.setPower(backRightPower);

            // ================= TELEMETRY =================

            telemetry.addLine("===== HEADING PID TUNER =====");
            telemetry.addData("P", "%.5f", p);
            telemetry.addData("I", "%.5f", i);
            telemetry.addData("D", "%.5f", d);
            telemetry.addData("F", "%.5f", f);
            telemetry.addData("Step", "%.5f", step);

            telemetry.addLine("-----------------------------");
            telemetry.addData("Robot Pose", "(%.1f, %.1f)", currentPose.x(), currentPose.y());
            telemetry.addData("Active Hive Target", "(%.1f, %.1f)", Hive_X, activeHiveY);
            telemetry.addData("Target Heading", "%.2f deg", Math.toDegrees(targetHeading));
            telemetry.addData("Current Heading", "%.2f deg", Math.toDegrees(heading));
            telemetry.addData("Error", "%.2f deg", Math.toDegrees(error));
            telemetry.addData("Turn Power", "%.3f", turn);
            telemetry.addData("PID Active", pidActive);
            telemetry.addData("P contribution", "%.5f", p * error);

            telemetry.update();
        }
    }
}