package org.firstinspires.ftc.teamcode.PECO_V1.teleops;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.PECO_V1.subsystems.LansSub;
import org.firstinspires.ftc.teamcode.PECO_V1.subsystems.MiscareSub;
import org.firstinspires.ftc.teamcode.PecosHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class TeleOpBunicel extends LinearOpMode {
    private Follower follower;
    private PecosHardware hardware;
    private MiscareSub drive;
    private LansSub launcher;

    public int vel = 0;
    public int ang = 0;

    private final int VEL_STEP = 50;
    private final int ANG_STEP = 5;

    private final double LED_PURPLE = 230.0;
    private double currentLedColor = 150.0; // Normal latched LED color

    // ================= DEBOUNCE =================

    private boolean rbPressed = false;
    private boolean lbPressed = false;

    private boolean xPressed = false;
    private boolean yPressed = false;
    private double ang_depoli = 0;
    private double ang_block = 0;

    private void setLedDegrees(double degrees) {
        double pos = hardware.servDegreesToTicks(degrees);
        hardware.ledL.setPosition(pos);
        hardware.ledR.setPosition(pos);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Pose currentpose;
        hardware = new PecosHardware(hardwareMap);
        launcher = new LansSub(hardware);
        follower = Constants.create(hardwareMap);
        drive = new MiscareSub(
                follower,
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"),
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight")
        );
        follower.setPose(new Pose(72, 72, 0));

        setLedDegrees(currentLedColor);

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {
            follower.update();

            boolean headingLocked = gamepad1.right_bumper;
            drive.setHeadingEnabled(headingLocked);
            drive.drive(
                    gamepad1.left_stick_x * 1.1,
                    -gamepad1.left_stick_y,
                    gamepad1.right_stick_x * 0.6
            );

            currentpose = follower.pose();

            // Velocity
            if (gamepad2.right_bumper && !rbPressed) {
                vel += VEL_STEP;
            }
            rbPressed = gamepad2.right_bumper;

            if (gamepad2.left_bumper && !lbPressed) {
                vel = Math.max(0, vel - VEL_STEP);
            }
            lbPressed = gamepad2.left_bumper;

            // Hood
            if (gamepad2.y && !yPressed) {
                ang += ANG_STEP;
            }
            yPressed = gamepad2.y;

            if (gamepad2.x && !xPressed) {
                ang = (ang - ANG_STEP);
            }
            xPressed = gamepad2.x;

            // ================= GAMEPAD 2 - BLOCK =================

            if (gamepad2.b) {
                launcher.setBlockOpen(false);
                ang_block = 0;
                currentLedColor = 150.0;
            } else if (gamepad2.a) {
                launcher.setBlockOpen(true);
                ang_block = 100;
                currentLedColor = 90.0;
            }

            // ================= LEDS ===============================
            // Purple (230 deg) while holding gamepad1 right_bumper, otherwise normal latched color
            if (headingLocked) {
                setLedDegrees(LED_PURPLE);
            } else {
                setLedDegrees(currentLedColor);
            }

            // ================= DEPOLI =============================
            if (gamepad2.dpad_up)
                ang_depoli = 0;
            else if (gamepad2.dpad_down)
                ang_depoli = 140;

            // ================= INTAKE+TRANSFER ====================
            hardware.transfer.setPower(gamepad2.left_trigger - gamepad2.right_trigger);
            hardware.poatetransfer.setPower(gamepad2.left_trigger - gamepad2.right_trigger);

            // ================= LAUNCHER SUBSYSTEM =================
            hardware.block.setPosition(hardware.servDegreesToTicks(ang_block));
            hardware.depoli.setPosition(hardware.servDegreesToTicks(ang_depoli));
            launcher.setVelocity(-vel);
            launcher.setHoodAngle(ang);
            launcher.update();

            // ====================== TELEMETRY ===================
            telemetry.addLine("--------------------------------");
            telemetry.addData("Velocity TARGET", vel);
            telemetry.addData("Calculated Angle", ang);
            telemetry.addLine("--------------------------------");
            telemetry.addData("Pose", "(%.1f, %.1f)", currentpose.x(), currentpose.y());
            telemetry.addData("Active Hive Y", drive.getActiveHiveX());
            telemetry.addData("Heading Error (deg)", "%.2f", Math.toDegrees(drive.getHeadingError()));
            telemetry.addLine("--------------------------------");
            telemetry.update();
        }
    }
}