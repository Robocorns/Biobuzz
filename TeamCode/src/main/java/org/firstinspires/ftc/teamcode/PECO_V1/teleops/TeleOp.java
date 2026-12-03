//
//package org.firstinspires.ftc.teamcode.PECO_V1.teleops;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//
//import org.firstinspires.ftc.teamcode.PecosHardware;
//import org.firstinspires.ftc.teamcode.pedro.Constants;
//
//@com.qualcomm.robotcore.eventloop.opmode.TeleOp (name = "teleoptestini", group = "teleopsG")
//public class  TeleOp extends LinearOpMode {
//
//    private Follower follower;
//
//    // ================= MECANUM =================
//
//    private DcMotorEx fL, fR, bL, bR;
//
//    // ================= SHOOTER =================
//
//    public int vel = 0;
//    public int ang = 0;
//
//    private final int VEL_STEP = 50;
//    private final int ANG_STEP = 5;
//
//    // ================= DEBOUNCE =================
//
//    private boolean rbPressed = false;
//    private boolean lbPressed = false;
//
//    private boolean xPressed = false;
//    private boolean yPressed = false;
//    private int floare=0;
//
//    // ================= HARDWARE =================
//
//    private PecosHardware hardware;
//
//    @Override
//    public void runOpMode() throws InterruptedException {
//
//        hardware = new PecosHardware(hardwareMap);
//
//        follower = Constants.create(hardwareMap);
//        follower.setPose(new Pose(0, 0, 0));
//
//        // ================= MECANUM INIT =================
//
//        fL = hardwareMap.get(DcMotorEx.class, "frontLeft");
//        fR = hardwareMap.get(DcMotorEx.class, "frontRight");
//        bL = hardwareMap.get(DcMotorEx.class, "backLeft");
//        bR = hardwareMap.get(DcMotorEx.class, "backRight");
//
//        fL.setDirection(DcMotorSimple.Direction.FORWARD);
//        fR.setDirection(DcMotorSimple.Direction.REVERSE);
//        bL.setDirection(DcMotorSimple.Direction.REVERSE);
//        bR.setDirection(DcMotorSimple.Direction.REVERSE);
//
//        fL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        fR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        bL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        bR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//
//        // ================= LAUNCHER INIT =================
//
//        hardware.lans.setMode(
//                DcMotor.RunMode.RUN_USING_ENCODER
//        );
//
//        hardware.setLansPIDF(10.0, 3.0, 0.0, 12.0);
//
//        hardware.lans.setMode(
//                DcMotor.RunMode.RUN_USING_ENCODER
//        );
//
//        telemetry.addLine("TeleOp pregatit. Apasa START.");
//        telemetry.update();
//
//        waitForStart();
//
//        if (isStopRequested()) return;
//
//        // ================= MAIN LOOP =================
//
//        while (opModeIsActive()) {
//
//            // ================= PEDRO LOCALIZATION =================
//            if(gamepad2.dpad_up)
//                hardware.depoli.setPosition(0);
//            else if(gamepad2.dpad_down)
//                hardware.depoli.setPosition(hardware.servDegreesToTicks(140));
//            follower.update();
//
//            Pose currentPose = follower.pose();
//            double heading=currentPose.heading();
//
//
//            // ================= GAMEPAD 1 - MECANUM =================
//
//            double y = -gamepad1.left_stick_y;
//            double x = gamepad1.left_stick_x * 1.1;
//            double rx = gamepad1.right_stick_x * 0.5;
//
//            double rotx=x*Math.cos(-heading)-y*Math.sin(-heading);
//            double roty=x*Math.sin(-heading)+y*Math.cos(-heading);
//            double denominator = Math.max(
//                    Math.abs(y) + Math.abs(x) + Math.abs(rx),
//                    1.0
//            );
//
//            double frontLeftPower = (roty + rotx + rx) / denominator;
//            double backLeftPower = (roty - rotx + rx) / denominator;
//            double frontRightPower = (roty - rotx - rx) / denominator;
//            double backRightPower = (roty + rotx - rx) / denominator;
//
//            fL.setPower(frontLeftPower);
//            bL.setPower(backLeftPower);
//            fR.setPower(frontRightPower);
//            bR.setPower(backRightPower);
//
//            // ================= GAMEPAD 2 - VELOCITY =================
//
//            if (gamepad2.right_bumper && !rbPressed) {
//                vel += VEL_STEP;
//            }
//            rbPressed = gamepad2.right_bumper;
//
//            if (gamepad2.left_bumper && !lbPressed) {
//                vel = Math.max(0, vel - VEL_STEP);
//            }
//            lbPressed = gamepad2.left_bumper;
//
//            // ================= GAMEPAD 2 - HOOD =================
//
//            if (gamepad2.y && !yPressed) {
//                ang += ANG_STEP;
//            }
//            yPressed = gamepad2.y;
//
//            if (gamepad2.x && !xPressed) {
//                ang = Math.max(0, ang - ANG_STEP);
//            }
//            xPressed = gamepad2.x;
//
//            // ================= GAMEPAD 2 - BLOCK =================
//
//            if (gamepad2.b) {
//                hardware.block.setPosition(
//                        hardware.servDegreesToTicks(0)
//                );
//            } else if (gamepad2.a) {
//                hardware.block.setPosition(
//                        hardware.servDegreesToTicks(100)
//                );
//            }
//
//            // ================= GAMEPAD 2 - HARDWARE CONTROL =================
//
//            hardware.lans.setVelocity(vel);
//
//            hardware.hood.setPosition(
//                    hardware.servDegreesToTicks(ang)
//            );
//
//            double transferPower =
//                    gamepad2.left_trigger - gamepad2.right_trigger;
//
//            hardware.transfer.setPower(transferPower);
//            hardware.poatetransfer.setPower(transferPower);
//
//            // ================= TELEMETRY =================
//
//            telemetry.addLine("========== MATCH TELEOP ==========");
//
//            telemetry.addLine("--- GAMEPAD 2 / SHOOTER ---");
//
//            telemetry.addData("Launcher TARGET", vel);
//            telemetry.addData(
//                    "Launcher ACTUAL",
//                    hardware.lans.getVelocity()
//            );
//
//            telemetry.addData("Hood ANGLE", ang);
//            telemetry.addData("Transfer Power", transferPower);
//
//            telemetry.addLine("--------------------------------");
//
//            telemetry.addData("Front Left", fL.getPower());
//            telemetry.addData("Front Right", fR.getPower());
//            telemetry.addData("Back Left", bL.getPower());
//            telemetry.addData("Back Right", bR.getPower());
//
//            telemetry.addLine("--------------------------------");
//
//            telemetry.addData("X", currentPose.x());
//            telemetry.addData("Y", currentPose.y());
//            telemetry.addData("Heading", currentPose.heading());
//
//            telemetry.update();
//        }
//
//        // ================= STOP =================
//
//        fL.setPower(0);
//        fR.setPower(0);
//        bL.setPower(0);
//        bR.setPower(0);
//
//        hardware.lans.setPower(0);
//        hardware.transfer.setPower(0);
//        hardware.poatetransfer.setPower(0);
//    }
//}
