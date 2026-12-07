package org.firstinspires.ftc.teamcode.PECO_V1.tests;

import static java.lang.Math.max;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.PecosHardware;

@Configurable
@TeleOp(name = "Test Shooter - Manual Tuning", group = "Tests")
public class TestShooterUnic extends LinearOpMode {

    TelemetryManager tm;
    Gamepad gm1;

    // ================= MECANUM =================
    private DcMotorEx fL, fR, bL, bR;

    // ================= VARIABILE PANELS =================
    public static double lansP = 10.0;
    public static double lansI = 3.0;
    public static double lansD = 0.0;
    public static double lansF = 12.0;

    public static int vel = 0;
    public static int nang = 0;
    public static double angleKp = 20.0;
    public static double transferSpeed = 1.0;
    public static double BALL_VELOCITY_DROP = 40;
    public static int useFirstBallLogic = 0;
    // ================= VARIABILE INTERNE =================

    private boolean blockOpen = false;
    private boolean firstBallDetected = false;
    private boolean launcherReady = false;
    private double launcherReferenceVelocity = 0;

    private boolean aPressed = false;
    private boolean bPressed = false;

    private PecosHardware hardware;

    @Override
    public void runOpMode() throws InterruptedException {

        tm = PanelsTelemetry.INSTANCE.getTelemetry();
        hardware = new PecosHardware(hardwareMap);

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

        hardware.lans.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        hardware.setLansPIDF(lansP, lansI, lansD, lansF);
        hardware.lans.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double lastP = lansP;
        double lastI = lansI;
        double lastD = lansD;
        double lastF = lansF;
        double hoodAngle=0;



        telemetry.addLine("Pregatit. Apasa START.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // ================= MAIN LOOP =================
        while (opModeIsActive()) {

            gm1 = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);

            double Avel = hardware.lans.getVelocity();

            // ================= MECANUM DRIVE =================
            double y = -gm1.left_stick_y;
            double x = gm1.left_stick_x * 1.1;
            double rx = gm1.right_stick_x * 0.5;

            double denominator = max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
            fL.setPower((y + x + rx) / denominator);
            bL.setPower((y - x + rx) / denominator);
            fR.setPower((y - x - rx) / denominator);
            bR.setPower((y + x - rx) / denominator);

            // ================= BLOCK CONTROL =================
            if (gm1.a && !aPressed) {
                blockOpen = true;
                firstBallDetected = false;
                launcherReady = false;
                launcherReferenceVelocity = 0;
                hardware.block.setPosition(hardware.servDegreesToTicks(80));
            }
            aPressed = gm1.a;

            if (gm1.b && !bPressed) {
                blockOpen = false;
                firstBallDetected = false; // Resetăm și aici pentru siguranță la închidere
                launcherReady = false;
                hardware.block.setPosition(hardware.servDegreesToTicks(10));
            }
            bPressed = gm1.b;

            // ================= FIRST BALL DETECTION =================
            if (useFirstBallLogic == 1 && blockOpen && !firstBallDetected && vel > 0) {
                if (!launcherReady) {
                    if (Avel >= vel - 15) {
                        launcherReady = true;
                        launcherReferenceVelocity = Avel;
                    }
                } else {
                    double velocityDrop = launcherReferenceVelocity - Avel;
                    if (velocityDrop >= BALL_VELOCITY_DROP) {
                        firstBallDetected = true;
                    } else {
                        launcherReferenceVelocity += 0.1 * (Avel - launcherReferenceVelocity);
                    }
                }
            }

            // ================= HOOD CONTROL =================
            if (useFirstBallLogic == 1) {
                if (blockOpen && !firstBallDetected) {
                    hoodAngle = nang + 25;
                } else if (firstBallDetected) {
                    hoodAngle = CalculatedAngle(nang, Avel, vel, angleKp);
                } else {
                    hoodAngle = nang;
                }
            } else {
                hoodAngle = CalculatedAngle(nang, Avel, vel, angleKp);
            }

            hoodAngle = Math.max(0, Math.min(190, hoodAngle));
            hardware.hood.setPosition(hardware.servDegreesToTicks(hoodAngle));

            // ================= UPDATE PIDF LIVE =================
            if (lansP != lastP || lansI != lastI || lansD != lastD || lansF != lastF) {
                hardware.setLansPIDF(lansP, lansI, lansD, lansF);
                hardware.lans.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                lastP = lansP;
                lastI = lansI;
                lastD = lansD;
                lastF = lansF;
            }

            // ================= HARDWARE CONTROL =================
            hardware.lans.setVelocity(-vel);

            double transferPower = (gm1.left_trigger - gm1.right_trigger) * transferSpeed;
            hardware.transfer.setPower(transferPower);
            hardware.poatetransfer.setPower(transferPower);
            hardware.depoli.setPosition(hardware.servDegreesToTicks(0));

            // ================= TELEMETRY PANELS =================
            tm.addData("P", lansP);
            tm.addData("I", lansI);
            tm.addData("D", lansD);
            tm.addData("F", lansF);

            tm.addData("Velocity TARGET", -vel);
            tm.addData("Velocity ACTUAL", Avel);

            tm.addData("Hood NANGLE", nang);
            tm.addData("Hood Actual", hoodAngle);
            tm.addData("citire hood", hardware.servTicksToDegrees(hardware.hood.getPosition()));

            tm.addData("Velocity Drop", launcherReferenceVelocity - Avel);
            tm.addData("First Ball Detected", firstBallDetected);

            tm.addData("TRANSFER SPEED", transferSpeed);
            tm.addData("Transfer Power", transferPower);
            tm.update();

            telemetry.addData("Target RPM", vel);
            telemetry.addData("Actual RPM", Avel);
            telemetry.update();
        }

        fL.setPower(0);
        fR.setPower(0);
        bL.setPower(0);
        bR.setPower(0);
        hardware.lans.setPower(0);
        hardware.transfer.setPower(0);
        hardware.poatetransfer.setPower(0);
    }

    private double CalculatedAngle(int nang, double Avel, int vel, double Kp) {
        if (vel <= 0) return nang;
        double error = (vel - Avel) / vel;
        return nang + Kp * error;
    }
}