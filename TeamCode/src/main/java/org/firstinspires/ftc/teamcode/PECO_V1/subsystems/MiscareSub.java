package org.firstinspires.ftc.teamcode.PECO_V1.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class MiscareSub extends SubsystemBase {

    private final DcMotorEx fL, fR, bL, bR;
    private final Follower follower;
    private final PIDFController headingPID;

    private final double HIVE_X = 60;
    private final double HIVE_Y = 68;

    private final double MAX_TURN = 0.7;
    private final double DEADBAND = Math.toRadians(2);

    private boolean headingEnabled = false;

    public MiscareSub(
            Follower follower,
            DcMotorEx fL,
            DcMotorEx fR,
            DcMotorEx bL,
            DcMotorEx bR
    ) {
        this.follower = follower;

        this.fL = fL;
        this.fR = fR;
        this.bL = bL;
        this.bR = bR;

        headingPID = new PIDFController(
                0.05,
                0.0,
                0.05,
                0.0
        );
    }

    // ================= HEADING =================

    public void setHeadingEnabled(boolean enabled) {

        if (enabled && !headingEnabled) {
            headingPID.reset();
        }

        if (!enabled && headingEnabled) {
            headingPID.reset();
        }

        headingEnabled = enabled;
    }

    private double getTargetHeading() {

        Pose pose = follower.pose();

        return Math.atan2(
                HIVE_Y - pose.y(),
                HIVE_X - pose.x()
        )+Math.PI/2;
    }

    private double getTurnPower() {

        double heading = follower.pose().heading();

        double error = getTargetHeading() - heading;

        error = Math.atan2(
                Math.sin(error),
                Math.cos(error)
        );

        if (Math.abs(error) < DEADBAND) {
            return 0;
        }

        double turn = headingPID.calculate(0, error);

        return Math.max(-MAX_TURN, Math.min(MAX_TURN, turn));
    }

    // ================= DRIVE =================

    public void drive(double x, double y, double rotation) {

        double heading = follower.pose().heading();

        // Field-centric transformation
        double rotx = x * Math.cos(-heading)
                - y * Math.sin(-heading);

        double roty = x * Math.sin(-heading)
                + y * Math.cos(-heading);

        double rx = headingEnabled ? getTurnPower() : rotation;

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
    }

    public void stop() {
        fL.setPower(0);
        fR.setPower(0);
        bL.setPower(0);
        bR.setPower(0);
    }

    public double getHeadingError() {

        double error = getTargetHeading() - follower.pose().heading();

        return Math.atan2(Math.sin(error), Math.cos(error));
    }
}