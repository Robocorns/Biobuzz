
package org.firstinspires.ftc.teamcode.PECO_V1.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.PecosHardware;

public class LansSub extends SubsystemBase {

    private final PecosHardware hardware;

    // ================= LAUNCHER PIDF =================

    private static final double P = 10.0;
    private static final double I = 3.0;
    private static final double D = 0.0;
    private static final double F = 12.0;

    // ================= HOOD =================

    private static final double KP = -20.0;
    private static final double MAX_ANGLE = 150.0;
    private static final double MIN_ANGLE = 0.0;

    // ================= VELOCITY FILTER =================

    private static final double FILTER = 0.70;

    // ================= BALL DETECTION =================

    private static final double BALL_VELOCITY_DROP = 40.0;
    private static final double READY_PERCENT = 0.90;
    private static final double REFERENCE_FILTER = 0.02;

    private double launcherReferenceVelocity = 0;

    private boolean launcherReady = false;
    private boolean firstBallDetected = false;

    // ================= VARIABLES =================

    private double targetVelocity = 0;
    private double baseAngle = 0;
    private double filteredVelocity = 0;

    private double calculatedAngle = 0;
    private double hoodTarget = 0;

    private boolean blockOpen = false;

    public LansSub(PecosHardware hardware) {

        this.hardware = hardware;

        hardware.lans.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        hardware.setLansPIDF(P, I, D, F);
    }

    // ================= SETTINGS =================

    public void setVelocity(double velocity) {
        targetVelocity = Math.max(0, velocity);
    }

    public void setHoodAngle(double angle) {
        baseAngle = angle;
    }

    public void setBlockOpen(boolean open) {

        // Detectăm tranziția block închis -> deschis
        if (open && !blockOpen) {

            firstBallDetected = false;
            launcherReady = false;
            launcherReferenceVelocity = 0;
        }

        blockOpen = open;
    }

    // ================= UPDATE =================

    public void update() {

        double actualVelocity = hardware.lans.getVelocity();

        // Velocity filter
        filteredVelocity += FILTER *
                (actualVelocity - filteredVelocity);

        // Launcher velocity
        hardware.lans.setVelocity(targetVelocity);

        // ================= FIRST BALL DETECTION =================
// ================= FIRST BALL DETECTION =================

        if (blockOpen && !firstBallDetected && targetVelocity > 0) {

            if (!launcherReady) {

                if (filteredVelocity >= targetVelocity * 0.90) {

                    launcherReady = true;
                    launcherReferenceVelocity = filteredVelocity;
                }

            } else {

                double velocityDrop =
                        launcherReferenceVelocity - filteredVelocity;

                if (velocityDrop >= BALL_VELOCITY_DROP) {

                    firstBallDetected = true;

                } else {

                    launcherReferenceVelocity +=
                            0.02 * (filteredVelocity - launcherReferenceVelocity);
                }
            }
        }

        // ================= CALCULATED ANGLE =================

        calculatedAngle = calculateAngle(
                baseAngle,
                filteredVelocity,
                targetVelocity
        );
        // ================= HOOD CONTROL =================

        if (blockOpen && !firstBallDetected) {

            hoodTarget = baseAngle + 25;

        } else if (blockOpen && firstBallDetected) {

            hoodTarget = calculateAngle(
                    baseAngle - 25,
                    filteredVelocity,
                    targetVelocity
            );

        } else {

            hoodTarget = calculateAngle(
                    baseAngle,
                    filteredVelocity,
                    targetVelocity
            );
        }

// Safety limits
        hoodTarget = Math.max(
                MIN_ANGLE,
                Math.min(MAX_ANGLE, hoodTarget)
        );
        hardware.hood.setPosition(
                hardware.servDegreesToTicks(hoodTarget)
        );
    }

    // ================= CALCULATED ANGLE =================

    private double calculateAngle(
            double angle,
            double actualVelocity,
            double targetVelocity
    ) {

        if (targetVelocity <= 0) {
            return angle;
        }

        double error = (targetVelocity - actualVelocity)
                / targetVelocity;

        return angle + KP * error;
    }

    // ================= GETTERS =================

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getActualVelocity() {
        return hardware.lans.getVelocity();
    }

    public double getFilteredVelocity() {
        return filteredVelocity;
    }

    public double getBaseAngle() {
        return baseAngle;
    }

    public double getCalculatedAngle() {
        return calculatedAngle;
    }

    public double getHoodTarget() {
        return hoodTarget;
    }

    public boolean isBlockOpen() {
        return blockOpen;
    }

    public boolean isFirstBallDetected() {
        return firstBallDetected;
    }

    public boolean isLauncherReady() {
        return launcherReady;
    }

    public double getLauncherReferenceVelocity() {
        return launcherReferenceVelocity;
    }

    public double getVelocityDrop() {
        return launcherReferenceVelocity - filteredVelocity;
    }

    // ================= STOP =================

    public void stop() {
        targetVelocity = 0;
        hardware.lans.setVelocity(0);
    }
}
