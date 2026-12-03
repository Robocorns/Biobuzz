package org.firstinspires.ftc.teamcode.PECO_V1.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@TeleOp(name = "Test Beam Break RAW")
public class TestBeamBreak extends LinearOpMode {

    @Override
    public void runOpMode() {

        DigitalChannel beam = hardwareMap.get(
                DigitalChannel.class, "beamBreak"
        );

        beam.setMode(DigitalChannel.Mode.INPUT);

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("RAW STATE", beam.getState());
            telemetry.addData("DETECTED", !beam.getState());
            telemetry.update();
        }
    }
}