package org.firstinspires.ftc.teamcode;

import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.*;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;


public class PecosHardware {
    double targ;
    public DcMotorEx lans,turr,transfer,poatetransfer;
    public DigitalChannel magneticLimit,beamBreak;

    public Servo hood, block,cam,ledL,ledR,depoli;
    public DigitalChannel limit;
    public PecosHardware(HardwareMap hardwareMap)
    {
        /// //////////////////////////////////
//        frontLeft=hardwareMap.get(DcMotorEx.class,"frontLeft");
//        frontRight=hardwareMap.get(DcMotorEx.class,"frontRight");
//        backLeft=hardwareMap.get(DcMotorEx.class,"backLeft");
//        backRight=hardwareMap.get(DcMotorEx.class,"backRight");
//
//        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
//        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
//        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
//        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        /// ///////////////////////////////// TODO miscare
        lans=hardwareMap.get(DcMotorEx.class,"lans");
        lans.setDirection(DcMotorSimple.Direction.REVERSE);
        hood=hardwareMap.get(Servo.class,"hood");
        transfer=hardwareMap.get(DcMotorEx.class,"transfer");
        poatetransfer=hardwareMap.get(DcMotorEx.class,"poatetransfer");
        block=hardwareMap.get(Servo.class,"block");
        turr=hardwareMap.get(DcMotorEx.class,"turr");
        beamBreak=hardwareMap.get(DigitalChannel.class, "beamBreak");
        beamBreak.setMode(DigitalChannel.Mode.INPUT);
        ledL=hardwareMap.get(Servo.class,"ledL");
        ledR=hardwareMap.get(Servo.class,"ledR");
        depoli=hardwareMap.get(Servo.class,"depoli");
        //lans.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    //TODO Red=0.00 Orange=0.125 Yellow=0.250 Green=0.375 Sage=0.438 Azure=0.500 Blue=0.625 Indigo=0.750
        ///TODO Violet=0.875 white=1

    }
    public void lansped()
    {
        lans.setVelocity(targ);
    }
    public void setLansPIDF(double p, double i, double d, double f) {
        // Înlocuiește setVelocityPIDFCoefficients cu setPIDFCoefficients:
        lans.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, i, d, f));
    }
    public double servDegreesToTicks(double degrees){return (double) degrees/320.0;}
    public double servTicksToDegrees(double ticks){return (double) ticks*360.0;}
    public void setLansVel(double targ){
        this.targ=targ;
;
    }
}
