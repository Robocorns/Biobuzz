//package org.firstinspires.ftc.teamcode.events;
//
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//@TeleOp
//public class elevate extends LinearOpMode{
//    private DcMotorEx dreapta, stanga;
//
//
//    @Override
//    public void runOpMode() throws InterruptedException {
//        dreapta=hardwareMap.get(DcMotorEx.class,"dreapta");
//        stanga=hardwareMap.get(DcMotorEx.class,"stanga");
//        waitForStart();
//        while(opModeIsActive())
//        {
//
//            if(gamepad1.dpad_up)//fata
//            {
//                stanga.setPower(1);
//                dreapta.setPower(1);
//            }
//            else if(gamepad1.dpad_down)//spate
//            {
//                stanga.setPower(-1);
//                dreapta.setPower(-1);
//            }
//            else if(gamepad1.x)//stanga
//            {
//                stanga.setPower(0);
//                dreapta.setPower(1);
//            }
//            else if(gamepad1.b)//dreapta
//            {
//                stanga.setPower(1);
//                dreapta.setPower(0);
//            }
//            else//repaus
//
//            {
//                stanga.setPower(0);
//                dreapta.setPower(0);
//            }
//
//
//        }
//    }
//}
