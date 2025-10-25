package org.firstinspires.ftc.teamcode.Kotak;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;


@TeleOp(name = "синдром туретта",group = "compet")
public class TuretServoTest extends LinearOpMode {

    private CRServo leftServo,rightServo;

    @Override
    public void runOpMode(){
        leftServo = hardwareMap.get(CRServo.class,"l_angle");
        rightServo = hardwareMap.get(CRServo.class,"r_angle");

        waitForStart();
        while(opModeIsActive()){
            if(gamepad1.a){
                leftServo.setPower(1);
                rightServo.setPower(1);
            }else if(gamepad1.b){
                leftServo.setPower(-1);
                rightServo.setPower(-1);
            }else{
                leftServo.setPower(0);
                rightServo.setPower(0);
            }

            telemetry.addData("радмир","гандон");

        }
    }
}
