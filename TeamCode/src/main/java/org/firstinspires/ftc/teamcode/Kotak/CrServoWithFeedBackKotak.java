package org.firstinspires.ftc.teamcode.Kotak;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import dev.nextftc.hardware.impl.CRServoEx;
import dev.nextftc.hardware.impl.FeedbackCRServoEx;

public class CrServoWithFeedBackKotak extends LinearOpMode {

    private AnalogInput encoder;
    private CRServo servo;
    private FeedbackCRServoEx servoWithFeedback;

    @Override
    public void runOpMode(){

        encoder = hardwareMap.get(AnalogInput.class,"encoder");
        servo = hardwareMap.get(CRServo.class,"CRServo");
        servoWithFeedback = new FeedbackCRServoEx(0.2,() -> encoder,() -> servo);
        servoWithFeedback.setPower(0);

        waitForStart();
        while(opModeIsActive()){

            telemetry.addData("servo Feedback",servoWithFeedback.getFeedback().getVoltage());
            telemetry.addData("servo Pose",servoWithFeedback.getCurrentPosition());
            telemetry.addData("servo Pose",servoWithFeedback.getFeedback());
            telemetry.update();

        }
    }
}
