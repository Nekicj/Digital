package org.firstinspires.ftc.teamcode.OpModes;


import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.BaseController;
import org.firstinspires.ftc.teamcode.Controllers.Niggantroller;
import org.firstinspires.ftc.teamcode.Controllers.ShooterController;
import org.firstinspires.ftc.teamcode.Utils.asmConfig;
import org.firstinspires.ftc.teamcode.Utils.asmGamepadEx;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;


@Config
@TeleOp(name = "Base Op",group = "Competition")
public class baseOp extends LinearOpMode {
    private BaseController baseController;
    private asmGamepadEx driver1;

    private Follower follower;
    @Override
    public void runOpMode() {
        follower = Constants.createFollower(hardwareMap);
        follower.update();

        follower.startTeleopDrive(true);
        follower.setStartingPose(new Pose(0,0,0));

//        pathToScore = follower.pathBuilder()
//                .addPadth(new Path(new BezierLine(follower::getPose, new Pose(0,0,0))))
//                .setHeadingInterpolation(HeadingInterpolator.linearFromPoint(follower::getHeading, Math.toRadians(0), 1))
//                .build();

        waitForStart();

        while (opModeIsActive()){

            double forward = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double rotate = -gamepad1.right_stick_x;

            if(forward <= 0.05 && forward >= -0.05){
                forward = 0;
            }
            if(strafe <= 0.05 && strafe >= -0.05){
                strafe = 0;
            }
            if(rotate <= 0.05 && rotate>= -0.05){
                rotate = 0;
            }

            follower.update();
            follower.setTeleOpDrive(
                    forward ,
                    strafe ,
                    rotate *0.7,
                    false // Robot Centric
            );


//            if(driver1.isAPressed()){
//                poseScore = follower.getPose();
//            }
//
//            if(driver1.isLeftTriggerPressed(0.2)){
//                pathToScore = follower.pathBuilder()
//                        .addPath(new Path(new BezierLine(follower::getPose, poseScore)))
//                        .setHeadingInterpolation(HeadingInterpolator.linearFromPoint(follower::getHeading,poseScore.getHeading(), 1))
//                        .build();
//                follower.followPath(pathToScore);
//            }





//            if(!toArtifact){
//                baseController.update(gamepad1.left_stick_x,-gamepad1.left_stick_y,gamepad1.right_stick_x,1,gamepad1.left_trigger > 0,false);
//            }else{
//                baseController.update(gamepad1.left_stick_x,-gamepad1.left_stick_y,gamepad1.right_stick_x,1,gamepad1.left_trigger > 0,false);
//            }


        }
    }

}
