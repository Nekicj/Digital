package org.firstinspires.ftc.teamcode.OpModes;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Niggantroller;
import org.firstinspires.ftc.teamcode.Controllers.BaseController;
import org.firstinspires.ftc.teamcode.Controllers.ShooterController;
import org.firstinspires.ftc.teamcode.Utils.asmConfig;
import org.firstinspires.ftc.teamcode.Utils.asmGamepadEx;


@Config
@TeleOp(name = "Solo TelePopus",group = "Competition")
public class ogreOp extends LinearOpMode {
    private Niggantroller niggantroller;
    private BaseController baseController;
    private asmGamepadEx driver1;

    private double targetVelocityToCheck = asmConfig.motorVelocityCloseTeleop;
    private double offset = asmConfig.motorOffsetCloseTeleop;
    private boolean toArtifact = false;
    @Override
    public void runOpMode() {

        driver1 = new asmGamepadEx(gamepad1);
        niggantroller = new Niggantroller(hardwareMap);
        baseController = new BaseController();
        baseController.initialize(hardwareMap);


        telemetry.addData("Status, ","Initialized");
        waitForStart();

        while (opModeIsActive()){
            driver1.update();


            if(!toArtifact){
                baseController.update(gamepad1.left_stick_x,-gamepad1.left_stick_y,gamepad1.right_stick_x,1,gamepad1.left_trigger > 0,false);
            }else{
                baseController.update(gamepad1.left_stick_x,-gamepad1.left_stick_y,gamepad1.right_stick_x,1,gamepad1.left_trigger > 0,false);
            }



            if(driver1.isXPressed()){
                niggantroller.toShoot();
            }

            if(driver1.isRightBumperPressed()){
                niggantroller.intakeEpt(1);
            }
            if(driver1.isLeftBumperPressed()){
                niggantroller.intakeEpt(-1);
            }
            if(driver1.isDpadUpPressed()){
                niggantroller.intakeEpt(0);
            }
            if(driver1.isRightTriggerPressed(0.2)){
                niggantroller.shootBall();
            }


            if(driver1.isRightStickButtonPressed()){
                niggantroller.setDirectionPos(ShooterController.ServosPos.DIRECTION_UP.getPos());
                targetVelocityToCheck = asmConfig.motorVelocityClose;
                offset = asmConfig.motorOffsetClose;
                niggantroller.setShooterVelocity(targetVelocityToCheck);
            }else if(driver1.isLeftStickButtonPressed()){
                targetVelocityToCheck = asmConfig.motorVelocityLong;
                offset = asmConfig.motorOffsetLong;
                niggantroller.setShooterVelocity(targetVelocityToCheck);
                niggantroller.setDirectionPos(ShooterController.ServosPos.DIRECTION_UP.getPos());
            }

            if(driver1.isBackPressed()){
                baseController.resetHeading();
            }

            if(niggantroller.checkShooterVelocity(targetVelocityToCheck,offset)){
                gamepad1.rumble(0.1,0.1,50);
            }

//            actionsController.ravaPiet(gamepad1.right_bumper);
//
//            actionsController.ravaBluet(gamepad1.left_bumper);
//
//            actionsController.toUp(gamepad1.dpad_up);



            niggantroller.update(gamepad2.back);

            telemetry.addData("Status", "Running");
            niggantroller.showShooterTelemetry(telemetry);

            baseController.viewTelemetry(telemetry);
            telemetry.update();

        }
    }

}
