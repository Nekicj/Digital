package org.firstinspires.ftc.teamcode.OpModes.Switchers;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Controllers.BaseController;
import org.firstinspires.ftc.teamcode.Controllers.ShooterController;
@TeleOp(name = "Nigg",group = "Aaa")
public class ShooterTimer extends OpMode {

    @Override
    public void init(){
        initializationOneShoot(hardwareMap);


    }

    @Override
    public void loop(){
        forward = -gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;
        move(forward , strafe , rotate);


        intake();
        oneShoot();

    }


    private ElapsedTime shooterTime;
    private DcMotor rShooter;
    private DcMotor lShooter;
    private boolean isShoot;
    private DcMotor intake2;
    private DcMotor intake1;
    private DcMotor backRight;
    private DcMotor backLeft;
    private DcMotor frontRight;
    private DcMotor frontLeft;
    private double forward;
    private double strafe;
    private double rotate;


    public void initializationOneShoot(HardwareMap hw) {
        shooterTime = new ElapsedTime();

        backLeft = hw.get(DcMotor.class, "lbd");
        backRight = hw.get(DcMotor.class, "rbd");
        frontLeft = hw.get(DcMotor.class, "lfd");
        frontRight = hw.get(DcMotor.class, "rfd");

        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        rShooter = hw.get(DcMotor.class , "shooter_r");
        lShooter = hw.get(DcMotor.class, "shooter_l");

        intake2 = hw.get(DcMotor.class, "intake_2");
        intake1 = hw.get(DcMotor.class, "intake_1");

        isShoot = false;

        lShooter.setDirection(DcMotorSimple.Direction.REVERSE);


    }

    public void intake(){
        intake1.setPower(0);
        if (gamepad1.right_bumper){
            intake1.setPower(1);

        }
    }

    public void oneShoot(){


        if (gamepad1.a && !isShoot){

            isShoot = true;
            rShooter.setPower(0.3);
            lShooter.setPower(0.3);
            intake2.setPower(1);
            shooterTime.reset();
            if (shooterTime.milliseconds() >= 50){
                lShooter.setPower(0);
                intake2.setPower(0);
                rShooter.setPower(0);
                isShoot = false;
            }



        }



    }

    public void move (double forward, double strafe , double rotate) {
        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe + rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }


}
