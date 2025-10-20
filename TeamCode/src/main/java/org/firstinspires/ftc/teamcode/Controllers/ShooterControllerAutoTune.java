package org.firstinspires.ftc.teamcode.Controllers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
public class ShooterControllerAutoTune {
    private DcMotorEx shooterMotorLeft = null;
    private DcMotorEx shooterMotorRight = null;

    public static double kP = 17;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 18.5;

//    private double close

    public static double AUTO_TUNE_RATE = 0.01;
    public static double VELOCITY_TOLERANCE = 50;

    private PIDFCoefficients pidfShooterCoeffs = new PIDFCoefficients(kP, kI, kD, kF);
    private double currentKF = kF;

    private Servo servol = null;
    private Servo servor = null;

    public static double shooter_up = 1;
    public static double shooter_down = 0;

    private double directionPos = 0.7;

    private double lastVelocityLeft = 0;
    private double lastVelocityRight = 0;
    private boolean isAutoTuningEnabled = false;

    public static enum ServosPos {
        DIRECTION_DOWN(0.8),
        DIRECTION_UP(0.4);

        private final double position;
        ServosPos(double pos) {this.position = pos;}

        public double getPos() {return position;}
    }

    public void initialize(HardwareMap hardwareMap, String shooterMotorLeftName, String shooterMotorRightName,
                           String servoAngleLeftName, String servoAngleRightName, double pos) {
        shooterMotorLeft = hardwareMap.get(DcMotorEx.class, shooterMotorLeftName);
        shooterMotorRight = hardwareMap.get(DcMotorEx.class, shooterMotorRightName);

        shooterMotorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooterMotorLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotorRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterMotorLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfShooterCoeffs);
        shooterMotorRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfShooterCoeffs);

        shooterMotorLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        servol = hardwareMap.get(Servo.class, servoAngleLeftName);
        servor = hardwareMap.get(Servo.class, servoAngleRightName);
        servor.setDirection(Servo.Direction.REVERSE);

        servol.setPosition(pos);
        servor.setPosition(pos);

        currentKF = kF;
    }

//    public void setShooterPower(double power) {
//        shooterMotorLeft.setVelocity(power);
//        shooterMotorRight.setVelocity(power);
//    }

    public void setShooterVelocity(double targetVelocity) {
        shooterMotorLeft.setVelocity(targetVelocity);
        shooterMotorRight.setVelocity(targetVelocity);
        if (isAutoTuningEnabled) {
            autoTuneKF(targetVelocity);
        }
    }

    private void autoTuneKF(double targetVelocity) {
        double currentVelocityLeft = shooterMotorLeft.getVelocity();
        double currentVelocityRight = shooterMotorRight.getVelocity();

        double avgVelocity = (currentVelocityLeft + currentVelocityRight) / 2.0;
        double velocityError = targetVelocity - avgVelocity;

        if (Math.abs(velocityError) > VELOCITY_TOLERANCE) {
            if (avgVelocity > targetVelocity) {
                currentKF -= AUTO_TUNE_RATE * Math.abs(velocityError) / targetVelocity;
            } else {
                currentKF += AUTO_TUNE_RATE * Math.abs(velocityError) / targetVelocity;
            }

            currentKF = Math.max(5, Math.min(30, currentKF));

            updatePIDFCoefficients();
        }

        lastVelocityLeft = currentVelocityLeft;
        lastVelocityRight = currentVelocityRight;
    }

    private void updatePIDFCoefficients() {
        PIDFCoefficients newCoeffs = new PIDFCoefficients(kP, kI, kD, (float)currentKF);
        shooterMotorLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, newCoeffs);
        shooterMotorRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, newCoeffs);
    }
    public void setAutoTuningEnabled(boolean enabled) {
        this.isAutoTuningEnabled = enabled;
    }
    public void resetAutoTuning() {
        currentKF = kF;
        updatePIDFCoefficients();
    }

    public void setDirectionPos(double setPos) {
        directionPos = setPos;
        powDirectionPos();
    }

    public void powDirectionPos() {
        servol.setPosition(directionPos);
        servor.setPosition(directionPos);
    }

    public void showTelemetry(Telemetry telemetry, double targetVelocity) {
        telemetry.addData("shooter L Velocity", shooterMotorLeft.getVelocity());
        telemetry.addData("shooter R Velocity", shooterMotorRight.getVelocity());
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Current KF", currentKF);
        telemetry.addData("Current PID F", shooterMotorLeft.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
        telemetry.addData("Auto Tuning", isAutoTuningEnabled ? "enabled" : "disabled");

        if (isAutoTuningEnabled) {
            double avgVelocity = (shooterMotorLeft.getVelocity() + shooterMotorRight.getVelocity()) / 2.0;
            double error = targetVelocity - avgVelocity;
            telemetry.addData("Velocity Error", error);
            telemetry.addData("Tuning Rate", AUTO_TUNE_RATE * Math.abs(error) / targetVelocity);
        }
    }

    public boolean checkVelocity(double targetVelocity, double offset) {
        double currentVelocityLeft = Math.abs(shooterMotorLeft.getVelocity());
        double currentVelocityRight = Math.abs(shooterMotorRight.getVelocity());
        double targetVel = Math.abs(targetVelocity);

        return currentVelocityLeft >= (targetVel - offset) &&
                currentVelocityRight >= (targetVel - offset);
    }


    public double getCurrentKF() {
        return currentKF;
    }

    public boolean isAutoTuningEnabled() {
        return isAutoTuningEnabled;
    }
}