package org.firstinspires.ftc.teamcode.Controllers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.HashMap;
import java.util.Map;

@Config
public class ShooterControllerAutoTune {
    private DcMotorEx shooterMotorLeft = null;
    private DcMotorEx shooterMotorRight = null;

    public static double kP = 17;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 18.5;

    public static double AUTO_TUNE_RATE = 1;
    public static double VELOCITY_TOLERANCE = 25;
    public static int SETTLE_CYCLES = 10;

    private PIDFCoefficients pidfShooterCoeffs = new PIDFCoefficients(kP, kI, kD, kF);

    private Map<Integer, Double> velocityProfiles = new HashMap<>();
    private double currentKF = kF;
    private Integer currentTargetVelocity = null;
    private int stableCycles = 0;
    private boolean isTuningComplete = false;
    private boolean isAutoTuningEnabled = false;


    private Servo servol = null;
    private Servo servor = null;
    private double directionPos = 0.7;

    private double lastError = 0;
    private double integral = 0;
    public static double FEEDFORWARD_GAIN = 0.02;
    public static double FEEDBACK_GAIN = 0.01;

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

        shooterMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        servol = hardwareMap.get(Servo.class, servoAngleLeftName);
        servor = hardwareMap.get(Servo.class, servoAngleRightName);
        servor.setDirection(Servo.Direction.REVERSE);

        servol.setPosition(pos);
        servor.setPosition(pos);

        currentKF = kF;
    }



    public void setShooterVelocity(double targetVelocity) {
        if (targetVelocity == 0) {
            shooterMotorLeft.setVelocity(0);
            shooterMotorRight.setVelocity(0);
            currentTargetVelocity = null;
            stableCycles = 0;
            isTuningComplete = false;
            return;
        }

        int targetVel = (int) targetVelocity;

        if (currentTargetVelocity == null || currentTargetVelocity != targetVel) {
            currentTargetVelocity = targetVel;
            stableCycles = 0;
            isTuningComplete = false;

            if (velocityProfiles.containsKey(targetVel)) {
                currentKF = velocityProfiles.get(targetVel);
                updatePIDFCoefficients();
//                isTuningComplete = true;
            }
        }

        shooterMotorLeft.setVelocity(targetVelocity);
        shooterMotorRight.setVelocity(targetVelocity);

        if (isAutoTuningEnabled && !isTuningComplete) {
            autoTuneKF(targetVelocity);
        }
    }



    private void applyFeedforwardFeedback(double targetVelocity) {
        double currentVelocity = getAverageVelocity();
        double error = targetVelocity - currentVelocity;

        double feedforward = FEEDFORWARD_GAIN * targetVelocity;

        integral += error * 0.01;
        double derivative = (error - lastError) / 0.01;
        double feedback = FEEDBACK_GAIN * (error + integral + derivative);

        double correction = feedforward + feedback;

        double leftPower = shooterMotorLeft.getPower() + correction * 0.001;
        double rightPower = shooterMotorRight.getPower() + correction * 0.001;

        leftPower = Math.max(-1, Math.min(1, leftPower));
        rightPower = Math.max(-1, Math.min(1, rightPower));

        shooterMotorLeft.setPower(leftPower);
        shooterMotorRight.setPower(rightPower);

        lastError = error;
    }


    private void autoTuneKF(double targetVelocity) {
        double currentVelocity = getAverageVelocity();
        double velocityError = targetVelocity - currentVelocity;

        if (Math.abs(velocityError) <= VELOCITY_TOLERANCE) {
            stableCycles++;
            if (stableCycles >= SETTLE_CYCLES) {
                velocityProfiles.put(currentTargetVelocity, currentKF);
//                isTuningComplete = true;
            }
        } else {
            stableCycles = 0;

            double adjustment = AUTO_TUNE_RATE * (velocityError / Math.abs(targetVelocity));
            currentKF += adjustment;

            currentKF = Math.max(5, Math.min(30, currentKF));

            updatePIDFCoefficients();
        }
    }


    public void calibrateForVelocity(double targetVelocity) {
        int targetVel = (int) targetVelocity;
        currentTargetVelocity = targetVel;
        stableCycles = 0;
        isTuningComplete = false;
        velocityProfiles.remove(targetVel);

        setShooterVelocity(targetVelocity);
    }


    public void setShooterVelocityQuick(double targetVelocity) {
        int targetVel = (int) targetVelocity;

        if (velocityProfiles.containsKey(targetVel)) {
            currentKF = velocityProfiles.get(targetVel);
            updatePIDFCoefficients();
//            isTuningComplete = true;
        }

        shooterMotorLeft.setVelocity(targetVelocity);
        shooterMotorRight.setVelocity(targetVelocity);
    }


    private double getAverageVelocity() {
        return (Math.abs(shooterMotorLeft.getVelocity()) + Math.abs(shooterMotorRight.getVelocity())) / 2.0;
    }

    private void updatePIDFCoefficients() {
        PIDFCoefficients newCoeffs = new PIDFCoefficients(kP, kI, kD, (float) currentKF);
        shooterMotorLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, newCoeffs);
        shooterMotorRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, newCoeffs);
    }


    public boolean isReadyToShoot() {
        return isTuningComplete && checkVelocity(currentTargetVelocity, VELOCITY_TOLERANCE);
    }

    public boolean checkVelocity(double targetVelocity, double offset) {

        if (currentTargetVelocity == null) return false;

        double currentVelocity = getAverageVelocity();
        return Math.abs(currentVelocity - targetVelocity) <= offset;
    }

    public void setAutoTuningEnabled(boolean enabled) {
        this.isAutoTuningEnabled = enabled;
    }

    public void resetProfiles() {
        velocityProfiles.clear();
        currentKF = kF;
        updatePIDFCoefficients();
    }

    public int getProfileCount() {
        return velocityProfiles.size();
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
        double currentVel = getAverageVelocity();
        double error = targetVelocity - currentVel;

        telemetry.addLine("=== Shooter Controller ===");
        telemetry.addData("L Velocity", "%.1f", shooterMotorLeft.getVelocity());
        telemetry.addData("R Velocity", "%.1f", shooterMotorRight.getVelocity());
        telemetry.addData("Avg Velocity", "%.1f", currentVel);
        telemetry.addData("Target Velocity", "%.1f", targetVelocity);
        telemetry.addData("Error", "%.1f", error);
        telemetry.addData("Current KF", "%.3f", currentKF);
        telemetry.addData("Tuning Complete", isTuningComplete ? "YES" : "NO");
        telemetry.addData("Ready to Shoot", isReadyToShoot() ? "YES" : "NO");
        telemetry.addData("Saved Profiles", velocityProfiles.size());
        telemetry.addData("Stable Cycles", stableCycles + "/" + SETTLE_CYCLES);

        if (!velocityProfiles.isEmpty()) {
            telemetry.addLine("--- Saved Profiles ---");
            for (Map.Entry<Integer, Double> entry : velocityProfiles.entrySet()) {
                telemetry.addData(entry.getKey() + " RPM", "KF: %.3f", entry.getValue());
            }
        }
    }
}