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
    public static int SETTLE_CYCLES = 5
            ;
    public static double ERROR_THRESHOLD_FOR_RETUNE = 50;
    public static int MAX_CONSECUTIVE_ERRORS = 3;


    private Map<Integer, Double> velocityProfiles = new HashMap<>();
    private Map<Integer, Double> baseVelocityProfiles = new HashMap<>();

    private Integer lastTargetVelocity = null;
    private double lastStableKF = kF;
    private boolean wasTuningComplete = false;

    private PIDFCoefficients pidfShooterCoeffs = new PIDFCoefficients(kP, kI, kD, kF);

    private double currentKF = kF;
    private Integer currentTargetVelocity = null;
    private int stableCycles = 0;
    private boolean isTuningComplete = false;
    private boolean isAutoTuningEnabled = true;

    private Servo servol = null;
    private Servo servor = null;
    private double directionPos = 0.7;

    private int consecutiveErrors = 0;

    private static Map<Integer, Double> staticVelocityProfiles = new HashMap<>();
    private static Map<Integer, Double> staticBaseProfiles = new HashMap<>();
    private static double staticLastKF = kF;
    private static Integer staticLastTargetVelocity = null;
    private static boolean staticWasTuningComplete = false;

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

        restoreProfiles();

        currentKF = lastStableKF;
        updatePIDFCoefficients();

        shooterMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        servol = hardwareMap.get(Servo.class, servoAngleLeftName);
        servor = hardwareMap.get(Servo.class, servoAngleRightName);
        servor.setDirection(Servo.Direction.REVERSE);

        servol.setPosition(pos);
        servor.setPosition(pos);

    }

    private void restoreProfiles() {
        velocityProfiles.putAll(staticVelocityProfiles);
        baseVelocityProfiles.putAll(staticBaseProfiles);
        lastStableKF = staticLastKF;
        lastTargetVelocity = staticLastTargetVelocity;
        wasTuningComplete = staticWasTuningComplete;

        currentKF = lastStableKF;
    }

    private void saveProfiles() {
        staticVelocityProfiles.clear();
        staticVelocityProfiles.putAll(velocityProfiles);

        staticBaseProfiles.clear();
        staticBaseProfiles.putAll(baseVelocityProfiles);

        staticLastKF = lastStableKF;
        staticLastTargetVelocity = lastTargetVelocity;
        staticWasTuningComplete = wasTuningComplete;
    }

    public void setShooterVelocity(double targetVelocity) {
        if (targetVelocity == 0) {
             if (currentTargetVelocity != null && isTuningComplete) {
                lastTargetVelocity = currentTargetVelocity;
                lastStableKF = currentKF;
                wasTuningComplete = true;
                saveProfiles();
            }

            shooterMotorLeft.setVelocity(0);
            shooterMotorRight.setVelocity(0);
            currentTargetVelocity = null;
            stableCycles = 0;
            isTuningComplete = false;
            consecutiveErrors = 0;
            return;
        }

        int targetVel = (int) targetVelocity;
        double targetVelAbs = Math.abs(targetVelocity);

        if (currentTargetVelocity == null || currentTargetVelocity != targetVel) {
            currentTargetVelocity = targetVel;
            stableCycles = 0;
            isTuningComplete = false;
            consecutiveErrors = 0;

            if (velocityProfiles.containsKey(targetVel)) {
                currentKF = velocityProfiles.get(targetVel);
                updatePIDFCoefficients();
                isTuningComplete = true;
                lastStableKF = currentKF;
            } else if (lastTargetVelocity != null && wasTuningComplete && lastTargetVelocity.equals(targetVel)) {
                currentKF = lastStableKF;
                updatePIDFCoefficients();
                isTuningComplete = true;
            } else if (baseVelocityProfiles.containsKey(targetVel)) {
                currentKF = baseVelocityProfiles.get(targetVel);
                updatePIDFCoefficients();
            } else {
                currentKF = lastStableKF;
                updatePIDFCoefficients();
            }
        }

        shooterMotorLeft.setVelocity(targetVelocity);
        shooterMotorRight.setVelocity(targetVelocity);

        double currentVelocity = getAverageVelocity();
        double velocityError = targetVelAbs - currentVelocity;
        double absError = Math.abs(velocityError);

        if (isTuningComplete && absError > ERROR_THRESHOLD_FOR_RETUNE) {
            consecutiveErrors++;
            if (consecutiveErrors >= MAX_CONSECUTIVE_ERRORS) {
                isTuningComplete = false;
                stableCycles = 0;
                consecutiveErrors = 0;
                currentKF = lastStableKF;
                updatePIDFCoefficients();
            }
        } else if (absError <= VELOCITY_TOLERANCE) {
            consecutiveErrors = 0;
        }

        if (isAutoTuningEnabled && !isTuningComplete) {
            autoTuneKF(targetVelAbs, velocityError);
        }
    }

    private void autoTuneKF(double targetVelocity, double velocityError) {
        double absError = Math.abs(velocityError);

        if (absError <= VELOCITY_TOLERANCE) {
            stableCycles++;
            if (stableCycles >= SETTLE_CYCLES) {
                velocityProfiles.put(currentTargetVelocity, currentKF);
                lastStableKF = currentKF;
                lastTargetVelocity = currentTargetVelocity;
                wasTuningComplete = true;
                isTuningComplete = true;

                if (!baseVelocityProfiles.containsKey(currentTargetVelocity)) {
                    baseVelocityProfiles.put(currentTargetVelocity, currentKF);
                }

                saveProfiles();
            }
        } else {
            stableCycles = 0;

            double adjustment = AUTO_TUNE_RATE * (velocityError / targetVelocity);
            currentKF += adjustment;

            currentKF = Math.max(5, Math.min(35, currentKF));

            updatePIDFCoefficients();
        }
    }


    public void useSavedProfile(double targetVelocity) {
        int targetVel = (int) targetVelocity;
        if (velocityProfiles.containsKey(targetVel)) {
            currentKF = velocityProfiles.get(targetVel);
            updatePIDFCoefficients();
            isTuningComplete = true;
            lastStableKF = currentKF;
            lastTargetVelocity = targetVel;
            wasTuningComplete = true;
            currentTargetVelocity = targetVel;
            saveProfiles();
        }
    }

    public void saveAsBaseProfile() {
        if (currentTargetVelocity != null && isTuningComplete) {
            baseVelocityProfiles.put(currentTargetVelocity, currentKF);
            lastStableKF = currentKF;
            saveProfiles();
        }
    }

    public void resetToBaseProfile() {
        if (currentTargetVelocity != null && baseVelocityProfiles.containsKey(currentTargetVelocity)) {
            currentKF = baseVelocityProfiles.get(currentTargetVelocity);
            updatePIDFCoefficients();
            isTuningComplete = false;
            stableCycles = 0;
        }
    }

    public void setCalibrated(boolean isCalibrated){
        isTuningComplete = isCalibrated;
        if (isCalibrated && currentTargetVelocity != null) {
            velocityProfiles.put(currentTargetVelocity, currentKF);
            lastStableKF = currentKF;
            lastTargetVelocity = currentTargetVelocity;
            wasTuningComplete = true;
            saveProfiles();
        }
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
        if (currentTargetVelocity == null) return false;
        double targetVelAbs = Math.abs(currentTargetVelocity);
        return isTuningComplete && checkVelocity(targetVelAbs, VELOCITY_TOLERANCE);
    }

    public boolean checkVelocity(double targetVelocity, double offset) {
        if (currentTargetVelocity == null) return false;

        double currentVelocity = getAverageVelocity();
        double targetVelAbs = Math.abs(targetVelocity);
        return Math.abs(currentVelocity - targetVelAbs) <= Math.abs(offset);
    }

    public void setAutoTuningEnabled(boolean enabled) {
        this.isAutoTuningEnabled = enabled;
    }

    public void resetProfiles() {
        velocityProfiles.clear();
        currentKF = lastStableKF;
        updatePIDFCoefficients();
        saveProfiles();
    }

    public void resetAllProfiles() {
        velocityProfiles.clear();
        baseVelocityProfiles.clear();
        lastStableKF = kF;
        currentKF = lastStableKF;
        updatePIDFCoefficients();
        saveProfiles();
    }

    public int getProfileCount() {
        return velocityProfiles.size();
    }

    public int getBaseProfileCount() {
        return baseVelocityProfiles.size();
    }

    public double getCurrentKF() {
        return currentKF;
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
        double targetVelAbs = Math.abs(targetVelocity);
        double error = targetVelAbs - currentVel;

        telemetry.addLine("============Shooter Controller============");
        telemetry.addData("L Velocity", "%.1f", shooterMotorLeft.getVelocity());
        telemetry.addData("R Velocity", "%.1f", shooterMotorRight.getVelocity());
        telemetry.addData("Avg Velocity", "%.1f", currentVel);
        telemetry.addData("Target Velocity", "%.1f", targetVelAbs);
        telemetry.addData("Error", "%.1f", error);
        telemetry.addData("Current KF", "%.3f", currentKF);
        telemetry.addData("Last Stable KF", "%.3f", lastStableKF);
        telemetry.addData("Last Target", lastTargetVelocity != null ? lastTargetVelocity : "None");
        telemetry.addData("Was Tuned", wasTuningComplete ? "YES" : "NO");
        telemetry.addData("Auto Tuning", isAutoTuningEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Tuning Complete", isTuningComplete ? "YES" : "NO");
        telemetry.addData("Ready to Shoot", isReadyToShoot() ? "YES" : "NO");
        telemetry.addData("Consecutive Errors", consecutiveErrors);
        telemetry.addData("Saved Profiles", velocityProfiles.size());
        telemetry.addData("Base Profiles", baseVelocityProfiles.size());
        telemetry.addData("Stable Cycles", stableCycles + "/" + SETTLE_CYCLES);

        if (!velocityProfiles.isEmpty()) {
            telemetry.addLine("--- Current Profiles ---");
            for (Map.Entry<Integer, Double> entry : velocityProfiles.entrySet()) {
                String marker = entry.getKey().equals(currentTargetVelocity) ? " *" : "";
                telemetry.addData(entry.getKey() + " RPM" + marker, "KF: %.3f", entry.getValue());
            }
        }
    }
}