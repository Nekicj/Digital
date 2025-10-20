    package org.firstinspires.ftc.teamcode.Controllers;

    import com.acmerobotics.dashboard.config.Config;
    import com.arcrobotics.ftclib.drivebase.MecanumDrive;
    import com.arcrobotics.ftclib.hardware.motors.Motor;
    import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
    import com.qualcomm.robotcore.hardware.DcMotor;
    import com.qualcomm.robotcore.hardware.DcMotorSimple;
    import com.qualcomm.robotcore.hardware.HardwareMap;
    import com.sun.source.tree.ModifiersTree;

    import org.firstinspires.ftc.robotcore.external.Telemetry;
    import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
    import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
    import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
    import org.firstinspires.ftc.teamcode.Utils.asmPIDFController;

    import java.lang.reflect.Array;

    @Config
    public class BaseControllerFtcLib {
        private double targetHeading = 0;



        Motor Lfront = null;
        Motor Rfront = null;
        Motor Rback = null;
        Motor Lback = null;

        GoBildaPinpointDriver pinpoint = null;

        private MecanumDrive mecanum = null;



        public void initialize(HardwareMap hardwareMap){



            Lfront = new Motor(hardwareMap,"lfd");
            Rfront = new Motor(hardwareMap,"rfd");
            Lback = new Motor(hardwareMap,"lbd");
            Rback = new Motor(hardwareMap,"rbd");

            Lfront.setInverted(true);
            Rfront.setInverted(false);
            Lback.setInverted(true);
            Rback.setInverted(false);

    //        Lfront.setRunMode(Motor.RunMode.VelocityControl);
    //        Rfront.setRunMode(Motor.RunMode.VelocityControl);
    //        Lback.setRunMode(Motor.RunMode.VelocityControl);
    //        Rback.setRunMode(Motor.RunMode.VelocityControl);
    //
    //        Lfront.setFeedforwardCoefficients(kS,kV,kA);
    //        Rfront.setFeedforwardCoefficients(kS,kV,kA);
    //        Lback.setFeedforwardCoefficients(LBackkS,LBackkV,LBackkA);
    //        Rback.setFeedforwardCoefficients(kS,kV,kA);
    //
    //        Lfront.setVeloCoefficients(KP, KI, KD);
    //        Rfront.setVeloCoefficients(KP, KI, KD);
    //        Lback.setVeloCoefficients(LBackKP, LBackKI, LBackKD);
    //        Rback.setVeloCoefficients(KP, KI, KD);

            Lfront.setRunMode(Motor.RunMode.VelocityControl);
            Rfront.setRunMode(Motor.RunMode.VelocityControl);
            Lback.setRunMode(Motor.RunMode.VelocityControl);
            Rback.setRunMode(Motor.RunMode.VelocityControl);

//            Lfront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//            Rfront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//            Lback.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//            Rback.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

            mecanum = new MecanumDrive(Lfront, Rfront,
                    Rback, Lback);

            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            pinpoint.initialize();
            pinpoint.resetDeviceConfigurationForOpMode();
            pinpoint.recalibrateIMU();
            pinpoint.resetPosAndIMU();
            pinpoint.setPosition(new Pose2D(DistanceUnit.CM,0,0,AngleUnit.RADIANS,0));
        }

        public void update(double leftX,double leftY,double rightX, double turnCoeff,boolean headingToTarget,boolean isRobotCentric){
            pinpoint.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);

            mecanum.driveFieldCentric(leftY,leftX,rightX,pinpoint.getHeading(AngleUnit.DEGREES));

        }



        public void driveFieldCentric(double strafeSpeed, double forwardSpeed,
                                      double turnSpeed, double gyroAngle,boolean headingLockEnabled) {

            strafeSpeed = clipRange(strafeSpeed);
            forwardSpeed = clipRange(forwardSpeed);
            turnSpeed = clipRange(turnSpeed);

            double rotatedStrafe = strafeSpeed * Math.cos(-gyroAngle) - forwardSpeed * Math.sin(-gyroAngle);
            double rotatedForward = strafeSpeed * Math.sin(-gyroAngle) + forwardSpeed * Math.cos(-gyroAngle);

            
            double theta = Math.atan2(rotatedForward, rotatedStrafe);
            double magnitude = Math.sqrt(rotatedStrafe * rotatedStrafe + rotatedForward * rotatedForward);

            double[] wheelSpeeds = new double[4];
            wheelSpeeds[0] = Math.sin(theta + Math.PI / 4);
            wheelSpeeds[1] = Math.sin(theta - Math.PI / 4);
            wheelSpeeds[2] = Math.sin(theta - Math.PI / 4);
            wheelSpeeds[3] = Math.sin(theta + Math.PI / 4);

            normalizeWithMagnitude(wheelSpeeds, magnitude);

            wheelSpeeds[0] += turnSpeed;
            wheelSpeeds[1] -= turnSpeed;
            wheelSpeeds[2] += turnSpeed;
            wheelSpeeds[3] -= turnSpeed;

            normalize(wheelSpeeds);

            driveWithMotorPowers(wheelSpeeds[0], wheelSpeeds[1], wheelSpeeds[2], wheelSpeeds[3]);
        }

        private double clipRange(double value) {
            return Math.max(-1.0, Math.min(1.0, value));
        }

        private void normalizeWithMagnitude(double[] wheelSpeeds, double magnitude) {
            double maxMagnitude = 0;
            for (double speed : wheelSpeeds) {
                maxMagnitude = Math.max(maxMagnitude, Math.abs(speed));
            }

            if (maxMagnitude > 0) {
                for (int i = 0; i < wheelSpeeds.length; i++) {
                    wheelSpeeds[i] = (wheelSpeeds[i] / maxMagnitude) * magnitude;
                }
            }
        }

        private void normalize(double[] wheelSpeeds) {
            double maxMagnitude = 0;
            for (double speed : wheelSpeeds) {
                maxMagnitude = Math.max(maxMagnitude, Math.abs(speed));
            }

            if (maxMagnitude > 1.0) {
                for (int i = 0; i < wheelSpeeds.length; i++) {
                    wheelSpeeds[i] /= maxMagnitude;
                }
            }
        }
        public void resetHeading(){
            pinpoint.setHeading(0,AngleUnit.RADIANS);
            pinpoint.recalibrateIMU();
            pinpoint.resetPosAndIMU();
            pinpoint.resetDeviceConfigurationForOpMode();
            pinpoint.setPosition(new Pose2D(DistanceUnit.CM,0,0,AngleUnit.RADIANS,0));

        }

        private void driveWithMotorPowers(double frontLeft, double frontRight,
                                          double backLeft, double backRight) {

        }

        public void viewTelemetry(Telemetry telemetry){
            telemetry.addLine("====================BASE=========================");
            telemetry.addData("Target Heading",targetHeading);
            telemetry.addData("Angle in radian",pinpoint.getHeading(AngleUnit.RADIANS));
            telemetry.addData("Angle in degrees",pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Debug",pinpoint.getConnectionInfo());
            telemetry.addData("X",pinpoint.getPosX(DistanceUnit.CM));
            telemetry.addData("Y",pinpoint.getPosY(DistanceUnit.CM));
        }
    }
