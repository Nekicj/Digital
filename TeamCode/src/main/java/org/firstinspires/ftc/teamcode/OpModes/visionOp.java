package org.firstinspires.ftc.teamcode.OpModes;

import android.annotation.SuppressLint;
import android.graphics.Color;
import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.SortOrder;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.teamcode.Controllers.BaseController;
import org.firstinspires.ftc.teamcode.Utils.asmGamepadEx;
import org.firstinspires.ftc.teamcode.Utils.asmPIDController;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Scalar;

import java.util.List;


@TeleOp(name="Artifact blobber",group = "Kotak")
@Config
public class visionOp extends LinearOpMode {

    private FtcDashboard ftcDashboard;

    private BaseController baseController;

    private asmPIDController headingPIDController;

    private asmGamepadEx driver1;

    public static double kP = 0;
    public static double kI = 0;
    public static double kD = 0;

    private double headingTarget = 0;


    @SuppressLint("DefaultLocale")
    @Override
    public void runOpMode(){
        ftcDashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry,ftcDashboard.getTelemetry());
        baseController.initialize(hardwareMap,false);
        driver1 = new asmGamepadEx(gamepad1);

        headingPIDController = new asmPIDController(kP,kI,kD);

        ColorBlobLocatorProcessor purpleLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(new ColorRange(ColorSpace.YCrCb,
                        new Scalar( 32, 135, 135),
                        new Scalar(255, 155, 169)))     // PURPLEEEE
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.entireFrame())
                .setDrawContours(true)
                .setBoxFitColor(0)
                .setCircleFitColor(Color.rgb(255,255,0))
                .setBlurSize(5)

                .setDilateSize(15)
                .setErodeSize(15)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)

                .build();

        ColorBlobLocatorProcessor greenLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(new ColorRange(ColorSpace.YCrCb,
                        new Scalar( 32,  50, 118),
                        new Scalar(255, 105, 145)))    //GREEEN
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.entireFrame())
                .setDrawContours(true)
                .setBoxFitColor(0)
                .setCircleFitColor(Color.rgb(255, 255, 0))
                .setBlurSize(5)
                .setDilateSize(15)
                .setErodeSize(15)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)

                .build();

        VisionPortal visionPortal = new VisionPortal.Builder()
                .addProcessor(purpleLocator)
                .setCamera(hardwareMap.get(WebcamName.class,"Webcam 1"))
                .setCameraResolution(new Size(320,240))
                .setAutoStopLiveView(true)
                .enableLiveView(true)
                .build();

        ftcDashboard.startCameraStream(visionPortal,30);



        waitForStart();
        while(opModeIsActive()){
            List<ColorBlobLocatorProcessor.Blob> blobs = purpleLocator.getBlobs();

            ColorBlobLocatorProcessor.Util.filterByCriteria(
                    ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                    100, 20000, blobs);

            ColorBlobLocatorProcessor.Util.filterByCriteria(
                    ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY,
                    0.5, 1, blobs);

            ColorBlobLocatorProcessor.Util.sortByCriteria(
                    ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,  SortOrder.DESCENDING, blobs
            );
            if(!blobs.isEmpty()){

                if(driver1.isRightBumperPressed()){
                    setHeadingTarget(blobs.get(0).getCircle().getX());
                }

                telemetry.addData("Circularity", blobs.get(0).getCircularity());
                telemetry.addData("Radius", blobs.get(0).getCircle().getRadius());
                telemetry.addData("Center", "(" + blobs.get(0).getCircle().getX() + ", " + blobs.get(0).getCircle().getY() + ")");

            }
            if(headingTarget != 0){

                baseController.update(gamepad1.left_stick_x,-gamepad1.left_stick_y,gamepad1.right_stick_x,1,gamepad1.left_trigger > 0,false);

            }


            telemetry.update();
            driver1.update();
        }

    }

    public void setHeadingTarget(double targetHeading){
        headingTarget = targetHeading;
        headingPIDController.setTarget(headingTarget);
    }
}
