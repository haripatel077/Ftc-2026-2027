package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/*
 * CAMERA TEST ONLY - no motors move.
 * Point the Logitech webcam at the AprilTags and watch the Driver Station.
 */
@TeleOp(name = "Camera Test", group = "Test")
public class CameraTest extends LinearOpMode {

    AprilTagProcessor aprilTag;
    VisionPortal visionPortal;

    @Override
    public void runOpMode() {

        aprilTag = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTag)
                .build();



        // Works in INIT too, so you can test without pressing START
        while (opModeInInit() || opModeIsActive()) {
            List<AprilTagDetection> detections = aprilTag.getDetections();

            telemetry.addData("Camera", visionPortal.getCameraState());
            telemetry.addData("Tags seen", detections.size());

            for (AprilTagDetection tag : detections) {
                if (tag.ftcPose != null) {
                    telemetry.addData("Tag", "Range %.1f in  Bearing %.1f deg  Yaw %.1f deg",
                            tag.ftcPose.range, tag.ftcPose.bearing, tag.ftcPose.yaw);
                } else {
                    telemetry.addLine("Tag seen (no distance info)");
                }
            }

            telemetry.addLine("Tip: open Camera Stream on the Driver Station to see the picture");
            telemetry.update();
            sleep(50);
        }

        visionPortal.close();
    }
}