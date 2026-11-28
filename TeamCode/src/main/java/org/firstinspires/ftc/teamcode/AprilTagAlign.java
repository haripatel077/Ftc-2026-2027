package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/*
 * Drive normally with gamepad 1 (same sticks as MainCode).
 * HOLD LEFT BUMPER: the robot lines itself up with the AprilTag it sees:
 *   - turns until the tag is straight ahead
 *   - strafes until it is square (face-on) to the tag
 *   - drives forward/back until it is DESIRED_DISTANCE away
 */
@TeleOp(name = "AprilTag Align", group = "Test")
public class AprilTagAlign extends LinearOpMode {

    // How far from the tag you want to stop (inches) - set this to your best shooting distance
    final double DESIRED_DISTANCE = 24.0;

    // How strongly the robot reacts to each error (raise = faster, lower = smoother)
    final double SPEED_GAIN  = 0.02;   // forward/back power per inch of range error
    final double STRAFE_GAIN = 0.015;  // strafe power per degree of yaw error
    final double TURN_GAIN   = 0.01;   // turn power per degree of bearing error

    // Speed limits while aligning
    final double MAX_AUTO_SPEED  = 0.5;
    final double MAX_AUTO_STRAFE = 0.5;
    final double MAX_AUTO_TURN   = 0.3;

    DcMotor leftFrontDrive;
    DcMotor rightFrontDrive;
    DcMotor leftBackDrive;
    DcMotor rightBackDrive;

    AprilTagProcessor aprilTag;
    VisionPortal visionPortal;

    @Override
    public void runOpMode() {

        // ===== DRIVE (same names and directions as MainCode) =====
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        // ===== CAMERA (same as Camera Test) =====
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

        while (opModeInInit()) {
            telemetry.addData("Camera", visionPortal.getCameraState());
            telemetry.addLine("Press START, then HOLD LEFT BUMPER to align");
            telemetry.update();
        }

        waitForStart();

        while (opModeIsActive()) {

            // ----- Find a tag we can measure -----
            AprilTagDetection target = null;
            List<AprilTagDetection> detections = aprilTag.getDetections();
            for (AprilTagDetection tag : detections) {
                if (tag.ftcPose != null) {
                    target = tag;
                    break;   // use the first one we find
                }
            }

            double forward, strafe, rotate;

            if (gamepad1.left_bumper && target != null) {
                // ----- AUTO ALIGN -----
                double rangeError   = target.ftcPose.range - DESIRED_DISTANCE; // + = too far away
                double bearingError = target.ftcPose.bearing;                  // + = tag is to the LEFT
                double yawError     = target.ftcPose.yaw;                      // + = robot is angled off the tag

                forward = Range.clip(rangeError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
                strafe  = Range.clip(yawError * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);
                rotate  = Range.clip(-bearingError * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);

                telemetry.addLine("AUTO ALIGNING");
                telemetry.addData("Range error (in)", "%.1f", rangeError);
                telemetry.addData("Bearing error (deg)", "%.1f", bearingError);
                telemetry.addData("Yaw error (deg)", "%.1f", yawError);
            } else {
                // ----- NORMAL DRIVING -----
                forward = -gamepad1.left_stick_y;
                strafe  = gamepad1.left_stick_x;
                rotate  = gamepad1.right_stick_x;

                telemetry.addLine("Manual drive (hold LEFT BUMPER to align)");
            }

            mecanumDrive(forward, strafe, rotate);

            telemetry.addData("Tag found", target != null);
            if (target != null) {
                telemetry.addData("Range (in)", "%.1f", target.ftcPose.range);
            }
            telemetry.update();
        }

        visionPortal.close();
    }

    // Same math as MainCode: forward, strafe right, rotate right (clockwise)
    void mecanumDrive(double forward, double strafe, double rotate) {
        double leftFrontPower = forward + strafe + rotate;
        double rightFrontPower = forward - strafe - rotate;
        double leftBackPower = forward - strafe + rotate;
        double rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }
}