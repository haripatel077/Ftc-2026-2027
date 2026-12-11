package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/*
 * PINPOINT CHECK
 * A simple test to see if the goBILDA Pinpoint and both odometry pods are working.
 * It does NOT use Pedro Pathing, and it does NOT move any motors.
 *
 * How to use:
 *   1. Select "Pinpoint Check" in the TeleOp list and press INIT.
 *      (Numbers already show during INIT, you don't even need to press START.)
 *   2. Push the robot by hand and watch the Driver Hub:
 *        - Push FORWARD     -> "X pod ticks" and "X (in)" should go UP
 *        - Push LEFT        -> "Y pod ticks" and "Y (in)" should go UP
 *        - Turn COUNTERCLOCKWISE (left) -> "Heading" should go UP
 *   3. Press A on gamepad 1 to reset everything to 0 (keep the robot still when you do).
 *
 * The device name must match the Driver Hub configuration: "pinpoint".
 */
@TeleOp(name = "Pinpoint Check", group = "Test")
public class PinpointCheck extends LinearOpMode {

    GoBildaPinpointDriver pinpoint;

    @Override
    public void runOpMode() {

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Same settings the Pedro Pinpoint tuner found for your robot
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,   // X (forward) pod
                GoBildaPinpointDriver.EncoderDirection.REVERSED);  // Y (strafe) pod

        // Start at 0,0 facing 0 degrees. Keep the robot still while this happens.
        pinpoint.resetPosAndIMU();

        // Show live numbers during INIT too
        while (opModeInInit()) {
            showPinpoint();
        }

        while (opModeIsActive()) {
            showPinpoint();
        }
    }

    void showPinpoint() {
        // Ask the Pinpoint for fresh data
        pinpoint.update();

        // Press A to zero everything (robot must be still)
        if (gamepad1.a) {
            pinpoint.resetPosAndIMU();
        }

        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();

        telemetry.addLine("=== PINPOINT CHECK ===");
        telemetry.addData("Status", status);
        telemetry.addData("What it means", explain(status));
        telemetry.addData("Pinpoint update rate (Hz)", "%.0f", pinpoint.getFrequency());
        telemetry.addLine();

        telemetry.addLine("--- Raw pod readings (do the pods spin?) ---");
        telemetry.addData("X pod ticks (forward pod)", pinpoint.getEncoderX());
        telemetry.addData("Y pod ticks (strafe pod)", pinpoint.getEncoderY());
        telemetry.addLine();

        telemetry.addLine("--- Robot position ---");
        telemetry.addData("X (in)  push FORWARD = up", "%.2f", pinpoint.getPosX(DistanceUnit.INCH));
        telemetry.addData("Y (in)  push LEFT = up", "%.2f", pinpoint.getPosY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)  turn LEFT = up", "%.1f", pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.addLine();

        telemetry.addLine("Press A (gamepad 1) to reset to 0");
        telemetry.update();
    }

    // Turns the Pinpoint status into plain English
    String explain(GoBildaPinpointDriver.DeviceStatus status) {
        switch (status) {
            case READY:                    return "Working! Push the robot to test the pods.";
            case CALIBRATING:              return "Calibrating... keep the robot still.";
            case NOT_READY:                return "Starting up... wait a second.";
            case FAULT_NO_PODS_DETECTED:   return "NO pods detected - check both pod cables.";
            case FAULT_X_POD_NOT_DETECTED: return "X pod not detected - check the cable in the X port.";
            case FAULT_Y_POD_NOT_DETECTED: return "Y pod not detected - check the cable in the Y port.";
            case FAULT_IMU_RUNAWAY:        return "IMU problem - keep the robot still and press A.";
            case FAULT_BAD_READ:           return "Bad read - check the I2C cable to the hub.";
            default:                       return "Unknown status.";
        }
    }
}