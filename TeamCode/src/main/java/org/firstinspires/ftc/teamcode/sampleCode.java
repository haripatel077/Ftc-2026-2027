/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Main Code", group = "StarterBot")
public class sampleCode extends OpMode {

    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private DcMotorEx windmill = null;

    // Launcher speed in encoder ticks per second
    public final int LAUNCHER_TARGET_VELOCITY = 1200;
    public final int LAUNCHER_MIN_VELOCITY = 1150;

<<<<<<< HEAD
    /*
     * These two variables are used to control the velocity of the launcher motor.
     * They are both in encoder ticks per second. The motors we use in the FIRST Tech Challenge
     * have encoders with a resolution of 28 ticks per revolution. We can convert this to RPM
     * by dividing the value by 28, to get to revolutions per second, before
     *  multiplying by 60
     * to get revolutions per minute.
     * We pass the target velocity variable to our motor to set the goal. We use the min velocity
     * in the launch() function to only run the windmill motor when the launcher is spinning fast
     * enough to make a successful throw.
     */
    public final int LAUNCHER_TARGET_VELOCITY = 1400; //2678 RPM
    public final int LAUNCHER_MIN_VELOCITY = 1350;    //2571 RPM - windmill only feeds at or above this
=======
    // Windmill
    public final double WINDMILL_TICKS_PER_REV = 384.5;  // goBILDA 435 RPM motor
    public final double WINDMILL_FEED_RPM = 400;
    public final double WINDMILL_REVERSE_RPM = -400;
>>>>>>> 21d0d0db3d97b44adff8d0bb2ea3bbba5c9ba71c

    public final double INTAKE_WHILE_SHOOTING_POWER = 1.0;

    // Right intake wheel follows the intake. Use -1.0 if it spins the wrong way.
    public final double RIGHT_INTAKE_POWER = 1.0;

    public final double LAUNCHER_SPINUP_DELAY = 0.2;   // seconds

    ElapsedTime atSpeedTimer = new ElapsedTime();
    boolean launcherReady = false;
    boolean driveInverted = false;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    double intakePower;

    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmill = hardwareMap.get(DcMotorEx.class, "windmill");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        windmill.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        leftIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        windmill.setDirection(DcMotor.Direction.FORWARD);
        windmill.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        windmill.setPower(0);

        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        // Gamepad 1: X = flip the drive, Y = back to normal
        if (gamepad1.x) {
            driveInverted = true;
        } else if (gamepad1.y) {
            driveInverted = false;
        }

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        if (driveInverted) {
            forward = -forward;
            strafe = -strafe;
        }

        mecanumDrive(forward, strafe, rotate);

        // Gamepad 2: L2 = intake in, L1 = intake reverse
        intakePower = gamepad2.left_trigger - (gamepad2.left_bumper ? 1 : 0);

        launch();

        // R2 also runs the intake; L1 still wins so you can clear a jam
        boolean shooting = gamepad2.right_trigger > 0.1;
        if (shooting && !gamepad2.left_bumper) {
            intakePower = INTAKE_WHILE_SHOOTING_POWER;
        }

        intakePower = Range.clip(intakePower, -1, 1);

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower * RIGHT_INTAKE_POWER);

        telemetry.addData("Drive", driveInverted ? "INVERTED (X)" : "Normal (Y)");
        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Launcher target", LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("Launcher velocity", "%.0f", launcher.getVelocity());
        telemetry.addData("Launcher READY", launcherReady);
        telemetry.addData("Windmill RPM", "%.0f", windmill.getVelocity() * 60.0 / WINDMILL_TICKS_PER_REV);
        telemetry.addData("Intake power", intakePower);
    }

    @Override
    public void stop() {
        launcher.setPower(0);
        windmill.setPower(0);
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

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

    void launch() {
        boolean launcherOn = gamepad2.right_trigger > 0.1;   // R2 = shooter

        if (launcherOn) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            launcher.setPower(0);
        }

        double launcherVelocity = launcher.getVelocity();
        boolean atSpeed = launcherOn && launcherVelocity >= LAUNCHER_MIN_VELOCITY;

        if (!atSpeed) {
            atSpeedTimer.reset();
        }

        launcherReady = atSpeed && atSpeedTimer.seconds() >= LAUNCHER_SPINUP_DELAY;

        // A = windmill forward, B = windmill backward
        if (gamepad2.a) {
            windmill.setVelocity(rpmToTicksPerSecond(WINDMILL_FEED_RPM));
        } else if (gamepad2.b) {
            windmill.setVelocity(rpmToTicksPerSecond(WINDMILL_REVERSE_RPM));
        } else {
            windmill.setPower(0);
        }
    }

    double rpmToTicksPerSecond(double rpm) {
        return rpm * WINDMILL_TICKS_PER_REV / 60.0;
    }
}