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

/*
 * This file includes a teleop (driver-controlled) file for the goBILDA® StarterBot with Mecanum
 * Wheels for the 2026-2027 FIRST® Tech Challenge. On top of a mecanum wheel drivetrain, it uses
 * one motor driving an intake roller, two servos which pull elements out of corners, and a high-speed
 * launcher motor.
 *
 * Likely the most niche concept we'll use in this example is closed-loop motor velocity control.
 * This control method reads the current speed as reported by the motor's encoder and applies a varying
 * amount of power to reach, and then hold a target velocity. The FTC SDK calls this control method
 * "RUN_USING_ENCODER". This contrasts to the default "RUN_WITHOUT_ENCODER" where you control the power
 * applied to the motor directly.
 * Since the dynamics of a launcher wheel system varies greatly from those of most other FTC mechanisms,
 * we will also need to adjust the "PIDF" coefficients with some that are a better fit for our application.
 */

@TeleOp(name = "Main Code", group = "StarterBot")
//@Disabled
public class sampleCode extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private DcMotorEx windmill = null;   // windmill motor - runs at a set RPM using its encoder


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

    /*
     * WINDMILL SPEED (RPM)
     * The windmill now holds a set speed using its encoder, like the launcher does.
     * Its encoder cable MUST be plugged into the encoder port right next to its motor port
     * (Control Hub port 3).
     *
     * WINDMILL_TICKS_PER_REV must match your motor. Look at the label on the motor:
     *   goBILDA 6000 RPM (1:1)      ->   28.0
     *   goBILDA 1150 RPM (5.2:1)    ->  145.1
     *   goBILDA 435 RPM  (13.7:1)   ->  384.5
     *   goBILDA 312 RPM  (19.2:1)   ->  537.7
     *   goBILDA 223 RPM  (26.9:1)   ->  751.8
     *   goBILDA 117 RPM  (50.9:1)   -> 1425.1
     * Don't ask for more RPM than the motor's max (the number on the label).
     */
    public final double WINDMILL_TICKS_PER_REV = 384.5;  // goBILDA 435 RPM motor (13.7:1)
    public final double WINDMILL_FEED_RPM = 400;          // A button - raise for faster feeding
    public final double WINDMILL_REVERSE_RPM = -400;      // B button - clears a stuck ball

    // Intake speed while the shoot button (R2) is held. Same direction as L2.
    // Lower it (for example 0.6) if balls get pushed in too fast.
    public final double INTAKE_WHILE_SHOOTING_POWER = 1.0;

    // Flower intake (right intake wheel) speed. Triangle (Y) = up, Square (X) = down (gamepad 2).
    // Use -1.0 if up and down are swapped.
    public final double FLOWER_INTAKE_POWER = 1.0;

    // How long the launcher must stay at full speed before the windmill is allowed to spin
    public final double LAUNCHER_SPINUP_DELAY = 0.2;   // seconds

    // Counts how long the launcher has been at full speed
    ElapsedTime atSpeedTimer = new ElapsedTime();

    // True when the launcher is ready to shoot. Shown on telemetry.
    boolean launcherReady = false;

    // True when the drive is flipped (the back of the robot acts as the front).
    // X (Square on PlayStation) turns it on, Y (Triangle) turns it back to normal.
    boolean driveInverted = false;


    /*
     * These four variables store the power we need to apply to the motors. In other cases, we may
     * choose to declare these variables inside the mecanumDrive() function, instead we declare them
     * here so that we can access them in our main loop for telemetry.
     */
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.
    double intakePower;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");       // must match the motor name in the Driver Hub config
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmill = hardwareMap.get(DcMotorEx.class, "windmill");   // must match the motor name in the Driver Hub config
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        windmill.setZeroPowerBehavior(BRAKE);   // stop right away so no extra ball slips through

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        /*
         * set Feeders to an initial value to initialize the servo controller
         */
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);

        /*
         * Much like our drivetrain motors, we set the right intake servo to reverse so that both
         * servos work to pull elements into the intake.
         */
        leftIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmill.setDirection(DcMotor.Direction.FORWARD);   // change to REVERSE if A spins it the wrong way
        windmill.setMode(DcMotor.RunMode.RUN_USING_ENCODER);   // speed control using the encoder
        windmill.setPower(0);

        intake.setDirection(DcMotor.Direction.REVERSE);      // change to REVERSE if L2 spins it the wrong way
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        /*
         * Here we call a function called mecanumDrive. The mecanumDrive function takes the input from
         * the joysticks, and applies power to the drive motors to move the robot as requested
         * by the driver. Moving the left joystick forwards/back moves all motors forwards/back,
         * moving the right joystick left/right rotates the robot clockwise or counterclockwise,
         * and moving the left joystick left moves the motors in the right way to create a sideways
         * "strafe" movement. Combinations of these inputs can be used to create more complex maneuvers.
         * Note, moving the joystick forward on most gamepads results in a negative signal, so
         * we invert it before passing it to the function.
         */
        // X (Square) = flip the drive, Y (Triangle) = back to normal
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

        /*
         * Set the intake power variable to equal the right trigger, minus the left trigger.
         * Each trigger outputs a signal from 0-1, with 0 as fully released, and 1 fully depressed.
         * This gives us proportional control of the intake speed. The speed increases as we pull
         * the right trigger further. It's occasionally helpful to be able to reverse the intake,
         * so we also factor in the left trigger. If the left trigger is fully depressed,
         * the intakePower variable will be -1. If the right trigger is fully depressed, the variable
         * will be 1. If the driver pulls both triggers, the intake will remain off.
         * We use this technique (creating a variable, and setting it to our control inputs) to
         * allow us to avoid setting the same motors/servos power more than once per loop. That can
         * create erratic behavior.
         */
        intakePower = gamepad2.left_trigger - (gamepad2.left_bumper ? 1 : 0);   // L2 = intake in, L1 = intake reverse

        launch();

        // While the shoot button (R2) is held, also run the intake inward,
        // the same direction as L2. Holding L1 (reverse) still wins, so you can clear a jam.
        boolean shooting = gamepad2.right_trigger > 0.1;
        if (shooting && !gamepad2.left_bumper) {
            intakePower = INTAKE_WHILE_SHOOTING_POWER;
        }

        // Keep intake power between -1 and 1 (launch() can push it to 1.5)
        intakePower = Range.clip(intakePower, -1, 1);

        /*
         * Here we set our intake motor and servos to their intake power. The order of operations
         * here is important though. The gamepad triggers define the starting point for the intake
         * power variable in each loop of our code, but inside our launch function we also sometimes
         * change the intake power. So we need to give our launch function a chance to modify the
         * variable before we write it to our motor and servos.
         */

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);

        // Flower intake (right intake wheel), gamepad 2:
        // hold TRIANGLE (Y) to spin it up, hold SQUARE (X) to spin it down.
        if (gamepad2.y) {
            rightIntakeServo.setPower(FLOWER_INTAKE_POWER);
        } else if (gamepad2.x) {
            rightIntakeServo.setPower(-FLOWER_INTAKE_POWER);
        } else {
            rightIntakeServo.setPower(0);
        }

        /*
         * Show motor powers on the Driver Station via telemetry.
         */
        telemetry.addData("Drive", driveInverted ? "INVERTED (X)" : "Normal (Y)");
        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Launcher target", LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("Launcher velocity", "%.0f", launcher.getVelocity());
        telemetry.addData("Launcher READY", launcherReady);
        telemetry.addData("Windmill RPM", "%.0f", windmill.getVelocity() * 60.0 / WINDMILL_TICKS_PER_REV);
        telemetry.addData("Intake power", intakePower);
        telemetry.addData("Flower intake", gamepad2.y ? "UP (Triangle)" : (gamepad2.x ? "DOWN (Square)" : "off"));
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        launcher.setPower(0);
        windmill.setPower(0);
        intake.setPower(0);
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

        /*
         * Send calculated power to wheels
         */
        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    void launch() {
        /*
         * Calling gamepad1.right_bumper returns a boolean which will be true if the bumper is
         * held down, and false if it is not. Notably, this will continue to be true for every
         * cycle of our code that the driver holds down that bumper.
         * The first step of our launch() function is checking to see if the user is currently
         * holding down the right gamepad. If they are, then we want to start spinning up the launcher.
         * Otherwise, we start spinning the launcher down.
         */
        boolean launcherOn = gamepad2.right_trigger > 0.1;   // R2 = shooter

        if (launcherOn) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            launcher.setPower(0);   // cut power and coast down
        }

        /*
         * CLOSED LOOP: read the launcher's real speed from the encoder. The windmill is
         * only allowed to spin after the launcher has stayed at full speed for
         * LAUNCHER_SPINUP_DELAY (0.2 s). If a shot slows the wheel below the minimum,
         * the timer restarts, so the windmill pauses until the wheel is back at full
         * speed for another 0.2 s.
         */
        double launcherVelocity = launcher.getVelocity();
        boolean atSpeed = launcherOn && launcherVelocity >= LAUNCHER_MIN_VELOCITY;

        if (!atSpeed) {
            atSpeedTimer.reset();   // not at speed yet: keep the 0.2 s countdown at zero
        }

        launcherReady = atSpeed && atSpeedTimer.seconds() >= LAUNCHER_SPINUP_DELAY;

        /*
         * Windmill motor has its own buttons (gamepad 2):
         * Hold A (Cross) to spin it forward at WINDMILL_FEED_RPM - no waiting for the launcher.
         * Hold B (Circle) to spin it backward at WINDMILL_REVERSE_RPM (helps clear a stuck ball).
         */
        if (gamepad2.a) {
            windmill.setVelocity(rpmToTicksPerSecond(WINDMILL_FEED_RPM));
        } else if (gamepad2.b) {
            windmill.setVelocity(rpmToTicksPerSecond(WINDMILL_REVERSE_RPM));
        } else {
            windmill.setPower(0);
        }
    }

    // Converts RPM into encoder ticks per second, which is what setVelocity() wants
    double rpmToTicksPerSecond(double rpm) {
        return rpm * WINDMILL_TICKS_PER_REV / 60.0;
    }
}