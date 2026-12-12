package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Red Shoot Position", group = "StarterBot")
public class RedShoot extends LinearOpMode {

    public final double DRIVE_POWER = 0.5;    // 0 to 1

    DcMotor leftFrontDrive;
    DcMotor rightFrontDrive;
    DcMotor leftBackDrive;
    DcMotor rightBackDrive;

    // Shooter settings (same as Main Code)
    public final int LAUNCHER_TARGET_VELOCITY = 1200;
    public final int LAUNCHER_MIN_VELOCITY = 1150;     // windmill only feeds at or above this
    public final double LAUNCHER_SPINUP_DELAY = 0.2;   // seconds at speed before feeding

    // Windmill and intake settings (same as Main Code)
    public final double WINDMILL_TICKS_PER_REV = 384.5;  // goBILDA 435 RPM motor
    public final double WINDMILL_FEED_RPM = 400;
    public final double INTAKE_WHILE_SHOOTING_POWER = 1.0;

    // Flower intake while shooting: 0 = off, 1.0 = up, -1.0 = down
    public final double FLOWER_POWER_WHILE_SHOOTING = 0;

    DcMotorEx launcher;
    DcMotorEx windmill;
    DcMotor intake;
    CRServo leftIntakeServo;
    CRServo rightIntakeServo;

    @Override
    public void runOpMode() {

        // Same names and directions as the Main Code TeleOp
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

        // Launcher
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        // Windmill (a motor, not a servo)
        windmill = hardwareMap.get(DcMotorEx.class, "windmill");
        windmill.setDirection(DcMotor.Direction.FORWARD);
        windmill.setZeroPowerBehavior(BRAKE);
        windmill.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        windmill.setPower(0);

        // Intake
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(BRAKE);
        intake.setPower(0);

        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        leftIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        shoot(9.49);
        backward(0.75);
        turnRight(0.75);
        forward(1);
        turnRight(0.68);   // last turn: was 0.75
        forward(1.65);      // was 1.5
        turnLeft(0.4);
        forward(0.55);        // was 1.5
    }

    void shoot(double seconds) {
        if (!opModeIsActive()) return;

        ElapsedTime shootTimer = new ElapsedTime();
        ElapsedTime atSpeedTimer = new ElapsedTime();

        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        // Intake runs the whole time we shoot, like holding R2 in TeleOp
        intake.setPower(INTAKE_WHILE_SHOOTING_POWER);
        leftIntakeServo.setPower(INTAKE_WHILE_SHOOTING_POWER);
        rightIntakeServo.setPower(FLOWER_POWER_WHILE_SHOOTING);

        while (opModeIsActive() && shootTimer.seconds() < seconds) {
            double launcherVelocity = launcher.getVelocity();
            boolean atSpeed = launcherVelocity >= LAUNCHER_MIN_VELOCITY;

            if (!atSpeed) {
                atSpeedTimer.reset();
            }

            boolean launcherReady = atSpeed && atSpeedTimer.seconds() >= LAUNCHER_SPINUP_DELAY;

            if (launcherReady) {
                windmill.setVelocity(WINDMILL_FEED_RPM * WINDMILL_TICKS_PER_REV / 60.0);
            } else {
                windmill.setPower(0);
            }

            telemetry.addData("Launcher velocity", "%.0f", launcherVelocity);
            telemetry.addData("Launcher READY", launcherReady);
            telemetry.update();
        }

        launcher.setPower(0);
        windmill.setPower(0);
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
    }

    // ===== MOVES =====
    void forward(double seconds)     { drive( DRIVE_POWER,  DRIVE_POWER,  DRIVE_POWER,  DRIVE_POWER, seconds); }
    void backward(double seconds)    { drive(-DRIVE_POWER, -DRIVE_POWER, -DRIVE_POWER, -DRIVE_POWER, seconds); }
    void strafeRight(double seconds) { drive( DRIVE_POWER, -DRIVE_POWER, -DRIVE_POWER,  DRIVE_POWER, seconds); }
    void strafeLeft(double seconds)  { drive(-DRIVE_POWER,  DRIVE_POWER,  DRIVE_POWER, -DRIVE_POWER, seconds); }
    void turnRight(double seconds)   { drive( DRIVE_POWER, -DRIVE_POWER,  DRIVE_POWER, -DRIVE_POWER, seconds); }
    void turnLeft(double seconds)    { drive(-DRIVE_POWER,  DRIVE_POWER, -DRIVE_POWER,  DRIVE_POWER, seconds); }

    // Sets all 4 wheels, waits, then stops.
    // Order: left front, right front, left back, right back
    void drive(double lf, double rf, double lb, double rb, double seconds) {
        if (!opModeIsActive()) return;   // stop right away if STOP was pressed

        leftFrontDrive.setPower(lf);
        rightFrontDrive.setPower(rf);
        leftBackDrive.setPower(lb);
        rightBackDrive.setPower(rb);

        sleep((long) (seconds * 1000));

        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);

        sleep(200);   // short pause so the robot settles before the next move
    }
}