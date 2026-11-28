package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Blue Shoot Position", group = "StarterBot")
public class blueShoot extends LinearOpMode {

    public final double DRIVE_POWER = 0.5;    // 0 to 1

    DcMotor leftFrontDrive;
    DcMotor rightFrontDrive;
    DcMotor leftBackDrive;
    DcMotor rightBackDrive;

    // Shooter settings (same as Main Code)
    public final int LAUNCHER_TARGET_VELOCITY = 1200;
    public final int LAUNCHER_MIN_VELOCITY = 1165;     // windmill only feeds at or above this
    public final double LAUNCHER_SPINUP_DELAY = 0.2;   // seconds at speed before feeding
    public final double WINDMILL_FEED_POWER = 0.5;

    DcMotorEx launcher;
    CRServoImplEx windmillServo;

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

        // Shooter setup (same as Main Code)
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServoImplEx.class, "windmillServo");

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        windmillServo.setPower(0);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);
        windmillServo.setPwmDisable();

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();




                shoot(9.5);
                backward(0.75);
               turnRight(0.75);
                forward(1.15);
                turnRight(0.75);
                forward(1.5);


    }

    void shoot(double seconds) {
        if (!opModeIsActive()) return;

        ElapsedTime shootTimer = new ElapsedTime();
        ElapsedTime atSpeedTimer = new ElapsedTime();

        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        while (opModeIsActive() && shootTimer.seconds() < seconds) {
            double launcherVelocity = launcher.getVelocity();
            boolean atSpeed = launcherVelocity >= LAUNCHER_MIN_VELOCITY;

            if (!atSpeed) {
                atSpeedTimer.reset();
            }

            boolean launcherReady = atSpeed && atSpeedTimer.seconds() >= LAUNCHER_SPINUP_DELAY;

            if (launcherReady) {
                windmillServo.setPwmEnable();
                windmillServo.setPower(WINDMILL_FEED_POWER);
            } else {
                windmillServo.setPower(0);
            }
            telemetry.addData("Launcher velocity", "%.0f", launcherVelocity);
            telemetry.addData("Launcher READY", launcherReady);
            telemetry.update();
        }


        windmillServo.setPower(0);
        windmillServo.setPwmDisable();
        launcher.setPower(0);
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