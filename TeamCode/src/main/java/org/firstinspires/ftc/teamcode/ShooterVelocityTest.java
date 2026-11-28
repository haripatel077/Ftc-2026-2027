package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter Velocity Test")
public class ShooterVelocityTest extends OpMode {

    DcMotorEx launcher;
    CRServo windmill;

    final double TARGET = 500;    // ticks per second
    final double TOLERANCE = 50;
    final double STABLE_TIME = 0.20;
    final double FEED_TIME = 0.30;
    final double FEED_POWER = 0.8;

    ElapsedTime timer = new ElapsedTime();

    boolean shooterOn = false;
    boolean lastLeft = false;
    boolean lastRight = false;
    boolean shotRequested = false;
    boolean feeding = false;

    double stableSince = -1;
    double feedUntil = 0;

    @Override
    public void init() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmill = hardwareMap.get(CRServo.class, "windmill");

        // If "Actual TPS" reads NEGATIVE while the wheel spins the
        // shooting direction, change FORWARD to REVERSE.
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);

        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        launcher.setPower(0);
        windmill.setPower(0);
    }

    @Override
    public void init_loop() {
        // Turn the flywheel by hand during init to check the encoder:
        // ticks should change, and spinning the shooting direction
        // should give a POSITIVE velocity.
        telemetry.addData("Encoder ticks", launcher.getCurrentPosition());
        telemetry.addData("Velocity (TPS)", launcher.getVelocity());
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        double now = timer.seconds();

        // Toggle the flywheel using left bumper
        if (gamepad1.left_bumper && !lastLeft) {
            shooterOn = !shooterOn;
            if (!shooterOn) {
                feeding = false;
                shotRequested = false;
                stableSince = -1;
            }
        }
        lastLeft = gamepad1.left_bumper;

        if (shooterOn) {
            launcher.setVelocity(TARGET);
        } else {
            launcher.setPower(0);   // cut power and coast, don't hold 0 velocity
        }

        double actual = launcher.getVelocity();

        // Check if the velocity is stable
        if (shooterOn && Math.abs(actual - TARGET) <= TOLERANCE) {
            if (stableSince < 0) {
                stableSince = now;
            }
        } else {
            stableSince = -1;
        }

        boolean ready = stableSince >= 0 && now - stableSince >= STABLE_TIME;

        // Request one shot
        if (gamepad1.right_bumper && !lastRight && shooterOn) {
            shotRequested = true;
        }
        lastRight = gamepad1.right_bumper;

        // Feed only after reaching stable velocity
        if (shotRequested && ready && !feeding) {
            feeding = true;
            shotRequested = false;
            feedUntil = now + FEED_TIME;
        }

        if (feeding && now >= feedUntil) {
            feeding = false;
        }

        // Hold right trigger: windmill spins continuously.
        // Otherwise it only runs during a right-bumper single shot.
        boolean triggerHeld = gamepad1.right_trigger > 0.2;

        if (triggerHeld || feeding) {
            windmill.setPower(FEED_POWER);
        } else {
            windmill.setPower(0);
        }

        telemetry.addData("Target TPS", TARGET);
        telemetry.addData("Actual TPS", "%.0f", actual);
        telemetry.addData("Encoder ticks", launcher.getCurrentPosition());
        telemetry.addData("Ready", ready);
        telemetry.addData("Shot queued", shotRequested);
        telemetry.addData("Feeding", feeding);
        telemetry.addData("Trigger held", triggerHeld);
        telemetry.update();
    }

    @Override
    public void stop() {
        launcher.setPower(0);
        windmill.setPower(0);
    }
}