package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


@TeleOp(name = "Combined TeleOp", group = "TeleOp")
public class CombinedTeleOp extends OpMode {
    private Follower follower;
    public static Pose startingPose;
    private boolean driveArmed;
    private TelemetryManager telemetryM;
    private boolean slowMode = false;
    private final double slowModeMultiplier = 0.5;
    private static final double TURN_SENSITIVITY = 1.5;

    private DcMotorEx driveLf;
    private DcMotorEx driveRf;
    private DcMotorEx driveLr;
    private DcMotorEx driveRr;
    private DcMotorEx intakeMotorLeft;
    private DcMotorEx intakeMotorRight;
    private DcMotorEx transMotor;
    private ShooterSubsystem shooterSubsystem;

    // ===================== RED TRANSFER (2 servos) =====================
    // The red flaps above the intake sit on one shaft, driven by servo
    // at each end. Hold gamepad 2 LEFT TRIGGER to spin them (press harder = faster).
    // The servos must be in CONTINUOUS mode  and set
    // up as "Continuous Rotation Servo" in the robot configuration with these names:
    private static final String FLAP_SERVO_LEFT_NAME = "flapServoLeft";
    private static final String FLAP_SERVO_RIGHT_NAME = "flapServoRight";
    private static final double FLAP_MAX_POWER = 1.0;   // lower this (e.g. 0.6) to spin slower
    // Direction of EACH servo, set independently. Tune one at a time:
    //   1. Get the LEFT servo turning the shaft the right way (flip FLAP_LEFT_REVERSED if not).
    //   2. Then set FLAP_RIGHT_REVERSED so the right servo turns the shaft the SAME way.
    //      If the shaft doesn't turn and the servos buzz, they're fighting: flip FLAP_RIGHT_REVERSED.
    private static final boolean FLAP_LEFT_REVERSED = false;
    private static final boolean FLAP_RIGHT_REVERSED = true;   // servos face each other, so usually opposite
    private CRServo flapServoLeft;    // null if it's not in the robot configuration
    private CRServo flapServoRight;
    // Launcher target speed (ticks/s). The first ball after spin-up was leaving at about
    // 1450-1540 and went to the right height, so start at 1500.
    // Fine-tune on the robot: gamepad 2 D-pad up / down changes it by SHOOTER_TARGET_STEP.
    private double SHOOTER_TARGET_TICKS_PER_SECOND = 1500.0;
    private static final double SHOOTER_TARGET_STEP = 20.0;
    // The bottom feeder only pushes a ball up while the launcher speed is inside this window.
    // Below it: launcher is too slow (still spinning up, or recovering after a shot).
    // Above it: launcher is overshooting after spin-up and the ball would fly too high.
    private static final double FEED_BELOW_TOLERANCE = 0.015;  // may be at most 1.5% under target
    private static final double FEED_ABOVE_TOLERANCE = 0.03;   // may be at most 3% over target
    // A ball takes ~0.85 s to travel from the feeder to the launcher wheel (seen in the logs),
    // so the launcher speed must be steady, not just passing through the window: it has to
    // stay inside the window this long before the feeder starts.
    private static final double FEED_STABLE_SEC = 0.4;
    private final ElapsedTime inWindowTimer = new ElapsedTime();
    private boolean wasInFeedWindow = false;
    private boolean transferFeeding;
    // Feed one ball at a time: spin up, feed a short pulse, wait for recovery, repeat.
    private static final double READY_FRACTION = 0.97;   // shooter counts as up to speed at 97% of target
    private static final long FEED_PULSE_MS = 150;        // how long the transfer runs per ball
    private static final long MIN_RECOVERY_MS = 250;      // wait for the ball to leave and the wheel to dip
    private static final long SETTLE_MS = 100;            // speed must stay ready this long before next feed
    private enum FeedState { SPIN_UP, FEEDING, RECOVERING }
    private FeedState feedState = FeedState.SPIN_UP;
    private long stateStartMs;
    private long readySinceMs = -1;
    // ADDED: automatedDrive was never declared, so the drive block below did not compile.
    // false keeps manual stick driving on, which is how this TeleOp runs.
    private final boolean automatedDrive = false;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose == null ? new Pose(72, 72, 0) : startingPose);
        follower.update();
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        driveLf = hardwareMap.get(DcMotorEx.class, "lf");
        driveRf = hardwareMap.get(DcMotorEx.class, "rf");
        driveLr = hardwareMap.get(DcMotorEx.class, "lr");
        driveRr = hardwareMap.get(DcMotorEx.class, "rr");
        intakeMotorLeft = hardwareMap.get(DcMotorEx.class, "intakeMotorLeft");
        intakeMotorRight = hardwareMap.get(DcMotorEx.class, "intakeMotorRight");
        // Reverse one side so both intake rollers turn in the same physical direction.
        intakeMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Red flap servos. tryGet returns null instead of crashing if a name isn't in the
        // robot configuration yet, so the rest of the robot still works without them.
        flapServoLeft = hardwareMap.tryGet(CRServo.class, FLAP_SERVO_LEFT_NAME);
        flapServoRight = hardwareMap.tryGet(CRServo.class, FLAP_SERVO_RIGHT_NAME);
        // Each servo's direction comes from its own setting (FLAP_LEFT_REVERSED / FLAP_RIGHT_REVERSED).
        if (flapServoLeft != null) {
            flapServoLeft.setDirection(FLAP_LEFT_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (flapServoRight != null) {
            flapServoRight.setDirection(FLAP_RIGHT_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        transMotor = hardwareMap.get(DcMotorEx.class, "transMotor");
        DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterSubsystem = new ShooterSubsystem(shooterMotor);
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        follower.update();
        telemetryM.update();

        //Rest pose
        if (gamepad1.leftBumperWasPressed()) {
            follower.setPose(new Pose(follower.getPose().getX(), follower.getPose().getY(), 0));
        }
        if (gamepad1.left_trigger > 0) {
            follower.setPose(new Pose(follower.getPose().getX(), follower.getPose().getY(), Math.PI));
        }

        //slow mode
        if (gamepad1.rightBumperWasPressed()) {
            slowMode = true;
        }
        else if (gamepad1.right_trigger>0){
            slowMode = false;
        }

        //Normal Teleop driving
        if (!automatedDrive) {
            if (!slowMode) follower.setTeleOpDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    false // Robot Centric
            );
            //SlowMode on
            else follower.setTeleOpDrive(
                    -gamepad1.left_stick_y * slowModeMultiplier,
                    -gamepad1.left_stick_x * slowModeMultiplier,
                    -gamepad1.right_stick_x * slowModeMultiplier,
                    false // Robot Centric
            );
        }

//        // Press gamepad 1 Start to arm or disarm drivetrain control.
//        if (gamepad1.startWasPressed()) {
//            driveArmed = !driveArmed;
//            follower.startTeleopDrive();
//        }
//
//        if (driveArmed) {
//            double driveScale = slowMode ? slowModeMultiplier : 1.0;
//            double forward = gamepad1.dpad_up ? 1.0
//                    : gamepad1.dpad_down ? -1.0
//                      : -DriveInput.applyDeadzone(gamepad1.left_stick_x);
//            double strafe = gamepad1.dpad_right ? 1.0
//                    : gamepad1.dpad_left ? -1.0
//                      : -DriveInput.applyDeadzone(gamepad1.left_stick_y);
//            double turn = Math.max(-1.0, Math.min(1.0,
//                    -DriveInput.applyDeadzone(gamepad1.right_stick_x) * TURN_SENSITIVITY));
//            follower.setTeleOpDrive(
//                    forward * driveScale,
//                    strafe * driveScale,
//                    turn * driveScale,
//                    true
//            );
//        } else {
//            follower.setTeleOpDrive(0.0, 0.0, 0.0, true);
//        }

        // Gamepad 2: left bumper intakes, right bumper reverses both intake motors.
        double intakePower = gamepad2.left_bumper ? 0.70 : (gamepad2.right_bumper ? -0.4 : 0.0);
        intakeMotorLeft.setPower(intakePower);
        intakeMotorRight.setPower(intakePower);

        // Gamepad 2 left trigger: spin the red flaps while held (0 = stopped, fully pressed = FLAP_MAX_POWER).
        double flapPower = gamepad2.left_trigger * FLAP_MAX_POWER;
        if (flapServoLeft != null) flapServoLeft.setPower(flapPower);
        if (flapServoRight != null) flapServoRight.setPower(flapPower);

        // Gamepad 2 D-pad up/down: fine-tune the launcher target speed (and so the shot height).
        if (gamepad2.dpadUpWasPressed()) {
            SHOOTER_TARGET_TICKS_PER_SECOND += SHOOTER_TARGET_STEP;
        }
        if (gamepad2.dpadDownWasPressed()) {
            SHOOTER_TARGET_TICKS_PER_SECOND = Math.max(0, SHOOTER_TARGET_TICKS_PER_SECOND - SHOOTER_TARGET_STEP);
        }

        // Hold the right trigger to spin up. The feeder pushes a ball up only while the
        // launcher is at target speed (see FEED_BELOW/ABOVE_TOLERANCE).
        boolean shooterRequested = gamepad2.right_trigger > 0;
        if (shooterRequested) {
            shooterSubsystem.setVelocityTicksPerSecond(SHOOTER_TARGET_TICKS_PER_SECOND);
        } else {
            shooterSubsystem.stop();
        }

        double shooterVelocity = Math.abs(shooterSubsystem.getVelocityTicksPerSecond());
        boolean atSpeed = shooterVelocity >= SHOOTER_TARGET_TICKS_PER_SECOND * READY_FRACTION;
        long now = System.currentTimeMillis();

        if (!shooterRequested) {
            // Released the trigger: reset the cycle.
            feedState = FeedState.SPIN_UP;
            readySinceMs = -1;
            transferFeeding = false;
        } else {
            switch (feedState) {
                case SPIN_UP:
                    // Wait for full speed before feeding the first ball.
                    transferFeeding = false;
                    if (atSpeed) {
                        feedState = FeedState.FEEDING;
                        stateStartMs = now;
                    }
                    break;

                case FEEDING:
                    // Push one ball into the wheel.
                    transferFeeding = true;
                    if (now - stateStartMs >= FEED_PULSE_MS) {
                        transferFeeding = false;
                        feedState = FeedState.RECOVERING;
                        stateStartMs = now;
                        readySinceMs = -1;
                    }
                    break;

                case RECOVERING:
                    // Let the ball leave and the wheel recover before the next feed.
                    transferFeeding = false;
                    if (now - stateStartMs < MIN_RECOVERY_MS) {
                        break;
                    }
                    if (atSpeed) {
                        if (readySinceMs < 0) readySinceMs = now;
                        if (now - readySinceMs >= SETTLE_MS) {
                            feedState = FeedState.FEEDING;
                            stateStartMs = now;
                        }
                    } else {
                        readySinceMs = -1;
                    }
                    break;
            }
        }
        transMotor.setPower(transferFeeding ? 0.65 : 0.0);
        //2nd/3rd less high

        telemetryM.debug("position", follower.getPose());
        telemetryM.debug("velocity", follower.getVelocity());
        telemetry.addData("LF power/speed", "%.2f / %.0f", driveLf.getPower(), Math.abs(driveLf.getVelocity()));
        telemetry.addData("RF power/speed", "%.2f / %.0f", driveRf.getPower(), Math.abs(driveRf.getVelocity()));
        telemetry.addData("LR power/speed", "%.2f / %.0f", driveLr.getPower(), Math.abs(driveLr.getVelocity()));
        telemetry.addData("RR power/speed", "%.2f / %.0f", driveRr.getPower(), Math.abs(driveRr.getVelocity()));
        telemetry.addData("drive armed (press Start)", driveArmed);
        telemetry.addData("slow mode", slowMode);
        telemetry.addData("intake power", intakePower);
        telemetry.addData("flap power (GP2 left trigger)", "%.2f  [left servo %s, right servo %s]", flapPower,
                flapServoLeft != null ? "OK" : "NOT IN CONFIG",
                flapServoRight != null ? "OK" : "NOT IN CONFIG");
        telemetry.update();
    }

    @Override
    public void stop() {
        intakeMotorLeft.setPower(0);
        intakeMotorRight.setPower(0);
        if (flapServoLeft != null) flapServoLeft.setPower(0);
        if (flapServoRight != null) flapServoRight.setPower(0);
        transMotor.setPower(0);
        shooterSubsystem.stop();
    }
}
