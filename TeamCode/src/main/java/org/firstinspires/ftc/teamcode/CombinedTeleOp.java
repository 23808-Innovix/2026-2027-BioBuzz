package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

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
    private static final double SHOOTER_TARGET_TICKS_PER_SECOND = 1250.0;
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

        // Hold the right trigger to spin up. Feed automatically once the shooter is near target speed.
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
        telemetry.addData("shooter velocity", shooterSubsystem.getVelocityTicksPerSecond());
        telemetry.addData("shooter target", SHOOTER_TARGET_TICKS_PER_SECOND);
        telemetry.addData("transfer feeding", transferFeeding);
        telemetry.addData("feed state", feedState);
        telemetry.update();
    }

    @Override
    public void stop() {
        intakeMotorLeft.setPower(0);
        intakeMotorRight.setPower(0);
        transMotor.setPower(0);
        shooterSubsystem.stop();
    }
}
