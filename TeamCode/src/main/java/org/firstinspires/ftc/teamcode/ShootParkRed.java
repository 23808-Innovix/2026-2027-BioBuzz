package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayDeque;
import java.util.Deque;

/**
 * Red: shoot the 4 preloads from the starting position, then drive to the red loading zone.
 * The field is rotated 180 deg for red (red start is on the opposite wall, red loading zone in
 * the opposite corner), so seen from the ROBOT the moves are exactly the same as blue:
 * slide left 36", drive forward 84" while turning 90 deg right.
 *   Place the robot at the start spot (red starting wall, facing the hive). Path uses the coordinates
 *   relative to the start: left 36" -> forward 84" (turning 90 deg right) -> parked.
 * Shooting uses the same settings as CombinedTeleOp (1500 ticks/s, steady-speed feed window,
 * red flaps running the whole time). It shoots for a FIXED time (SHOOT_TIME_SEC), long enough
 * for all 4 preloads, then drives. "shots detected" in telemetry is for information only.
 */
@Autonomous(name = "Shoot + Park Red", group = "Red")
public class ShootParkRed extends OpMode {
    // ---- Shooting settings (same as CombinedTeleOp) ----
    private static final double SHOOTER_TARGET_TPS = 1425.0;
    private static final double FEED_MIN_TPS = SHOOTER_TARGET_TPS * (1.0 - 0.015);
    private static final double FEED_MAX_TPS = SHOOTER_TARGET_TPS * (1.0 + 0.03);
    private static final double FEED_STABLE_SEC = 0.4;
    private static final double FEED_POWER = 0.60;
    private static final int PRELOAD_COUNT = 4;
    // Time to spend shooting before driving away. Raise it if balls are left in the robot,
    // lower it if all 4 are gone well before the robot leaves.
    private static final double SHOOT_TIME_SEC = 17.0;   // measured 15-17 s for all 4 balls

    // ---- Red flap servos (same names and directions as CombinedTeleOp) ----
    private static final double FLAP_POWER = 1.0;
    private static final boolean FLAP_LEFT_REVERSED = false;
    private static final boolean FLAP_RIGHT_REVERSED = false;

    // ---- Shot detection (a ball leaving = sudden launcher speed drop) ----
    private static final double SHOT_DROP_TPS = 50.0;
    private static final double SHOT_BASELINE_MIN_AGE_SEC = 0.10;
    private static final double SHOT_BASELINE_MAX_AGE_SEC = 0.25;
    private static final double SHOT_MIN_GAP_SEC = 0.5;
    private static final double SHOT_MIN_BASELINE_TPS = SHOOTER_TARGET_TPS * 0.85;

    // ---- Path, relative to where the robot starts (inches) ----
    // Pedro convention at heading 0: forward = +x, robot's LEFT = +y.
    //   Start (0, 0) facing 0 deg, against the red starting wall, facing the hive
    //   -> slide LEFT 36" (1.5 tiles) to (0, 36)
    //   -> drive FORWARD 84" to (84, 36), turning 90 deg RIGHT on the way (ends at -90 deg)
    private static final double LEFT_IN = 36;   // 1.5 tiles
    private static final double FORWARD_IN = 84;   // was 88 (Dec 6): stop 4" earlier, leave room for partner in the zone
    private final Pose startPose = new Pose(0, 0, Math.toRadians(0));
    private final Pose corner1 = new Pose(0, LEFT_IN, Math.toRadians(0));
    private final Pose parkPose = new Pose(FORWARD_IN, LEFT_IN, Math.toRadians(-90));
    private PathChain toPark;

    private Follower follower;
    private DcMotorEx transMotor;
    private ShooterSubsystem shooterSubsystem;
    private CRServo flapServoLeft;
    private CRServo flapServoRight;

    private int state = 0;
    private final ElapsedTime shootingTimer = new ElapsedTime();
    private final ElapsedTime feedWindowTimer = new ElapsedTime();
    private boolean wasInFeedWindow;
    private boolean hasFed;
    private boolean feederRunning;
    private double shooterVelocity;
    private int detectedShots;
    private double lastShotTime = Double.NEGATIVE_INFINITY;
    private String status = "Waiting for start";
    private final Deque<double[]> speedHistory = new ArrayDeque<>();  // {seconds, ticks/s}

    @Override
    public void init() {
        transMotor = hardwareMap.get(DcMotorEx.class, "transMotor");
        transMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterSubsystem = new ShooterSubsystem(hardwareMap.get(DcMotorEx.class, "shooterMotor"));

        flapServoLeft = hardwareMap.tryGet(CRServo.class, "flapServoLeft");
        flapServoRight = hardwareMap.tryGet(CRServo.class, "flapServoRight");
        if (flapServoLeft != null) {
            flapServoLeft.setDirection(FLAP_LEFT_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (flapServoRight != null) {
            flapServoRight.setDirection(FLAP_RIGHT_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        toPark = follower.pathBuilder()
                .addPath(new BezierLine(startPose, corner1))
                .setConstantHeadingInterpolation(startPose.getHeading())
                .addPath(new BezierLine(corner1, parkPose))
                // turn 90 deg clockwise gradually over the second move
                .setLinearHeadingInterpolation(corner1.getHeading(), parkPose.getHeading())
                .build();
    }

    @Override
    public void start() {
        state = 0;
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case 0: // start spinning up
                shootingTimer.reset();
                shooterSubsystem.setVelocityTicksPerSecond(SHOOTER_TARGET_TPS);
                setFlaps(FLAP_POWER);
                status = "Spinning up";
                state = 1;
                break;

            case 1: // shoot until 4 shots are detected or time runs out
                updateShooting();
                break;

            case 2: // driving to the loading zone
                status = follower.isBusy() ? "Driving to park" : "Parked";
                break;
        }

        telemetry.addData("status", status);
        telemetry.addData("launcher speed / target", "%.0f / %.0f", shooterVelocity, SHOOTER_TARGET_TPS);
        telemetry.addData("feeder running", feederRunning);
        telemetry.addData("shots detected", "%d / %d", detectedShots, PRELOAD_COUNT);
        telemetry.addData("shooting time", "%.1f s", shootingTimer.seconds());
        telemetry.addData("red flaps", "left %s, right %s",
                flapServoLeft != null ? "OK" : "NOT IN CONFIG",
                flapServoRight != null ? "OK" : "NOT IN CONFIG");
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.update();
    }

    private void updateShooting() {
        double elapsed = shootingTimer.seconds();
        shooterVelocity = Math.abs(shooterSubsystem.getVelocityTicksPerSecond());
        updateShotCount(elapsed);

        if (elapsed >= SHOOT_TIME_SEC) {
            status = "Shooting done";
            stopShooting();
            follower.followPath(toPark);
            state = 2;
            return;
        }

        // Same feed rule as CombinedTeleOp: start feeding once the launcher has been inside
        // the speed window for FEED_STABLE_SEC, keep feeding while it stays in the window.
        boolean inFeedWindow = shooterVelocity >= FEED_MIN_TPS && shooterVelocity <= FEED_MAX_TPS;
        if (inFeedWindow && !wasInFeedWindow) feedWindowTimer.reset();
        wasInFeedWindow = inFeedWindow;

        if (!inFeedWindow) {
            feederRunning = false;
        } else if (!feederRunning && feedWindowTimer.seconds() < FEED_STABLE_SEC) {
            feederRunning = false;
        } else {
            feederRunning = true;
        }
        hasFed |= feederRunning;
        transMotor.setPower(feederRunning ? FEED_POWER : 0.0);
        status = feederRunning ? "Feeding" : "Waiting for steady launcher speed";
    }

    private void updateShotCount(double elapsed) {
        while (!speedHistory.isEmpty() && elapsed - speedHistory.peekFirst()[0] > SHOT_BASELINE_MAX_AGE_SEC) {
            speedHistory.removeFirst();
        }
        speedHistory.addLast(new double[]{elapsed, shooterVelocity});
        if (!hasFed || elapsed - lastShotTime <= SHOT_MIN_GAP_SEC) return;

        double sum = 0.0;
        int samples = 0;
        for (double[] sample : speedHistory) {
            if (elapsed - sample[0] >= SHOT_BASELINE_MIN_AGE_SEC) {
                sum += sample[1];
                samples++;
            }
        }
        if (samples == 0) return;
        double baseline = sum / samples;
        if (baseline >= SHOT_MIN_BASELINE_TPS && baseline - shooterVelocity >= SHOT_DROP_TPS) {
            detectedShots++;
            lastShotTime = elapsed;
        }
    }

    private void setFlaps(double power) {
        if (flapServoLeft != null) flapServoLeft.setPower(power);
        if (flapServoRight != null) flapServoRight.setPower(power);
    }

    private void stopShooting() {
        feederRunning = false;
        transMotor.setPower(0);
        shooterSubsystem.stop();
        setFlaps(0);
    }

    @Override
    public void stop() {
        stopShooting();
    }
}
