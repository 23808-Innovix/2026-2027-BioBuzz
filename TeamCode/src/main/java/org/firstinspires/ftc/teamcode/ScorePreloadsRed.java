package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayDeque;
import java.util.Deque;

@Autonomous
public class ScorePreloadsRed extends OpMode {
    // CombinedTeleOp launcher and feeder settings
    private static final double SHOOTER_TARGET_TPS = 1500.0;
    private static final double FEED_MIN_TPS = SHOOTER_TARGET_TPS * (1.0 - 0.015);
    private static final double FEED_MAX_TPS = SHOOTER_TARGET_TPS * (1.0 + 0.03);
    private static final double FEED_STABLE_SEC = 0.4;
    private static final double FEED_POWER = 0.60;
    private static final int PRELOAD_COUNT = 4;
    private static final double SHOOT_TIMEOUT_SEC = 8.0;

    // CombinedTeleOp shot detection thresholds
    private static final double SHOT_DROP_TPS = 50.0;
    private static final double SHOT_BASELINE_MIN_AGE_SEC = 0.10;
    private static final double SHOT_BASELINE_MAX_AGE_SEC = 0.25;
    private static final double SHOT_MIN_GAP_SEC = 0.5;
    private static final double SHOT_MIN_BASELINE_TPS = SHOOTER_TARGET_TPS * 0.85;

    private Follower follower;
    private DcMotorEx transMotor;
    private ShooterSubsystem shooterSubsystem;
    private int pathState = 0;
    private final ElapsedTime shootingTimer = new ElapsedTime();
    private final ElapsedTime feedWindowTimer = new ElapsedTime();
    private boolean wasInFeedWindow;
    private boolean hasFed;
    private boolean feederRunning;
    private double shooterVelocity;
    private int detectedShots;
    private double lastShotTime = Double.NEGATIVE_INFINITY;
    private String shootingStatus = "Driving to score pose";
    // Sample format: [elapsed seconds, launcher ticks/sec]
    private final Deque<double[]> speedHistory = new ArrayDeque<>();

    private final Pose startPose = new Pose(60, 8, Math.toRadians(90));
    private final Pose scorePose = new Pose(60, 30, Math.toRadians(90));
    private final Pose endPose = new Pose(10, 30, Math.toRadians(90));

    private Path scorePreload;
    private Path leaveShootingZone;

    public void buildPaths() {
        scorePreload = new Path(new BezierLine(startPose, scorePose));
        scorePreload.setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading());

        leaveShootingZone = new Path(new BezierLine(scorePose, endPose));
        leaveShootingZone.setLinearHeadingInterpolation(scorePose.getHeading(), endPose.getHeading());

    }

    public void scorePreloads() {
        switch (pathState) {
            case 0:
                follower.followPath(scorePreload);
                pathState = 1;
                break;

            case 1:
                if (!follower.isBusy()) {
                    shootingTimer.reset();
                    shooterSubsystem.setVelocityTicksPerSecond(SHOOTER_TARGET_TPS);
                    shootingStatus = "Spinning up";
                    pathState = 2;
                }
                break;

            case 2:
                updateShooting();
                break;
        }
    }

    private void updateShooting() {
        double elapsed = shootingTimer.seconds();
        shooterVelocity = Math.abs(shooterSubsystem.getVelocityTicksPerSecond());
        updateShotCount(elapsed);
        if (detectedShots >= PRELOAD_COUNT || elapsed >= SHOOT_TIMEOUT_SEC) {
            shootingStatus = detectedShots >= PRELOAD_COUNT ? "Four shots detected" : "Shooting timed out";
            stopShooter();
            follower.followPath(leaveShootingZone);
            pathState = 3;
            return;
        }

        boolean inFeedWindow = shooterVelocity >= FEED_MIN_TPS && shooterVelocity <= FEED_MAX_TPS;
        if (inFeedWindow && !wasInFeedWindow) {
            feedWindowTimer.reset();
        }
        wasInFeedWindow = inFeedWindow;
        feederRunning = inFeedWindow && feedWindowTimer.seconds() >= FEED_STABLE_SEC;
        hasFed |= feederRunning;
        transMotor.setPower(feederRunning ? FEED_POWER : 0.0);
        shootingStatus = feederRunning ? "Feeding" : "Waiting for steady launcher speed";
    }

    private void updateShotCount(double elapsed) {
        while (!speedHistory.isEmpty() && elapsed - speedHistory.peekFirst()[0] > SHOT_BASELINE_MAX_AGE_SEC) {
            speedHistory.removeFirst();
        }
        speedHistory.addLast(new double[]{elapsed, shooterVelocity});
        // Pre-feed baseline and post-feed ball transit
        if (!hasFed || elapsed - lastShotTime <= SHOT_MIN_GAP_SEC) {
            return;
        }

        double sum = 0.0;
        int samples = 0;
        for (double[] sample : speedHistory) {
            if (elapsed - sample[0] >= SHOT_BASELINE_MIN_AGE_SEC) {
                sum += sample[1];
                samples++;
            }
        }
        if (samples == 0) {
            return;
        }
        double baseline = sum / samples;
        if (baseline >= SHOT_MIN_BASELINE_TPS && baseline - shooterVelocity >= SHOT_DROP_TPS) {
            detectedShots++;
            lastShotTime = elapsed;
        }
    }

    @Override
    public void loop() {
        follower.update();
        scorePreloads();

        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("shooting", shootingStatus);
        telemetry.addData("launcher speed / target", "%.0f / %.0f", shooterVelocity, SHOOTER_TARGET_TPS);
        telemetry.addData("feeder running", feederRunning);
        telemetry.addData("shots detected", "%d / %d", detectedShots, PRELOAD_COUNT);
        telemetry.update();
    }

    @Override
    public void init() {
        transMotor = hardwareMap.get(DcMotorEx.class, "transMotor");
        transMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterSubsystem = new ShooterSubsystem(hardwareMap.get(DcMotorEx.class, "shooterMotor"));

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);

    }

    @Override
    public void stop() {
        stopShooter();
    }

    private void stopShooter() {
        feederRunning = false;
        transMotor.setPower(0);
        shooterSubsystem.stop();
    }
}
