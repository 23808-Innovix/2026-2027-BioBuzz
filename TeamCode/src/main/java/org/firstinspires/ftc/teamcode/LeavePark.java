package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Leave + Park (red or blue): no shooting, just LEAVE (3 pts) and PARK (5 pts).
 * Start in the corner next to your loading zone, back against the wall (not inside the zone).
 *   1. Drive FORWARD half a tile, away from the wall.
 *   2. Slide RIGHT one tile, so the robot is in front of the loading zone.
 *   3. Back up toward the wall into the loading zone, but stop a few inches short of the
 *      wall: LEAVE only counts if the robot is NOT touching the wall at the end of AUTO.
 * The moves are relative to the robot, so the same file works for red and blue.
 */
@Autonomous(name = "Leave + Park", group = "Park")
public class LeavePark extends OpMode {
    // Pedro convention at heading 0: forward = +x, robot's LEFT = +y (so RIGHT = -y).
    private static final double FORWARD_IN = 12;  // half a tile away from the wall
    private static final double RIGHT_IN = 18;    // one tile right
    // Back up 8" of the 12": ends ~4" off the wall (robot tends to slide ~4" past its target),
    // still well inside the 11"-deep loading zone.
    private static final double BACK_IN = 8;

    private final Pose startPose = new Pose(0, 0, Math.toRadians(0));
    private final Pose awayFromWall = new Pose(FORWARD_IN, 0, Math.toRadians(0));
    private final Pose besideZone = new Pose(FORWARD_IN, -RIGHT_IN, Math.toRadians(0));
    private final Pose parkPose = new Pose(FORWARD_IN - BACK_IN, -RIGHT_IN, Math.toRadians(0));

    private Follower follower;
    private PathChain leaveAndPark;
    private boolean started = false;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        leaveAndPark = follower.pathBuilder()
                .addPath(new BezierLine(startPose, awayFromWall))
                .setConstantHeadingInterpolation(startPose.getHeading())
                .addPath(new BezierLine(awayFromWall, besideZone))
                .setConstantHeadingInterpolation(startPose.getHeading())
                .addPath(new BezierLine(besideZone, parkPose))
                .setConstantHeadingInterpolation(startPose.getHeading())
                .build();
    }

    @Override
    public void loop() {
        follower.update();
        if (!started) {
            follower.followPath(leaveAndPark);   // start the path once, not every loop
            started = true;
        }

        telemetry.addData("status", follower.isBusy() ? "Driving" : "Parked");
        telemetry.addData("x", "%.1f", follower.getPose().getX());
        telemetry.addData("y", "%.1f", follower.getPose().getY());
        telemetry.addData("heading", "%.1f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.update();
    }
}
