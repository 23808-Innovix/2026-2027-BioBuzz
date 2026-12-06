package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;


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
    // ===================== RED FLAP SERVOS (2 continuous-rotation servos) =====================
    // The red flaps sit on one shaft, with a servo at each end. They push the ball in.
    // While the shoot button (gamepad 2 right trigger) is HELD, both servos run at
    // FLAP_POWER continuously, with no pauses. Release the button and they stop.
    // In the robot configuration, set both up as "Continuous Rotation Servo" with these names:
    private static final String FLAP_SERVO_LEFT_NAME = "flapServoLeft";
    private static final String FLAP_SERVO_RIGHT_NAME = "flapServoRight";
    private static final double FLAP_POWER = 1.0;   // lower (e.g. 0.6) to spin slower
    // Direction of EACH servo, set independently. Tune one at a time:
    //   1. Get the LEFT servo pushing the ball in (flip FLAP_LEFT_REVERSED if it pulls out).
    //   2. Then set FLAP_RIGHT_REVERSED so the right servo turns the shaft the SAME way.
    //      If the shaft doesn't turn and the servos buzz, they're fighting: flip FLAP_RIGHT_REVERSED.
    private static final boolean FLAP_LEFT_REVERSED = false;
    private static final boolean FLAP_RIGHT_REVERSED = false;
    private CRServo flapServoLeft;    // null if it's not in the robot configuration
    private CRServo flapServoRight;

    // Launcher target speed (ticks/s). The first ball after spin-up was leaving at about
    // 1450-1540 and went to the right height, so start at 1500.
    // Fine-tune on the robot: gamepad 2 D-pad up / down changes it by SHOOTER_TARGET_STEP.
    private double SHOOTER_TARGET_TICKS_PER_SECOND = 1410.0;   // was 1450 (Dec 6): shots too high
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
    private String feederStatus = "off";
    // ADDED: automatedDrive was never declared, so the drive block below did not compile.
    // false keeps manual stick driving on, which is how this TeleOp runs.
    private final boolean automatedDrive = false;

    // ===================== SHOOTER MEASUREMENT (logging only) =====================
    // Nothing in this section changes how the robot behaves. It only reads sensors,
    // shows numbers on the Driver Station / Panels, and writes a CSV file.

    // Kept so we can read the launcher motor's current.
    private DcMotorEx shooterMotor;
    private VoltageSensor batteryVoltageSensor;

    // Clock for the whole run and for measuring loop time.
    private final ElapsedTime runTimer = new ElapsedTime();
    private double lastLoopTime = 0.0;

    // Shot detection. In the logs a ball leaving shows up as a SUDDEN speed drop of
    // ~60-110 ticks/s within about 0.1 s, while the slow coast-down after spin-up only
    // loses ~35 ticks/s in that time. So: compare the speed now with the average speed
    // 0.10-0.25 s ago; a drop of SHOT_DROP_TICKS or more counts as a shot.
    private static final double SHOT_DROP_TICKS = 50.0;
    private static final double SHOT_BASELINE_MIN_AGE = 0.10;   // seconds
    private static final double SHOT_BASELINE_MAX_AGE = 0.25;   // seconds
    private static final double SHOT_MIN_GAP_SEC = 0.5;         // ignore re-triggers within one dip
    private static final double SHOT_MIN_SPEED_FRACTION = 0.85; // ignore anything during spin-up

    private final List<double[]> speedHistory = new ArrayList<>();  // {time, speed}
    private boolean inShotDip = false;    // currently in the dip caused by a shot
    private double dipLow = 0.0;          // lowest speed in the current dip
    private int shotCount = 0;            // shots since the trigger was pressed
    private double lastShotTime = -10.0;

    private static class ShotRecord {
        int number;
        double launchSpeed;   // launcher speed just before the ball hit it
        double lowSpeed;      // lowest speed after the ball hit it
        double recoverSec;    // time to get back within 3% of target (-1 = not yet)
        double batteryVolts;
    }
    private final List<ShotRecord> shots = new ArrayList<>();

    // CSV log file on the Control Hub (see FIRST/data/ folder).
    private BufferedWriter csv;
    private String csvFileName = "(not created)";
    // ===========================================================================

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
        if (flapServoLeft != null) {
            flapServoLeft.setDirection(FLAP_LEFT_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (flapServoRight != null) {
            flapServoRight.setDirection(FLAP_RIGHT_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        transMotor = hardwareMap.get(DcMotorEx.class, "transMotor");
        // Stop the feeder quickly (instead of coasting) when it is told to wait,
        // so the next ball does not keep creeping into the launcher.
        transMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterSubsystem = new ShooterSubsystem(shooterMotor);

        // MEASUREMENT: battery voltage sensor (the Control Hub always has one).
        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        }
        openCsvLog();
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
        runTimer.reset();
        lastLoopTime = 0.0;
    }

    @Override
    public void loop() {
        follower.update();
        telemetryM.update();

        //Rest pose
        // Disabled: both heading reset buttons are turned off so a driver can't change which way
        // "forward" is during a match. Forward stays the way the robot faced when TeleOp started.
        //   - gamepad 1 LEFT BUMPER set heading to 0 deg
        //   - gamepad 1 LEFT TRIGGER set heading to 180 deg (any light touch flipped the controls)
//        if (gamepad1.leftBumperWasPressed()) {
//            follower.setPose(new Pose(follower.getPose().getX(), follower.getPose().getY(), 0));
//        }
//        if (gamepad1.left_trigger > 0) {
//            follower.setPose(new Pose(follower.getPose().getX(), follower.getPose().getY(), Math.PI));
//        }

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
                    -deadzone(gamepad1.left_stick_y),
                    -deadzone(gamepad1.left_stick_x),
                    -deadzone(gamepad1.right_stick_x),
                    false // Robot Centric
            );
            //SlowMode on
            else follower.setTeleOpDrive(
                    -deadzone(gamepad1.left_stick_y) * slowModeMultiplier,
                    -deadzone(gamepad1.left_stick_x) * slowModeMultiplier,
                    -deadzone(gamepad1.right_stick_x) * slowModeMultiplier,
                    false // Robot Centric
            );
        }

        // Gamepad 2: left bumper intakes, right bumper reverses both intake motors.
        double intakePower = gamepad2.left_bumper ? 0.70 : (gamepad2.right_bumper ? -0.70 : 0.0);
        intakeMotorLeft.setPower(intakePower);
        intakeMotorRight.setPower(intakePower);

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

        double shooterVelocity = Math.abs(shooterSubsystem.getVelocityTicksPerSecond()); //change shooter speed - too fast
        double feedMin = SHOOTER_TARGET_TICKS_PER_SECOND * (1.0 - FEED_BELOW_TOLERANCE);
        double feedMax = SHOOTER_TARGET_TICKS_PER_SECOND * (1.0 + FEED_ABOVE_TOLERANCE);
        boolean inFeedWindow = shooterRequested && shooterVelocity >= feedMin && shooterVelocity <= feedMax;
        if (inFeedWindow && !wasInFeedWindow) inWindowTimer.reset();   // just entered the window
        wasInFeedWindow = inFeedWindow;

        if (!shooterRequested) {
            transferFeeding = false;
            feederStatus = "off (trigger released)";
        } else if (shooterVelocity < feedMin) {
            transferFeeding = false;
            feederStatus = "WAIT: launcher too slow";
        } else if (shooterVelocity > feedMax) {
            transferFeeding = false;
            feederStatus = "WAIT: launcher too fast";
        } else if (!transferFeeding && inWindowTimer.seconds() < FEED_STABLE_SEC) {
            feederStatus = "WAIT: settling at target";
        } else {
            transferFeeding = true;
            feederStatus = "FEEDING";
        }
        double transferPower = transferFeeding ? 0.60 : 0.0;
        transMotor.setPower(transferPower);

        // Red flaps: run continuously the whole time the shoot button is held, no pauses.
        // They do NOT wait for the launcher speed window like the bottom feeder does.
        double flapPower = shooterRequested ? FLAP_POWER : 0.0;
        if (flapServoLeft != null) flapServoLeft.setPower(flapPower);
        if (flapServoRight != null) flapServoRight.setPower(flapPower);
        //2nd/3rd less high

        // ===================== SHOOTER MEASUREMENT =====================
        double now = runTimer.seconds();
        double loopMs = (now - lastLoopTime) * 1000.0;
        lastLoopTime = now;

        double shooterAmps = shooterMotor.getCurrent(CurrentUnit.AMPS);
        double transferAmps = transMotor.getCurrent(CurrentUnit.AMPS);
        double batteryVolts = batteryVoltageSensor != null ? batteryVoltageSensor.getVoltage() : 0.0;

        int shotEventThisLoop = detectShots(shooterRequested, shooterVelocity, now, batteryVolts);

        writeCsvRow(now, loopMs, shooterRequested, shooterVelocity, shooterAmps,
                transferFeeding, transferPower, transferAmps, batteryVolts, shotEventThisLoop);

        // Panels (laptop browser): these numbers can be graphed live.
        telemetryM.debug("shooterVelocity", shooterVelocity);
        telemetryM.debug("shooterTarget", SHOOTER_TARGET_TICKS_PER_SECOND);
        telemetryM.debug("shooterAmps", shooterAmps);
        telemetryM.debug("transferAmps", transferAmps);
        telemetryM.debug("batteryVolts", batteryVolts);
        telemetryM.debug("transferFeeding", transferFeeding ? 1 : 0);
        // ===============================================================

        telemetryM.debug("position", follower.getPose());
        telemetryM.debug("velocity", follower.getVelocity());

        // Driver Station: shooter numbers first so they're easy to read.
        telemetry.addLine("=== SHOOTER ===");
        telemetry.addData("speed / target", "%.0f / %.0f", shooterVelocity, SHOOTER_TARGET_TICKS_PER_SECOND);
        telemetry.addData("shooter amps", "%.2f", shooterAmps);
        telemetry.addData("feeder", "%s (%.2f A)", feederStatus, transferAmps);
        telemetry.addData("feed window", "%.0f - %.0f  (D-pad up/down changes target)", feedMin, feedMax);
        telemetry.addData("battery volts", "%.2f", batteryVolts);
        telemetry.addData("loop ms", "%.0f", loopMs);
        telemetry.addData("shots this trigger hold", shotCount);
        for (ShotRecord s : shots) {
            telemetry.addLine(String.format(Locale.US,
                    "Shot %d: launch %.0f | low %.0f | drop %.0f | recover %s",
                    s.number, s.launchSpeed, s.lowSpeed, s.launchSpeed - s.lowSpeed,
                    s.recoverSec < 0 ? "--" : String.format(Locale.US, "%.2fs", s.recoverSec)));
        }
        telemetry.addData("log file", csvFileName);

        telemetry.addLine("=== DRIVE ===");
        telemetry.addData("gamepad1 sticks (raw)", "LX %.2f  LY %.2f  RX %.2f",
                gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        // Robot position on the field (Pedro coordinates, inches; heading in degrees).
        telemetry.addData("x", "%.1f", follower.getPose().getX());
        telemetry.addData("y", "%.1f", follower.getPose().getY());
        telemetry.addData("heading", "%.1f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("LF power/speed", "%.2f / %.0f", driveLf.getPower(), Math.abs(driveLf.getVelocity()));
        telemetry.addData("RF power/speed", "%.2f / %.0f", driveRf.getPower(), Math.abs(driveRf.getVelocity()));
        telemetry.addData("LR power/speed", "%.2f / %.0f", driveLr.getPower(), Math.abs(driveLr.getVelocity()));
        telemetry.addData("RR power/speed", "%.2f / %.0f", driveRr.getPower(), Math.abs(driveRr.getVelocity()));
        telemetry.addData("drive armed (press Start)", driveArmed);
        telemetry.addData("slow mode", slowMode);
        telemetry.addData("intake power", intakePower);
        telemetry.addData("red flaps", "%.2f  [left servo %s, right servo %s]", flapPower,
                flapServoLeft != null ? "OK" : "NOT IN CONFIG",
                flapServoRight != null ? "OK" : "NOT IN CONFIG");
        telemetry.update();
    }

    // Sticks rarely rest at exactly 0. Anything smaller than this counts as 0 so the robot
    // does not creep when nobody is touching the controller. Raise it (e.g. 0.08) if it still creeps.
    private static final double STICK_DEADZONE = 0.05;

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }

    @Override
    public void stop() {
        intakeMotorLeft.setPower(0);
        intakeMotorRight.setPower(0);
        if (flapServoLeft != null) flapServoLeft.setPower(0);
        if (flapServoRight != null) flapServoRight.setPower(0);
        transMotor.setPower(0);
        shooterSubsystem.stop();
        closeCsvLog();
    }

    // ===================== SHOOTER MEASUREMENT HELPERS =====================

    /**
     * Watches launcher speed and spots each ball leaving (a sudden speed drop).
     * Returns the shot number if a new shot was detected this loop, otherwise 0.
     */
    private int detectShots(boolean shooterRequested, double velocity, double now, double batteryVolts) {
        if (!shooterRequested) {
            // Trigger released: reset so the next hold starts again at shot 1.
            speedHistory.clear();
            inShotDip = false;
            shotCount = 0;
            return 0;
        }

        // Keep the last half second of speed readings.
        speedHistory.add(new double[]{now, velocity});
        while (!speedHistory.isEmpty() && now - speedHistory.get(0)[0] > 0.5) {
            speedHistory.remove(0);
        }

        // While in a dip: track the lowest speed, and the time to get back to the
        // feeding window (that is when the next ball is allowed up).
        if (inShotDip) {
            ShotRecord last = shots.isEmpty() ? null : shots.get(shots.size() - 1);
            dipLow = Math.min(dipLow, velocity);
            if (last != null) last.lowSpeed = dipLow;
            if (velocity >= SHOOTER_TARGET_TICKS_PER_SECOND * (1.0 - FEED_BELOW_TOLERANCE)) {
                if (last != null) last.recoverSec = now - lastShotTime;
                inShotDip = false;
            } else if (now - lastShotTime > 3.0) {
                inShotDip = false;   // never recovered; leave recovery as "--"
            }
        }

        // Average speed 0.10-0.25 s ago.
        double sum = 0;
        int n = 0;
        for (double[] h : speedHistory) {
            double age = now - h[0];
            if (age >= SHOT_BASELINE_MIN_AGE && age <= SHOT_BASELINE_MAX_AGE) {
                sum += h[1];
                n++;
            }
        }
        if (n == 0) return 0;
        double baseline = sum / n;

        boolean upToSpeed = baseline >= SHOOTER_TARGET_TICKS_PER_SECOND * SHOT_MIN_SPEED_FRACTION;
        if (upToSpeed && baseline - velocity >= SHOT_DROP_TICKS && now - lastShotTime > SHOT_MIN_GAP_SEC) {
            // A ball just took energy out of the launcher.
            shotCount++;
            lastShotTime = now;
            inShotDip = true;
            dipLow = velocity;

            ShotRecord s = new ShotRecord();
            s.number = shotCount;
            s.launchSpeed = baseline;   // speed the ball met (just before the drop)
            s.lowSpeed = velocity;
            s.recoverSec = -1;
            s.batteryVolts = batteryVolts;
            if (shotCount == 1) shots.clear();   // new trigger hold: start a fresh list
            shots.add(s);
            if (shots.size() > 6) shots.remove(0);
            return shotCount;
        }
        return 0;
    }

    private void openCsvLog() {
        try {
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            File dir = AppUtil.ROBOT_DATA_DIR;   // /sdcard/FIRST/data on the Control Hub
            if (!dir.exists()) dir.mkdirs();
            File file = new File(dir, "shooter_log_" + stamp + ".csv");
            csv = new BufferedWriter(new FileWriter(file));
            csv.write("time_s,loop_ms,trigger_held,target_tps,shooter_tps,shooter_amps,"
                    + "transfer_feeding,transfer_power,transfer_amps,battery_v,shot_event\n");
            csvFileName = file.getName();
        } catch (Exception e) {
            csv = null;
            csvFileName = "ERROR: " + e.getMessage();
        }
    }

    private void writeCsvRow(double t, double loopMs, boolean trigger, double velocity, double shooterAmps,
                             boolean feeding, double transferPower, double transferAmps,
                             double batteryVolts, int shotEvent) {
        if (csv == null) return;
        try {
            csv.write(String.format(Locale.US, "%.3f,%.1f,%d,%.0f,%.1f,%.3f,%d,%.2f,%.3f,%.2f,%d\n",
                    t, loopMs, trigger ? 1 : 0, SHOOTER_TARGET_TICKS_PER_SECOND, velocity, shooterAmps,
                    feeding ? 1 : 0, transferPower, transferAmps, batteryVolts, shotEvent));
        } catch (Exception e) {
            csv = null;   // stop logging rather than crash the OpMode
        }
    }

    private void closeCsvLog() {
        if (csv == null) return;
        try {
            csv.flush();
            csv.close();
        } catch (Exception ignored) {
        }
        csv = null;
    }
}
