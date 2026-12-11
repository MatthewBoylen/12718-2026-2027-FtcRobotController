package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class autoFire {

    /*
    So just
    - Determine which quadrant we are in
    - Then just turn to the position of the bucket (Likely need to set color (red/blue) ahead of time)
    - Then determine distance from our position to the bucket
    - Using that, find power to run launch motor at
    - Fire
    */

    public enum Color {
        RED,
        BLUE
    }

    // Pedro path has 0,0 as the bottom left, 144,144 at top right
    private final Follower follower;
    private final LinearOpMode opMode; // Used to stop blocking when the opmode is stopped
    private final Gamepad gamepad1;
    private final Telemetry telemetry;
    // Motors/servos are set up by the opmode and passed in, autoFire only drives them
    private final DcMotorEx spinner;
    private final CRServoImplEx transfer0, transfer1, transfer2, launcher0, launcher1;

    // Config vars:
    // **COORDINATES NOT CHECKED**
    private final double[] lowerBlueCoords = {
            84.75,
            56.56
    };
    private final double[] upperBlueCoords = {
            84.75,
            87.44
    };
    private final double[] lowerRedCoords = {
            59.25,
            56.56
    };
    private final double[] upperRedCoords = {
            59.25,
            87.44
    };

    private final int bluePowerArchived = 3500; // This was marked with @disabled no clue if we're using it. Will use other
    // Upper = robot in the top half (y >= 72), lower = bottom half (y < 72)
    private final int blueUpperPower = 2650; //blueAutoWith14607
    private final int redUpperPower = 2650;
    private final int blueLowerPower = 2700;
    private final int redLowerPower = 2700;

    // Launch spot limits (see notes in launchBall)
    private final double idealLaunchDistance = 37.86; // inches from goal
    private final double launchDistanceTolerance = 2.0; // inches either side of ideal **NOT TESTED**
    private final double maxLaunchAngle = 124.7; // degrees; robot->goal direction must be within [-124.7, 124.7]

    // Timing, copied from shoot() in blueAutoWith14607
    private final long spinUpMs = 1000;
    private final long feedMs = 3500;
    // Turning in place
    private final double aimToleranceDegrees = 2.0; // **NOT TESTED**
    private final long aimTimeoutMs = 1500;          // **NOT TESTED**

    public autoFire(LinearOpMode opMode, Follower follower, Gamepad gamepad1, Telemetry telemetry,
                    DcMotorEx spinner,
                    CRServoImplEx transfer0, CRServoImplEx transfer1, CRServoImplEx transfer2,
                    CRServoImplEx launcher0, CRServoImplEx launcher1) {
        this.opMode = opMode;
        this.follower = follower;
        this.gamepad1 = gamepad1;
        this.telemetry = telemetry;
        this.spinner = spinner;
        this.transfer0 = transfer0;
        this.transfer1 = transfer1;
        this.transfer2 = transfer2;
        this.launcher0 = launcher0;
        this.launcher1 = launcher1;
    }

    // Debug: shows where we are vs where we're trying to go (headings in degrees)
    private void showDebug(String status, Pose target, double[] goal) {
        Pose current = follower.pose();
        telemetry.addLine("autoFire: " + status);
        telemetry.addData("Current pos", "x=%.2f y=%.2f", current.x(), current.y());
        telemetry.addData("Current heading", "%.2f deg", Math.toDegrees(current.heading()));
        telemetry.addData("Target pos", "x=%.2f y=%.2f", target.x(), target.y());
        telemetry.addData("Target heading", "%.2f deg", Math.toDegrees(target.heading()));
        if (goal != null) {
            telemetry.addData("Goal pos", "x=%.2f y=%.2f", goal[0], goal[1]);
            telemetry.addData("Dist to goal", "%.2f in", Math.hypot(goal[0] - current.x(), goal[1] - current.y()));
        }
        telemetry.update();
    }

    // Turns a heading 180 degrees around, wrapped to [-pi, pi]
    private double flipHeading(double heading) {
        double flipped = heading + Math.PI;
        return Math.atan2(Math.sin(flipped), Math.cos(flipped));
    }

    // Keeps the follower running (so it can drive/hold) for ms milliseconds, or until the opmode stops
    private void waitWhileUpdating(long ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opMode.opModeIsActive() && timer.milliseconds() < ms) {
            follower.update();
        }
    }

    // Returns true if we ended up facing the goal (within aimToleranceDegrees), false if we timed out
    private boolean aimAtCoord(double[] coordinate, Pose currentPose) {
        // Heading (radians) from the robot to the goal:
        // atan(goalY - robotY, goalX - robotX)
        double targetX = coordinate[0];
        double targetY = coordinate[1];

        // Flipped 180 pls work?
        double targetHeading = flipHeading(Math.atan2(targetY - currentPose.y(),
                targetX - currentPose.x()));

        // Rotate to targetHeading while keeping the current x, y
        Pose target = new Pose(currentPose.x(), currentPose.y(), targetHeading);
        follower.hold(target);

        // follower.hold() only sets the target; the robot only turns while follower.update() is called.
        // So keep updating until we're facing the goal (or give up after aimTimeoutMs)
        ElapsedTime timer = new ElapsedTime();
        while (opMode.opModeIsActive() && timer.milliseconds() < aimTimeoutMs) {
            follower.update();
            double error = targetHeading - follower.pose().heading();
            error = Math.atan2(Math.sin(error), Math.cos(error)); // wrap to [-pi, pi]
            showDebug(String.format("Aiming (err %.2f deg)", Math.toDegrees(error)), target, coordinate);
            if (Math.abs(Math.toDegrees(error)) <= aimToleranceDegrees) {
                return true;
            }
        }
        return false;
    }
    private void calculatePower(double[] goalCoordinate, double[] currentCoordinate) {
        double goalX = goalCoordinate[0];
        double goalY = goalCoordinate[1];
        double robotX = currentCoordinate[0];
        double robotY = currentCoordinate[1];

        // Use Pythagorean theorem to find distance
        double distance = Math.sqrt(Math.pow(robotX - goalX, 2) + Math.pow(robotY - goalY, 2));

        // Add code that does distance to power calc here:

    }

    // Same top/bottom half logic as fireSequence
    private double[] getGoalCoords(Color color, Pose pose) {
        if (pose.y() >= 72) {
            return color == Color.RED ? upperRedCoords : upperBlueCoords;
        } else {
            return color == Color.RED ? lowerRedCoords : lowerBlueCoords;
        }
    }
    private int getGoalPowerSetting(Color color, Pose pose) {
        // Same top/bottom half logic as getGoalCoords, but returns the power setting
        if (pose.y() >= 72) {
            return color == Color.RED ? redUpperPower : blueUpperPower;
        } else {
            return color == Color.RED ? redLowerPower : blueLowerPower;
        }
    }
    // Returns true if we're on the "curve" around the goal (right distance) and not at a forbidden angle
    private boolean canLaunch(Color color, Pose pose) {
        double[] goal = getGoalCoords(color, pose);

        double dx = goal[0] - pose.x();
        double dy = goal[1] - pose.y();

        // Distance check: must be close to the ideal distance
        double distance = Math.hypot(dx, dy);
        if (Math.abs(distance - idealLaunchDistance) > launchDistanceTolerance) {
            return false;
        }

        return isAngleAllowed(color, pose);
    }
    // Angle check: direction from robot to goal, in degrees from -180 to 180
    // 124.7 through 235.3 (i.e. beyond +/-124.7) is forbidden
    private boolean isAngleAllowed(Color color, Pose pose) {
        double[] goal = getGoalCoords(color, pose);
        double angleToGoal = Math.toDegrees(Math.atan2(goal[1] - pose.y(), goal[0] - pose.x()));
        return Math.abs(angleToGoal) <= maxLaunchAngle;
    }
    private void moveToFiringPosition(Color color, Pose pose) {
        // In the auto mode, we fire from 37.85 and 37.87 inches
        // Direction to goalCoords = 124.7 relative to goalCoords
        // Heading set = 123 degrees

        // So, we know 37.86 (average of the two distances) is the ideal distance to shoot from, based on our RPMs defined above
        // So there is a curve around the goalCoords that we can shoot from
        // Every point on the curve is same distance from goalCoords
        // So, we just need to either back up or reverse until we get to a spot on that curve
        // We are already angled correctly

        //But we also need to be carful because if we shoot at an angle too great, it'll hit the sides of the goalCoords
        // This is just something that needs to be tested in person, but we know that 124.7 is valid
        // So I'm just going to say 235.3 (360-124.7) through 124.7 is only what we allow
        // 124.7 through 235.3 is forbidden

        // Oh, it should be noted this is NOT the most ideal solution
        // The most ideal solution is to use calculatePower() which would control the velocity of the flywheel so we can shoot from ANY distance
        // BUT we don't have a formula yet to convert distance to velocity.
        // We need to record the velocity that works from a bunch of different distances to find this
        // Unknown if we'll have time for that before next competition
        // Then again, the robot is pretty fast, so the difference is likely not *that* big

        // Now for the execution: We are already facing the correct way, so the question is just: Is the curve in front of us, or behind us? If so, how far do we need to move to get to it?

        double[] goalCoords = getGoalCoords(color, pose);
        double dx = goalCoords[0] - pose.x();
        double dy = goalCoords[1] - pose.y();

        double distanceToGoal = Math.hypot(dx, dy);

        double ux = dx / distanceToGoal;
        double uy = dy / distanceToGoal;
        // The launcher is on the back of the robot, so face directly away from the goal
        double heading = flipHeading(Math.atan2(dy, dx));

        double targetX = goalCoords[0] - ux * idealLaunchDistance;
        double targetY = goalCoords[1] - uy * idealLaunchDistance;

        Pose target = new Pose(targetX, targetY, heading);
        follower.follow(line(pose, target).constant(heading));

        // follower.follow() only starts the path; the robot only moves while follower.update() is called.
        // So keep updating until the path is done
        while (opMode.opModeIsActive() && follower.isBusy()) {
            follower.update();
            showDebug("Moving to firing position", target, goalCoords);
        }
        showDebug("Arrived at firing position", target, goalCoords);
    }
    private void launchBall(int power) {
        // Now if we were cool people we'd be dynamically calculating power as I ranted about in moveToFiringPosition()
        // But we're not
        // So it's all statically set
        // ......

        // Same sequence as shoot() in blueAutoWith14607: spin up, feed for a fixed time, stop
        spinner.setVelocity(power / 60.0 * 28);
        waitWhileUpdating(spinUpMs);

        // Must be opposite for them to push in same direction
        launcher0.setPower(-1);
        launcher1.setPower(1);
        transfer0.setPower(1);
        transfer1.setPower(1);
        transfer2.setPower(1);
        waitWhileUpdating(feedMs);

        launcher0.setPower(0);
        launcher1.setPower(0);
        transfer0.setPower(0);
        transfer1.setPower(0);
        transfer2.setPower(0);
        spinner.setVelocity(0);
    }
    // Blocking: only returns once all balls are fired (or we can't fire, or the opmode is stopped)
    void fireSequence(Color color) {
        follower.update();
        Pose currentPose = follower.pose();

        // Moving toward/away from the goal can't fix a bad angle, so give up straight away
        if (!isAngleAllowed(color, currentPose)) {
            telemetry.addLine("Can't launch: bad angle");
            telemetry.update();
            gamepad1.rumble(200);
            return;
        }

        if (canLaunch(color, currentPose)) {
            // Already the right distance away, just turn to face the goal
            boolean aimed = aimAtCoord(getGoalCoords(color, currentPose), currentPose);
            // Don't continue and add error
            if (!aimed && opMode.opModeIsActive()) {
                telemetry.addLine("Launch time window exceeded... This shouldn't happen. Is something blocking the bot?");
                telemetry.update();
                gamepad1.rumble(200);
                return;
            }
        } else {
            // Wrong distance: drive to the firing spot (the path also turns us to face the goal)
            telemetry.addLine("Moving to firing position");
            telemetry.update();
            gamepad1.rumble(200);
            moveToFiringPosition(color, currentPose);
        }

        if (!opMode.opModeIsActive()) {
            return;
        }

        telemetry.addLine("Launching");
        telemetry.update();
        launchBall(getGoalPowerSetting(color, currentPose));
    }
}
