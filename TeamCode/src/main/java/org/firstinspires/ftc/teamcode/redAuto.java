//This is for red
package org.firstinspires.ftc.teamcode;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import java.util.Collections;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import static java.lang.Math.sqrt;

import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.hardware.PwmControl;

import java.util.ArrayList;
import java.util.List;

import kotlin.collections.UCollectionsKt;

@Autonomous(name="redAuto", group="redAuto")

public class redAuto extends LinearOpMode {
    private DcMotor intake;
    private DcMotorEx spinner;
    private ServoImplEx launcherBackplate, flower0, flower1;
    private CRServoImplEx transfer0, transfer1, transfer2, launcher0, launcher1;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Limelight3A limelight;

    private final double metersToInches = 39.3701;
    private class ball{
        private double x;
        private double y;
        private int weight;
        private ball(double a, double b, int c){
            x = a;
            y = b;
            weight = c;
        }
        private double getX(){
            return x;
        }
        private double getY(){
            return y;
        }
        private double getWeight(){
            return weight;
        }
    }
    private final Pose shootPose = poseFactory.of(10, 100, 0);



    private final Pose start = poseFactory.of(61.4232, 9.0199, -90);
    private final Pose point1 = poseFactory.of(58, 29, -90);
    private final Pose point2Start = poseFactory.of(58, 29, -90);
    private final Pose point2 = poseFactory.of(12.6692, 46.9731, 0);
    private final Pose point2Control1 = poseFactory.of(32.631, 31.9428, 0);
    private final Pose point2Control2 = poseFactory.of(24.4858, 48.2952, 0);
    private final Pose point3Start = poseFactory.of(12.6692, 46.9731, 0);
    private final Pose point3 = poseFactory.of(58, 110, 90);
    private final Pose point3Control1 = poseFactory.of(29.8366, 42.9125, 0);
    private final Pose point3Control2 = poseFactory.of(5.7585, 116.8083, 0);
    private final Pose point4Start = poseFactory.of(58, 110, 0);
    private final Pose point4 = poseFactory.of(46.6413, 128.5033, -90);
    private final Pose point4Control1 = poseFactory.of(45.5812, 110.4122, 0);
    private final Pose point5 = poseFactory.of(57.9832, 110.0035, -270);
    private final Pose point5Control1 = poseFactory.of(45.593, 110.5078, 0);
    private final Pose point5Segment1Start = poseFactory.of(57.9832, 110.0035, -90);
    private final Pose point5Segment1End = poseFactory.of(57.9832, 110.0035, -90);
    private final Pose point5Segment2Start = poseFactory.of(57.9832, 110.0035, -90);
    private final Pose point5Segment2End = poseFactory.of(57.9832, 110.0035, 90);
    private final Pose point6Start = poseFactory.of(57.9832, 110.0035, 90);
    private final Pose point6 = poseFactory.of(13.4723, 118.4416, 0);

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2Control2, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(point5Segment1Start, point5Segment1End)).until(1, Interpolator.linear(point5Segment2Start, point5Segment2End)));
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }


    private Command shoot() {
        return sequential(
                instant(()->{spinner.setVelocity(2450/60.0*28);}),

                waitMs(500),

                instant(()-> {
                    launcher0.setPower(-1);
                    launcher1.setPower(1);
                    transfer0.setPower(1);
                    transfer1.setPower(1);
                    transfer2.setPower(1);}),

                waitMs(3500),

                instant(()->{
                    launcher0.setPower(0);
                    launcher1.setPower(0);
                    transfer0.setPower(0);
                    transfer1.setPower(0);
                    transfer2.setPower(0);
                    spinner.setVelocity(0);})
        );
    }
    private Command flowerArmUp(){
        return sequential(
                instant(()->{
                    flower0.setPosition(0);
                    flower1.setPosition(1);
                })
        );
    }
    private Command flowerArmDown(){
        return sequential(
                instant(()->{
                    flower0.setPosition(0.35);
                    flower1.setPosition(0.63);
                })
        );
    }
    private Command intakeBalls() {
        return sequential(
                instant(()-> {
                    intake.setPower(1);
                    launcher0.setPower(1);
                    launcher1.setPower(-1);
                    transfer0.setPower(1);
                    transfer1.setPower(1);
                    transfer2.setPower(1);}),

                waitMs(2000),

                instant(()->{
                    launcher0.setPower(0);
                    launcher1.setPower(0);
                    transfer0.setPower(0);
                    transfer1.setPower(0);
                    transfer2.setPower(0);})
        );
    }
    private Command autoRoutine() {
        return sequential(
                follow(follower,path1()),
                shoot(),
                parallel(
                        follow(follower, path2()),
                        sequential(
                                waitUntil(() -> follower.completion() > 0.6),
                                flowerArmDown()
                        )
                ),
                intakeBalls(),
                parallel(
                        follow(follower,path3()),
                        sequential(
                                waitUntil(() -> follower.completion() > 0.2),
                                flowerArmUp()
                        )
                ),
                flowerArmDown(),
                shoot(),
                follow(follower,path4()),
                intakeBalls(),
                follow(follower,path5()),
                flowerArmUp(),
                shoot(),
                follow(follower,path6())
        );
    }
    private ball[] ballPathing() {
        List<ball> ballLocations = new ArrayList<>();
        limelight.pipelineSwitch(0);
        LLResult result = limelight.getLatestResult();
        List<LLResultTypes.ColorResult> colorTargets = result.getColorResults();
        for (LLResultTypes.ColorResult colorTarget : colorTargets){
            Pose3D ballOnField = colorTarget.getTargetPoseRobotSpace();
            //idk what the midline is, but the value at the end is it so it needs to be changed to suit that
            if (follower.pose().x()+Math.cos(follower.pose().heading())*ballOnField.getPosition().x<70) {
                ballLocations.add(new ball(
                        follower.pose().x() + Math.cos(follower.pose().heading()) * ballOnField.getPosition().x,
                        follower.pose().y() + Math.sin(follower.pose().heading()) * ballOnField.getPosition().y,
                        1
                ));
            }
        }
        limelight.pipelineSwitch(1);
        LLResult result1 = limelight.getLatestResult();
        List<LLResultTypes.ColorResult> colorTargets1 = result1.getColorResults();
        for (LLResultTypes.ColorResult colorTarget : colorTargets1){
            Pose3D ballOnField = colorTarget.getTargetPoseRobotSpace();
            //idk what the midline is, but the value at the end is it so it needs to be changed to suit that
            if (follower.pose().x()+Math.cos(follower.pose().heading())*ballOnField.getPosition().x<70) {
                ballLocations.add(new ball(
                        follower.pose().x() + Math.cos(follower.pose().heading()) * ballOnField.getPosition().x,
                        follower.pose().y() + Math.sin(follower.pose().heading()) * ballOnField.getPosition().y,
                        4
                ));
            }
        }
        Pose robotCurrentPos = follower.pose();

        ball[] ballPathOrder = new ball[4];
        List<Integer> cValues = new ArrayList<>();
        for(ball b : ballLocations){
            int c = (int)
                    (Math.sqrt(Math.pow(robotCurrentPos.x()-b.x,2)+Math.pow(robotCurrentPos.y()-b.y,2))+
                    Math.sqrt(Math.pow(shootPose.x()-b.x,2)+Math.pow(shootPose.y()-b.y,2))/b.weight);
            cValues.add(c);
        }
        List<Integer> sortedCValues = new ArrayList<>(cValues);
        Collections.sort(sortedCValues);
        for(int i = 0; i<4; i++){
            ballPathOrder[i] = ballLocations.get(cValues.indexOf(sortedCValues.get(0)));
            sortedCValues.remove(0);
        }
        return ballPathOrder;
    }
    private Command gatherBalls(){
        ball[] ballPathOrder = ballPathing();

        Pose sp = poseFactory.of(follower.pose().x(), follower.pose().y(), follower.pose().heading());
        Pose ap = poseFactory.of(ballPathOrder[0].x, ballPathOrder[0].y, 0);
        Pose bp = poseFactory.of(ballPathOrder[1].x, ballPathOrder[1].y, 0);
        Pose cp = poseFactory.of(ballPathOrder[2].x, ballPathOrder[2].y, 0);
        Pose dp = poseFactory.of(ballPathOrder[3].x, ballPathOrder[3].y, 0);

        Path a = Paths.line(sp,ap);
        Path b = Paths.line(ap,bp);
        Path c = Paths.line(bp,cp);
        Path d = Paths.line(cp,dp);
        Path e = Paths.line(dp,shootPose);

        return sequential(
                follow(follower,a),
                follow(follower,b),
                follow(follower,c),
                follow(follower,d),
                follow(follower,e)
        );
    }


    public void runOpMode() {
        spinner = hardwareMap.get(DcMotorEx.class, "spinner");
        intake = hardwareMap.get(DcMotor.class, "intake");
        spinner.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.FORWARD);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcherBackplate = hardwareMap.get(ServoImplEx.class, "launcher");
        flower0 = hardwareMap.get(ServoImplEx.class, "flower0");
        flower1 = hardwareMap.get(ServoImplEx.class, "flower1");
        launcherBackplate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        flower0.setPwmRange(new PwmControl.PwmRange(500,2500));
        flower1.setPwmRange(new PwmControl.PwmRange(500,2500));

        transfer0 = hardwareMap.get(CRServoImplEx.class,"transfer0");
        transfer1 = hardwareMap.get(CRServoImplEx.class,"transfer1");
        transfer2 = hardwareMap.get(CRServoImplEx.class,"transfer2");
        launcher0 = hardwareMap.get(CRServoImplEx.class,"launcher0");
        launcher1 = hardwareMap.get(CRServoImplEx.class,"launcher1");
        transfer0.setPwmRange(new PwmControl.PwmRange(500, 2500));
        transfer1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        transfer2.setPwmRange(new PwmControl.PwmRange(500, 2500));
        launcher0.setPwmRange(new PwmControl.PwmRange(500, 2500));
        launcher1.setPwmRange(new PwmControl.PwmRange(500, 2500));

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(11);
        limelight.pipelineSwitch(0);
        limelight.start();

        double spinnerP = 18, spinnerI = 0, spinnerD = 0, spinnerF = 14;
        PIDFCoefficients pidfSpinner = new PIDFCoefficients(spinnerP, spinnerI, spinnerD, spinnerF);
        spinner.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfSpinner);

        launcherBackplate.setPosition(.65);
        flower0.setPosition(0);
        flower1.setPosition(1);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        waitForStart();


        if (opModeIsActive()){
            follower.setPose(start);
            schedule(autoRoutine());
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
            }
        }
        pedroPathingPosition.autoFinal=follower.pose();
    }

}
