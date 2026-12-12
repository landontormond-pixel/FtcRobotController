package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Blue Far Park For Misses", group = "Autonomous")
public class BlueFarParkForMisses extends LinearOpMode {

    private DcMotorEx flywheel;
    private DcMotor intake;
    private DcMotorEx transfer;
    private CRServo lLauncher;
    private CRServo rLauncher;
    private Servo flipper;
    private CRServo rIntake;
    private CRServo lIntake;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(94.6559, 132.8757, 90);
    private final Pose startLaunch1 = poseFactory.of(82.75, 132.75, 90);
    private final Pose launch1PickupStart = poseFactory.of(82.75, 132.75, 90);
    private final Pose launch1Pickup = poseFactory.of(132.75, 109.75, 90);
    private final Pose pickupCollectStart = poseFactory.of(132.75, 109.75, 90);
    private final Pose pickupCollect = poseFactory.of(133.75, 132.75, 90);
    private final Pose collectLaunch2Start = poseFactory.of(133.75, 132.75, 90);
    private final Pose collectLaunch2 = poseFactory.of(82.75, 132.75, 90);
    private final Pose launch2ParkStart = poseFactory.of(82.75, 132.75, 90);
    private final Pose launch2Park = poseFactory.of(131.75, 45.75, 180);
    private final Pose launch2ParkControl1 = poseFactory.of(123.9538, 97.69, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, startLaunch1()),
                launchBalls(1, 5.0),
                follow(follower, launch1Pickup()),
                follow(follower, pickupCollect()),
                waitMs(500),
                follow(follower, collectLaunch2()),
                launchBalls(1, 5.0),
                follow(follower, launch2Park())
        );
    }

    @Override
    public void runOpMode() {

        flywheel = hardwareMap.get(DcMotorEx.class, "Cannon");
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotorEx.class, "Intake2");
        rLauncher = hardwareMap.get(CRServo.class, "Launcher");
        lLauncher = hardwareMap.get(CRServo.class, "Launcher2");
        flipper = hardwareMap.get(Servo.class, "Flipper");
        lIntake = hardwareMap.get(CRServo.class, "LIntake");
        rIntake = hardwareMap.get(CRServo.class, "RIntake");

        rLauncher.setDirection(CRServo.Direction.FORWARD);
        lLauncher.setDirection(CRServo.Direction.REVERSE);
        rIntake.setDirection(DcMotorSimple.Direction.REVERSE);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        flipper.setPosition(0.5);
        flywheel.setVelocity(1280);
        intake.setPower(1);
        lIntake.setPower(1);
        rIntake.setPower(1);
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        flywheel.setVelocity(0);
        lLauncher.setPower(0);
        rLauncher.setPower(0);
        intake.setPower(0);
    }
    public Command launchBalls(double power, double seconds) {
        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                })
                .setExecute(() -> {
                    lLauncher.setPower(power);
                    rLauncher.setPower(power);
                    transfer.setPower(power);

                })
                .setDone(() -> {
                    return timer.seconds() >= seconds;
                })
                .setEnd(endCondition -> {
                    lLauncher.setPower(0);
                    rLauncher.setPower(0);
                    transfer.setPower(0);
                })
                .requiring(lLauncher, rLauncher, transfer);
    }

    public Path startLaunch1() {
        return Paths.line(start, startLaunch1).linear(start, startLaunch1);
    }

    public Path launch1Pickup() {
        return Paths.line(launch1PickupStart, launch1Pickup).linear(launch1PickupStart, launch1Pickup);
    }

    public Path pickupCollect() {
        return Paths.line(pickupCollectStart, pickupCollect).linear(pickupCollectStart, pickupCollect);
    }

    public Path collectLaunch2() {
        return Paths.line(collectLaunch2Start, collectLaunch2).linear(collectLaunch2Start, collectLaunch2);
    }

    public Path launch2Park() {
        return Paths.curve(launch2ParkStart, launch2ParkControl1, launch2Park).linear(launch2ParkStart, launch2Park);
    }
}
