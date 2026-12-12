package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends OpMode {

    // Motors
    DcMotor LFDrive;
    DcMotor RFDrive;
    DcMotor LBDrive;
    DcMotor RBDrive;
    DcMotor intake;
    DcMotor transfer;

    //Encoded motors
    DcMotorEx flywheel;

    //Continuous rotation servos
    CRServo lIntake;
    CRServo rIntake;
    CRServo rLauncher;
    CRServo lLauncher;

    //Servos
    Servo flipper;

    //Motor/servo variables
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    double flywheelVelocity = 1300;
    double intakePower;

    // Flipper toggle variables
    boolean flipperToggleState = false; // false = position 0, true = position 1
    boolean flipperLastButtonState = false; // tracks previous B button state

    // Code to run ONCE when the driver hits init
    @Override
    public void init() {

        // Motor config names
        LFDrive = hardwareMap.get(DcMotorEx.class, "FLDrive");
        RFDrive = hardwareMap.get(DcMotorEx.class, "FRDrive");
        LBDrive = hardwareMap.get(DcMotorEx.class, "BLDrive");
        RBDrive = hardwareMap.get(DcMotorEx.class, "BRDrive");
        intake = hardwareMap.get(DcMotorEx.class, "Intake");
        transfer = hardwareMap.get(DcMotorEx.class, "Intake2");
        flywheel = hardwareMap.get(DcMotorEx.class, "Cannon");

        // Continuous rotation servo config names
        rLauncher = hardwareMap.get(CRServo.class, "Launcher");
        lLauncher = hardwareMap.get(CRServo.class, "Launcher2");
        lIntake = hardwareMap.get(CRServo.class, "LIntake");
        rIntake = hardwareMap.get(CRServo.class, "RIntake");

        // Servo config names
        flipper = hardwareMap.get(Servo.class, "Flipper");

        LFDrive.setDirection(DcMotorEx.Direction.REVERSE);
        RFDrive.setDirection(DcMotorEx.Direction.FORWARD);
        LBDrive.setDirection(DcMotorEx.Direction.REVERSE);
        RBDrive.setDirection(DcMotorEx.Direction.FORWARD);

        lLauncher.setDirection(DcMotorSimple.Direction.REVERSE);
        rIntake.setDirection(DcMotorSimple.Direction.REVERSE);
        flipper.setDirection(Servo.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        LFDrive.setZeroPowerBehavior(BRAKE);
        RFDrive.setZeroPowerBehavior(BRAKE);
        LBDrive.setZeroPowerBehavior(BRAKE);
        RBDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        lIntake.setPower(0);
        rIntake.setPower(0);

        telemetry.addData("Status", "Initialized");
    }
    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        flipper.setPosition(0.5);
    }

    @Override
    public void loop() {
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        toggleFlipper(gamepad1.b);
        changeFlywheelVelocity(100);
        setMotors();
        telemetry();
    }

    @Override
    public void stop() {
        LFDrive.setPower(0);
        RFDrive.setPower(0);
        LBDrive.setPower(0);
        RBDrive.setPower(0);

        intake.setPower(0);
        flywheel.setPower(0);

        lIntake.setPower(0);
        rIntake.setPower(0);
        transfer.setPower(0);
        rLauncher.setPower(0);

        flipper.setPosition(0.5);
    }

    void toggleFlipper(boolean currentButtonState) {

        if (currentButtonState && !flipperLastButtonState) {
            flipperToggleState = !flipperToggleState;
            flipper.setPosition(flipperToggleState ? 0.98 : 0.5);
        }

        flipperLastButtonState = currentButtonState;
    }
    void mecanumDrive(double forward, double strafe, double rotate){

        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);

        leftFrontPower = (forward + strafe + rotate) / denominator;
        rightFrontPower = (forward - strafe - rotate) / denominator;
        leftBackPower = (forward - strafe + rotate) / denominator;
        rightBackPower = (forward + strafe - rotate) / denominator;

        LFDrive.setPower(leftFrontPower);
        RFDrive.setPower(rightFrontPower);
        LBDrive.setPower(leftBackPower);
        RBDrive.setPower(rightBackPower);

    }

    void intake() {

    }

    void changeFlywheelVelocity(int change) {
        if (gamepad1.leftBumperWasPressed()) {
            flywheelVelocity -= change;
        } else if (gamepad1.rightBumperWasPressed()) {
            flywheelVelocity += change;
        }

        if (flywheelVelocity > 2500) {
            flywheelVelocity = 2500;
        } else if (flywheelVelocity < 1000) {
            flywheelVelocity = 1000;
        }
    }

    void setMotors() {
        if (gamepad1.x) {
            intake.setPower(-1);
            lIntake.setPower(-1);
            rIntake.setPower(-1);
            rLauncher.setPower(-1);
            lLauncher.setPower(-1);
            transfer.setPower(-1);
            flywheel.setVelocity(flywheelVelocity);
        } else {
            intake.setPower(1);
            lIntake.setPower(1);
            rIntake.setPower(1);
            transfer.setPower(gamepad1.right_trigger);
            rLauncher.setPower(gamepad1.left_trigger);
            lLauncher.setPower(gamepad1.left_trigger);
            flywheel.setVelocity(flywheelVelocity);
        }
    }

    void telemetry() {
        telemetry.addData("Target Velocity", flywheelVelocity);
        telemetry.addData("Actual Velocity", flywheel.getVelocity());
        telemetry.addData("LF", leftFrontPower);
        telemetry.addData("RF", rightFrontPower);
        telemetry.addData("LB", leftBackPower);
        telemetry.addData("RB", rightBackPower);
        telemetry.addData("Flipper", flipper.getPosition());
        telemetry.addData("Intake", intake.getPower());
        telemetry.addData("Transfer", transfer.getPower());
        telemetry.addData("Right Launcher", rLauncher.getPower());
        telemetry.addData("Left Launcher", lLauncher.getPower());
        telemetry.addData("Flipper Pos", flipper.getPosition());

        telemetry.update();
    }
}