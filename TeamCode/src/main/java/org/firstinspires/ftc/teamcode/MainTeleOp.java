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
    DcMotor Intake;
    DcMotor transfer;

    //Encoded motors
    DcMotorEx flywheel;

    //Continuous rotation servos
    CRServo LIntake;
    CRServo RIntake;
    CRServo rlauncher;
    CRServo llauncher2;

    //Servos
    Servo Flipper;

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
        Intake = hardwareMap.get(DcMotorEx.class, "Intake");
        transfer = hardwareMap.get(DcMotorEx.class, "Intake2");
        flywheel = hardwareMap.get(DcMotorEx.class, "Cannon");

        // Continuous rotation servo config names
        rlauncher = hardwareMap.get(CRServo.class, "Launcher");
        llauncher2 = hardwareMap.get(CRServo.class, "Launcher2");
        LIntake = hardwareMap.get(CRServo.class, "LIntake");
        RIntake = hardwareMap.get(CRServo.class, "RIntake");

        // Servo config names
        Flipper = hardwareMap.get(Servo.class, "Flipper");

        LFDrive.setDirection(DcMotorEx.Direction.REVERSE);
        RFDrive.setDirection(DcMotorEx.Direction.FORWARD);
        LBDrive.setDirection(DcMotorEx.Direction.REVERSE);
        RBDrive.setDirection(DcMotorEx.Direction.FORWARD);

        llauncher2.setDirection(DcMotorSimple.Direction.REVERSE);
        RIntake.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        LFDrive.setZeroPowerBehavior(BRAKE);
        RFDrive.setZeroPowerBehavior(BRAKE);
        LBDrive.setZeroPowerBehavior(BRAKE);
        RBDrive.setZeroPowerBehavior(BRAKE);
        Intake.setZeroPowerBehavior(BRAKE);

        LIntake.setPower(0);
        RIntake.setPower(0);

        telemetry.addData("Status", "Initialized");
    }
    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        Flipper.setPosition(0);
    }

    @Override
    public void loop() {

        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        intake();
        toggleFlipper(gamepad1.b);
        if (gamepad1.x) {
            intakePower = -1;
        } else {
            intakePower = 1;
        }


        if (gamepad1.leftBumperWasPressed()) {
            flywheelVelocity -= 100;
        } else if (gamepad1.rightBumperWasPressed()) {
            flywheelVelocity += 100;
        }

        // Limit velocity
        if (flywheelVelocity > 2500) {
            flywheelVelocity = 2500;
        } else if (flywheelVelocity < 1000) {
            flywheelVelocity = 1000;
        }

        transfer.setPower(gamepad1.right_trigger - gamepad1.left_trigger);
        rlauncher.setPower(gamepad1.right_trigger - gamepad1.left_trigger);
        llauncher2.setPower(gamepad1.right_trigger - gamepad1.left_trigger);
        flywheel.setVelocity(flywheelVelocity);

        telemetry.addData("Target Velocity", flywheelVelocity);
        telemetry.addData("Actual Velocity", flywheel.getVelocity());
        telemetry.addData("LF", leftFrontPower);
        telemetry.addData("RF", rightFrontPower);
        telemetry.addData("LB", leftBackPower);
        telemetry.addData("RB", rightBackPower);
        telemetry.addData("Flipper", Flipper.getPosition());
        telemetry.addData("Intake", Intake.getPower());
        telemetry.addData("Intake 2", transfer.getPower());
        telemetry.update();
    }


    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        LFDrive.setPower(0);
        RFDrive.setPower(0);
        LBDrive.setPower(0);
        RBDrive.setPower(0);

        Intake.setPower(0);
        flywheel.setPower(0);

        LIntake.setPower(0);
        RIntake.setPower(0);
        transfer.setPower(0);
        rlauncher.setPower(0);
    }

    void toggleFlipper(boolean currentButtonState) {

        if (currentButtonState && !flipperLastButtonState) {
            flipperToggleState = !flipperToggleState;
            Flipper.setPosition(flipperToggleState ? 0.43 : 0.0);
        }

        flipperLastButtonState = currentButtonState;
        // end of toggle the flipper

    }
    void mecanumDrive(double forward, double strafe, double rotate){

        /* the denominator is the largest motor power (absolute value) or 1
         * This ensures all the powers maintain the same ratio,
         * but only if at least one is out of the range [-1, 1]
         */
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
        if (gamepad1.x) {
            Intake.setPower(-1);
            LIntake.setPower(-1);
            RIntake.setPower(-1);
        } else {
            Intake.setPower(1);
            LIntake.setPower(1);
            RIntake.setPower(1);
        }
    }
}