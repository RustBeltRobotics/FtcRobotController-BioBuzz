package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.lynx.LynxModule;

import java.util.ArrayList;
import java.util.Arrays;

import java.io.IOException;


@TeleOp(name = "Robot: Field Relative Mecanum Drive MAIN YAY", group = "Robot")
public class SVPUtiliserCeModeTeleop extends Robot {
    Toggler aToggler = new Toggler();
    Toggler yToggler = new Toggler();
    ElapsedTime mainLoopTimer;
    PerfTimer perftime;
    Turret turret;
    LocalizationDrive localizationDrive;
    DriveController driveController;


    @Override
    public void runOpMode() {
        perftime = new PerfTimer();

        perftime.start("init");

        initHardware();

        turret = new Turret(turret0, turret1, telemetry, webInterface);

        initWebConfigStuff();

        waitForStart();

        localizationDrive = new LocalizationDrive(localization, telemetry, webInterface, imu, frontRightDrive, frontLeftDrive, backLeftDrive, backRightDrive);

//        angles = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);

        localization.updatePosition();

        // imu is reset so this is 0
//        driveController.yawZero = 0.0 - angles.firstAngle;
//        yawZero = 0.0 - angles.firstAngle;

        initAprilTag();

        // i hate this
        aToggler.currentState = true;

        // timer to measure loop rate
        mainLoopTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);

        turret.initAprilTagSeenTimer();

        perftime.end("init");

        int loopcounter = 0;
        while (opModeIsActive()) {
            loop2(loopcounter++);
        }

        webInterface.stop();

        try {
            webTelemetryStreamer.stop();
        } catch (IOException e) {}
    }

    private double avg(double a, double b) {
        return (a + b)/2;
    }

    private double boolToDoubleBecauseItWontCast(boolean input) {
        return input ? 1.0 : 0.0;
    }

    public void loop2(int loopcounter) {
        // flush cache once
        for (LynxModule hub : hubs) hub.clearBulkCache();

        perftime.start("loop");
        telemetry.addLine("Press A to reset Yaw");
        telemetry.addLine("Hold left bumper to drive in robot relative");
        telemetry.addLine("The left joystick sets the robot direction");
        telemetry.addLine("Moving the right joystick left and right turns the robot");


        // dpad down to reset otos
        if (gamepad1.dpad_down) {
            myOtos.resetTracking();
        }

        localization.update();

        shooterL_spt.update();
        shooterR_spt.update();


        localizationDrive.updateMeasuredYaw();

        perftime.print("loop", "a");

        perftime.start("web_coefs0");

        localizationDrive.updateCoefs();

        ((DcMotorEx) shooterL).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        webInterface.getParameter("Kp_shooter"),
                        webInterface.getParameter("Ki_shooter"),
                        webInterface.getParameter("Kd_shooter"),
                        webInterface.getParameter("Kf_shooter")
                )
        );
        perftime.print("loop", "shooterL_PIDF");


        ((DcMotorEx) shooterR).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        webInterface.getParameter("Kp_shooter"),
                        webInterface.getParameter("Ki_shooter"),
                        webInterface.getParameter("Kd_shooter"),
                        webInterface.getParameter("Kf_shooter")
                )
        );
        perftime.print("loop", "shooterR_PIDF");

        turret.updateCoefs();

        perftime.end("web_coefs0");
        perftime.print("loop", "webcoefs");


        telemetry.addData("connection", imu.getConnectionInfo());

        turret.updateAprilTag(aprilTag, visionPortal);
        perftime.print("loop", "apriltag");



        if (!yToggler.currentState) {
            turret.manualControl(gamepad1);
        } else {
            turret.aprilTagAiming();
        }


        barofnoworkyyet0.setPosition((gamepad2.right_stick_x + 1) / 2);
        barofnoworkyyet1.setPosition((-gamepad2.right_stick_x + 1) / 2);

        perftime.print("loop", "turret");


        perftime.start("web_telemetry");

        // send slower to stop network getting backed up (maybe it would help if I don't flush data inside of sendData - oh wait I'm already doing that)
        if (true) {
            generalWebTelemetry();
        }

        perftime.end("web_telemetry");
        perftime.print("loop", "telem");


        // TODO: make opmode just to test every motors' current draw individually under no load

        perftime.start("drive");
        if (gamepad1.x) {
            telemetry.addLine("otosTest");
            localizationDrive.drive(0, 0, 0);
        } else {
            driveController.driveFieldRelative(-jsrc(gamepad1.left_stick_y), jsrc(gamepad1.left_stick_x), jsrc(gamepad1.right_stick_x));

            // non field relative:
            // driveController.drive(jsrc(gamepad1.left_stick_y), -jsrc(gamepad1.left_stick_x), -jsrc(gamepad1.right_stick_x));
        }


        perftime.end("drive");

        perftime.print("loop", "drive");



        yToggler.update(gamepad1.y);

        if (gamepad1.dpad_up) {
            driveController.yawZero = localization.otos0Pos.h;
        }

        aToggler.update(gamepad1.back);

        double shooter_speed = webInterface.getParameter("shooter_speed");


        int hardcoded_ticks_per_revolution = 28;

        double reversalSignal = 1 - (2 * boolToDoubleBecauseItWontCast(gamepad1.b));

        // y apirltag thign

        ((DcMotorEx) intake).setVelocity(reversalSignal * boolToDoubleBecauseItWontCast(gamepad1.left_bumper) * webInterface.getParameter("intake_speed"));
        perftime.print("loop", "intake_velocity");
        ((DcMotorEx) feeder).setVelocity(-reversalSignal * boolToDoubleBecauseItWontCast(gamepad1.a) * webInterface.getParameter("feeder_speed"));
        perftime.print("loop", "feeder_velocity");

        double shooterSpeed = boolToDoubleBecauseItWontCast(aToggler.currentState) * shooter_speed * hardcoded_ticks_per_revolution / 60.0;
        ((DcMotorEx) shooterR).setVelocity(shooterSpeed);
        perftime.print("loop", "shoterR_velocity");

        ((DcMotorEx) shooterL).setVelocity(shooterSpeed);

        perftime.print("loop", "shoterL_velocity");


        // telemetry.addData("shooter_power", webInterface.getParameter("shooter_power"));

//        gamepad2.resetEdgeDetection();
        gamepad1.resetEdgeDetection(); // used to toggle otos test thing


        // 10hz eek
        double loopTimeMs = mainLoopTimer.milliseconds();
        telemetry.addData("loop time ms: ", loopTimeMs);
        telemetry.addData("rate hz: ", 1000/loopTimeMs);
        mainLoopTimer.reset();
        telemetry.update();
        perftime.end("loop");
    }

    private double jsrc(double power) {
//        double a = 3.7;
//        double b = 0.43;
//        double a = 3.33;
//        double b = 0.35;

        double a = 5.1;
        double b = 0.25;

        return (Math.signum(power)*Math.pow(Math.abs(power), a) + (power * b)) / (1 + b);
    }
}
