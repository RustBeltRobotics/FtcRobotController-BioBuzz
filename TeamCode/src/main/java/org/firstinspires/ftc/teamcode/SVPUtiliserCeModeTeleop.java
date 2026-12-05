/* Copyright (c) 2025 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.Rev9AxisImu;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import com.qualcomm.robotcore.hardware.IMU;

import com.qualcomm.robotcore.hardware.Servo;


import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.lynx.LynxModule;


//import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.Camera;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.matrices.VectorF;



import java.util.ArrayList;
import java.util.Arrays;

import java.io.IOException;
import java.util.Locale;

import java.util.List;


/*
 * This OpMode illustrates how to program your robot to drive field relative.  This means
 * that the robot drives the direction you push the joystick regardless of the current orientation
 * of the robot.
 *
 * This OpMode assumes that you have four mecanum wheels each on its own motor named:
 *   front_left_motor, front_right_motor, back_left_motor, back_right_motor
 *
 *   and that the left motors are flipped such that when they turn clockwise the wheel moves backwards
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 *
 */
@TeleOp(name = "Robot: Field Relative Mecanum Drive MAIN YAY", group = "Robot")
public class SVPUtiliserCeModeTeleop extends LinearOpMode {
    // This declares the four motors needed
    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;
    DcMotor shooterL;
    DcMotor intake;
    DcMotor feeder;
    DcMotor shooterR;
    // Rev9AxisImu imu;
    IMU imu;
    // Orientation angles
    SparkFunOTOS.Pose2D otos0Pos;
    WebTelemetryStreamer webTelemetryStreamer;
    WebInterface webInterface;
    Toggler aToggler = new Toggler();
    Toggler yToggler = new Toggler();
    DriveController driveController;
    SparkFunOTOS myOtos;
    PIDController otosXController;
    PIDController otosYController;
    PIDController otosRotationController;
    PIDController apriltagRotationController;
    MotorSpeedTracker shooterL_spt;
    MotorSpeedTracker shooterR_spt;
    private static final boolean USE_WEBCAM = true;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    Servo turret0;
    Servo turret1;
    Servo barofnoworkyyet0;
    Servo barofnoworkyyet1;
    ElapsedTime mainLoopTimer;
    PerfTimer perftime;
    List<LynxModule> hubs;
    double turretAngle;
    boolean turretResetReleaseRequiredL;
    boolean turretResetReleaseRequiredR;
    double apriltagrollhorribletesting;
    boolean sawapriltagthing = false;
    ElapsedTime aprilTagSeenTimer;

    @Override
    public void runOpMode() {
        perftime = new PerfTimer();

        perftime.start("init");

//        Rev9AxisImu.Parameters parameters = new Rev9AxisImu.Parameters(new Rev9AxisImuOrientationOnRobot(Rev9AxisImuOrientationOnRobot.LogoFacingDirection.UP, Rev9AxisImuOrientationOnRobot.I2cPortFacingDirection.BACKWARD));
//        imu = hardwareMap.get(Rev9AxisImu.class, "external_imu");

        Rev9AxisImu.Parameters parameters = new Rev9AxisImu.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD, RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu = hardwareMap.get(IMU.class, "imu"); // internal IMU
        imu.initialize(parameters);

        System.out.println("MAIN ACTUAL OPCODE YAY A");

        myOtos = hardwareMap.tryGet(SparkFunOTOS.class, "otos0");

        System.out.println("calibrating otos IMU");
        myOtos.calibrateImu();
        myOtos.resetTracking();

        myOtos.setLinearUnit(DistanceUnit.INCH);
        myOtos.setAngularUnit(AngleUnit.DEGREES);

        myOtos.setOffset(new SparkFunOTOS.Pose2D(-6, 2, 0));


        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");

        shooterL = hardwareMap.get(DcMotor.class, "shooterL");
        shooterR = hardwareMap.get(DcMotor.class, "shooterR");
        intake = hardwareMap.get(DcMotor.class, "intake");
        feeder = hardwareMap.get(DcMotor.class, "feeder");

        turret0 = hardwareMap.get(Servo.class, "turret0");
        turret1 = hardwareMap.get(Servo.class, "turret1");

        barofnoworkyyet0 = hardwareMap.get(Servo.class, "barofnoworkyyet0");
        barofnoworkyyet1 = hardwareMap.get(Servo.class, "barofnoworkyyet1");

        // caching
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        shooterL_spt = new MotorSpeedTracker(shooterL, 28);
        shooterR_spt = new MotorSpeedTracker(shooterR, 28);

        webTelemetryStreamer = new WebTelemetryStreamer(8886);
        webTelemetryStreamer.setChannels(new ArrayList<String>(Arrays.asList("shooterR_speed", "shooterR_current", "shooterL_speed", "shooterL_current", "intake_speed", "intake_current", "feeder_speed", "feeder_current", "SPshooter_speed", "SPfeeder_speed", "SPintake_speed", "battery_voltage", "otos0_x", "otos0_y", "otos0_h", "shooterL_speed_eec", "shooterR_speed_eec", "speed_backleft", "speed_backright", "speed_frontleft", "speed_frontright")));
        Thread webTelemetryStreamerThread = new Thread(webTelemetryStreamer);
        webTelemetryStreamerThread.start(); // start server

        webInterface = new WebInterface(8885);
        // webInterface.addParameter("shooter_power", 0.6);
        // webInterface.addParameter("feeder_power", 0.6); //0.4

        webInterface.addParameter("shooter_speed", 3181, 5000);
        webInterface.addParameter("feeder_speed", 2500, 4000);
        webInterface.addParameter("intake_speed", 2500, 5000);

        webInterface.addParameter("Kp_drive", 0.01);
        webInterface.addParameter("Ki_drive", 0.00);
        webInterface.addParameter("Kd_drive", 0.00);



        PIDFCoefficients defaults_shooter =((DcMotorEx) shooterL).getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);

        defaults_shooter.p = 62.5; // set default
        defaults_shooter.i = 3;
        defaults_shooter.f = 24.6;

        webInterface.addParameter("Kp_shooter", defaults_shooter.p);
        webInterface.addParameter("Ki_shooter", defaults_shooter.i);
        webInterface.addParameter("Kd_shooter", defaults_shooter.d);
        webInterface.addParameter("Kf_shooter", defaults_shooter.f);


        // do not adjust these
        otosXController = new PIDController(0.0, 0.0, 0.0);
        otosYController = new PIDController(0.0, 0.0, 0.0);
        otosRotationController = new PIDController(0.0, 0.0, 0.0);


        apriltagRotationController = new PIDController(0.0, 0.0, 0.0);

        // ---

        // adjust these
        webInterface.addParameter("Kp_otos", 0.08, 1);
        webInterface.addParameter("Ki_otos", 0.00003, 1);
        webInterface.addParameter("Kd_otos", 0.125, 1);

        webInterface.addParameter("Kp_otosh", 0.01, 1);
        webInterface.addParameter("Ki_otosh", 0.00001, 1);
        webInterface.addParameter("Kd_otosh", 0.009, 1);


        webInterface.addParameter("Kp_aprilh", 0.002, 1);
        webInterface.addParameter("Ki_aprilh", 0.000002, 1);
        webInterface.addParameter("Kd_aprilh", 0.004, 1);

        //
        webInterface.addParameter("turretAngleRange", 0.49, 1);
//        webInterface.addParameter("turretAngleRange", 200, 2000, 0);


//        webInterface.addParameter("dbsizec", 0.3);
//        webInterface.addParameter("dbdepthc", 0.3);

        Thread webInterfaceThread = new Thread(webInterface);
        webInterfaceThread.start(); // start server


        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        feeder.setDirection(DcMotor.Direction.REVERSE);
//        feeder.setDirection(DcMotor.Direction.FORWARD);
        feeder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterR.setDirection(DcMotor.Direction.FORWARD);
        shooterR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterL.setDirection(DcMotor.Direction.REVERSE);
        shooterL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


//        imu = hardwareMap.get(IMU.class, "imu");
        // This needs to be changed to match the orientation on your robot
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;


        waitForStart();

        driveController = new DriveController(imu, frontRightDrive, frontLeftDrive, backLeftDrive, backRightDrive, new PIDController(0.02, 0.001, 0.001));//new PIDController(0.0, 0.0, 0.0));
        driveController.init();

//        angles = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);



        otos0Pos = myOtos.getPosition();

        // imu is reset so this is 0
//        driveController.yawZero = 0.0 - angles.firstAngle;
//        yawZero = 0.0 - angles.firstAngle;

        initAprilTag();

        // i hate this
        aToggler.currentState = true;

        // timer to measure loop rate
        mainLoopTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);

        aprilTagSeenTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);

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

//        boolean doingOtosTest = gamepad1.back;

        // dpad down to reset otos
        if (gamepad1.dpad_down) {
            myOtos.resetTracking();
        }

        otos0Pos = myOtos.getPosition();

        shooterL_spt.update();
        shooterR_spt.update();


        driveController.setMeasuredYaw(otos0Pos.h);

        perftime.print("loop", "a");

        perftime.start("web_coefs0");

        driveController.drivingPID.setCoefs(
                webInterface.getParameter("Kp_drive"),
                webInterface.getParameter("Ki_drive"),
                webInterface.getParameter("Kd_drive")
        );

//        driveController.drivingPID.deadbandSizeCoef = webInterface.getParameter("dbsizec");
//        driveController.drivingPID.deadbandDepthCoef = webInterface.getParameter("dbdepthc");

//        driveController.drivingPID.setDeadbandStuff(webInterface.getParameter("dbsizec"), webInterface.getParameter("dbdepthc"));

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


        otosXController.setCoefs(
                webInterface.getParameter("Kp_otos"),
                webInterface.getParameter("Ki_otos"),
                webInterface.getParameter("Kd_otos")
        );

        otosYController.setCoefs(
                webInterface.getParameter("Kp_otos"),
                webInterface.getParameter("Ki_otos"),
                webInterface.getParameter("Kd_otos")
        );

        otosRotationController.setCoefs(
                webInterface.getParameter("Kp_otosh"),
                webInterface.getParameter("Ki_otosh"),
                webInterface.getParameter("Kd_otosh")
        );

        apriltagRotationController.setCoefs(
                webInterface.getParameter("Kp_aprilh"),
                webInterface.getParameter("Ki_aprilh"),
                webInterface.getParameter("Kd_aprilh")
        );

        perftime.end("web_coefs0");
        perftime.print("loop", "webcoefs");


        telemetry.addData("connection", imu.getConnectionInfo());

        sawapriltagthing = false;
        if (aprilTag != null) {
            List<AprilTagDetection> currentDetections = aprilTag.getDetections();
            telemetry.addData("# AprilTags Detected", currentDetections.size());
            telemetry.addData("FPS: ", visionPortal.getFps());

            double closestRange = 9999;
            for (AprilTagDetection detection : currentDetections) {
                if (detection instanceof AprilTagClusterDetection) {
                    if (detection.ftcPose != null) {
                        if (detection.ftcPose.range < closestRange) {
                            closestRange = detection.ftcPose.range;
                            apriltagrollhorribletesting = detection.ftcPose.bearing;
                            sawapriltagthing = true;
                            aprilTagSeenTimer.reset();
                        }
                    }
                }
            }

            for (AprilTagDetection detection : currentDetections) {

                if (detection instanceof AprilTagSingleDetection) {

                    AprilTagSingleDetection single =
                            (AprilTagSingleDetection) detection;

                    telemetry.addData("Type", "Single Tag");
                    telemetry.addData("ID", single.id);

                    if (single.metadata != null) {
                        telemetry.addData("Name", single.metadata.name);
                    }

                } else if (detection instanceof AprilTagClusterDetection) {

                    AprilTagClusterDetection cluster =
                            (AprilTagClusterDetection) detection;

                    telemetry.addData("Type", "Cluster");
                    telemetry.addData("Cluster Name", cluster.metadata.name);
                    telemetry.addData("Visible", "%d%%",
                            cluster.percentClusterFound);

                }

                if (detection.ftcPose != null) {
                    telemetry.addData("Range (in)", "%.1f",
                            detection.ftcPose.range);
                    telemetry.addData("Bearing", "%.1f",
                            detection.ftcPose.bearing);
                    telemetry.addData("Roll", "%.1f",
                            detection.ftcPose.roll);

//                    if (!sawapriltagthing) { // only use first one
//                        apriltagrollhorribletesting = detection.ftcPose.bearing;
//                        sawapriltagthing = true;
//                        aprilTagSeenTimer.reset();
//                    }

                }

                telemetry.addLine("------------------");
            }

        }
        perftime.print("loop", "apriltag");



        if (!yToggler.currentState) {
            // turret
//            double in_value = gamepad1.right_stick_y;

            double in_value = gamepad1.right_trigger - gamepad1.left_trigger;

            boolean r = gamepad1.right_trigger > 0.3;
            boolean l = gamepad1.left_trigger > 0.3;

            if (r && l) {
                // reset
                turretAngle = 0;
                turretResetReleaseRequiredL = true;
                turretResetReleaseRequiredR = true;
            } else if (turretResetReleaseRequiredL || turretResetReleaseRequiredR) {
                if (!r) {
                    turretResetReleaseRequiredR = false;
                }
                if (!l) {
                    turretResetReleaseRequiredL = false;
                }
            } else {
                turretAngle += 0.4 * in_value;
                double limit = webInterface.getParameter("turretAngleRange");
                if (turretAngle > limit) {
                    turretAngle = limit;
                } else if (turretAngle < -limit) {
                    turretAngle = -limit;
                }
            }

//            double a = (double) (webInterface.getParameter("turretAngleRange") * in_value);
            turret0.setPosition((turretAngle + 1) / 2);
            turret1.setPosition((turretAngle + 1) / 2);
        } else {
            telemetry.addLine("apriltag aiming");
            if (aprilTagSeenTimer.milliseconds() < 1000) {
                apriltagRotationController.setTarget(0); // 300 pixels

                double rotationSignal = apriltagRotationController.loop(apriltagrollhorribletesting);

                turretAngle += rotationSignal;

                double mx = webInterface.getParameter("turretAngleRange");
                if (turretAngle > mx) {
                    turretAngle = mx;
                }
                if (turretAngle < -mx) {
                    turretAngle = -mx;
                }
            } else {
                turretAngle = 0;
            }
            telemetry.addData("turretAngle tgt", turretAngle);
            turret0.setPosition((turretAngle + 1) / 2);
            turret1.setPosition((turretAngle + 1) / 2);
        }

        barofnoworkyyet0.setPosition((gamepad2.right_stick_x + 1) / 2);
        barofnoworkyyet1.setPosition((-gamepad2.right_stick_x + 1) / 2);

        perftime.print("loop", "turret");


        perftime.start("web_telemetry");

        // send slower to stop network getting backed up (maybe it would help if I don't flush data inside of sendData - oh wait I'm already doing that)
        if (true) {
            double horrible_coefficient = 20;

            webTelemetryStreamer.sendData("shooterL_current", ((DcMotorEx) shooterL).getCurrent(CurrentUnit.MILLIAMPS) / 1000);
            webTelemetryStreamer.sendData("shooterL_speed", horrible_coefficient * ((DcMotorEx) shooterL).getVelocity(AngleUnit.DEGREES) / 6.0);

            webTelemetryStreamer.sendData("shooterR_current", ((DcMotorEx) shooterR).getCurrent(CurrentUnit.MILLIAMPS) / 1000);
            webTelemetryStreamer.sendData("shooterR_speed", horrible_coefficient * ((DcMotorEx) shooterR).getVelocity(AngleUnit.DEGREES) / 6.0);

            webTelemetryStreamer.sendData("feeder_current", ((DcMotorEx) feeder).getCurrent(CurrentUnit.MILLIAMPS) / 1000);
            webTelemetryStreamer.sendData("feeder_speed", horrible_coefficient * ((DcMotorEx) feeder).getVelocity(AngleUnit.DEGREES) / 6.0);

            webTelemetryStreamer.sendData("intake_current", ((DcMotorEx) intake).getCurrent(CurrentUnit.MILLIAMPS) / 1000);
            webTelemetryStreamer.sendData("intake_speed", horrible_coefficient * ((DcMotorEx) intake).getVelocity(AngleUnit.DEGREES) / 6.0);

            webTelemetryStreamer.sendData("SPintake_speed", webInterface.getParameter("intake_speed"));
            webTelemetryStreamer.sendData("SPshooter_speed", webInterface.getParameter("shooter_speed"));
            webTelemetryStreamer.sendData("SPfeeder_speed", webInterface.getParameter("feeder_speed"));

            // from elapsed encoder count (motorspeedtracker)
            webTelemetryStreamer.sendData("shooterL_speed_eec", shooterL_spt.rpm());
            webTelemetryStreamer.sendData("shooterR_speed_eec", shooterR_spt.rpm());

            webTelemetryStreamer.sendData("speed_backleft", horrible_coefficient * ((DcMotorEx) backLeftDrive).getVelocity(AngleUnit.DEGREES) / 6.0);
            webTelemetryStreamer.sendData("speed_backright", horrible_coefficient * ((DcMotorEx) backRightDrive).getVelocity(AngleUnit.DEGREES) / 6.0);
            webTelemetryStreamer.sendData("speed_frontleft", horrible_coefficient * ((DcMotorEx) frontLeftDrive).getVelocity(AngleUnit.DEGREES) / 6.0);
            webTelemetryStreamer.sendData("speed_frontright", horrible_coefficient * ((DcMotorEx) frontRightDrive).getVelocity(AngleUnit.DEGREES) / 6.0);


            webTelemetryStreamer.sendUpdateFrame();



            webTelemetryStreamer.sendData("otos0_x", otos0Pos.x);
            webTelemetryStreamer.sendData("otos0_y", otos0Pos.y);
            webTelemetryStreamer.sendData("otos0_h", otos0Pos.h);

            // get voltage sensor (there are two one is on the expansion hub and this is not ideal as it does not specify which one to use)
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                webTelemetryStreamer.sendData("battery_voltage", sensor.getVoltage());
                break;
            }
        }

        perftime.end("web_telemetry");
        perftime.print("loop", "telem");


        // TODO: make opmode just to test every motors' current draw individually under no load

        perftime.start("drive");
        if (gamepad1.x) {
            telemetry.addLine("otosTest");

            // todo: use settable target
            otosXController.setTarget(0);
            otosYController.setTarget(0);
            otosRotationController.setTarget(0);

            double xSignal = otosXController.loop(otos0Pos.x);
            double ySignal = otosYController.loop(otos0Pos.y);
            double rotationSignal = otosRotationController.loop(otos0Pos.h);

//            webTelemetryStreamer.sendData("xSignal", xSignal);
//            webTelemetryStreamer.sendData("ySignal", ySignal);
//            webTelemetryStreamer.sendData("rotationSignal", rotationSignal);

            driveController.driveFieldRelative(ySignal, xSignal, -rotationSignal);
        } else {
            driveController.driveFieldRelative(-jsrc(gamepad1.left_stick_y), jsrc(gamepad1.left_stick_x), jsrc(gamepad1.right_stick_x));
//            driveController.drive(jsrc(gamepad1.left_stick_y), -jsrc(gamepad1.left_stick_x), -jsrc(gamepad1.right_stick_x));
        }
        perftime.end("drive");

        perftime.print("loop", "drive");



        yToggler.update(gamepad1.y);


        if (gamepad1.dpad_up) {
            driveController.yawZero = otos0Pos.h;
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

    private void initAprilTag() {
//        AprilTagLibrary.Builder myLibraryBuilder = new AprilTagLibrary.Builder();
//        myLibraryBuilder.addTag(21, "21", 6.5, DistanceUnit.INCH);
//        myLibraryBuilder.addTag(24, "24", 6.5, DistanceUnit.INCH);
//        myLibraryBuilder.addTag(11, "11", 6.5, DistanceUnit.INCH);
//        myLibraryBuilder.addTag(19, "21", 6.5, DistanceUnit.INCH);
//        myLibraryBuilder.addTag(20, "24", 6.5, DistanceUnit.INCH);
//
//        AprilTagLibrary myCustomLibrary = myLibraryBuilder.build();
//        aprilTag = new AprilTagProcessor.Builder().setTagLibrary(myCustomLibrary).build();

        AprilTagProcessor aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(
                        AprilTagGameDatabase.getBioBuzzTagLibrary()
                )
                .build();

        this.aprilTag = aprilTag;


        VisionPortal.Builder builder = new VisionPortal.Builder();
        if (USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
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
