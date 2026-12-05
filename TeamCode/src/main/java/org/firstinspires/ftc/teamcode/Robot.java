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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.VoltageSensor;

//import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.Camera;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.matrices.VectorF;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/*
 * Base class for every OpMode on this robot (teleop, auto, ...).
 * Declares the hardware device fields and fetches them from the hardware map in initHardware().
 */
public abstract class Robot extends LinearOpMode {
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
    SparkFunOTOS myOtos;
    MotorSpeedTracker shooterL_spt;
    MotorSpeedTracker shooterR_spt;
    private static final boolean USE_WEBCAM = true;
    AprilTagProcessor aprilTag;
    VisionPortal visionPortal;
    Servo turret0;
    Servo turret1;
    Servo barofnoworkyyet0;
    Servo barofnoworkyyet1;
    List<LynxModule> hubs;

    WebTelemetryStreamer webTelemetryStreamer;
    WebInterface webInterface;

    Localization localization;

    protected void initHardware() {
//        Rev9AxisImu.Parameters parameters = new Rev9AxisImu.Parameters(new Rev9AxisImuOrientationOnRobot(Rev9AxisImuOrientationOnRobot.LogoFacingDirection.UP, Rev9AxisImuOrientationOnRobot.I2cPortFacingDirection.BACKWARD));
//        imu = hardwareMap.get(Rev9AxisImu.class, "external_imu");

        Rev9AxisImu.Parameters parameters = new Rev9AxisImu.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD, RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu = hardwareMap.get(IMU.class, "imu"); // internal IMU
        imu.initialize(parameters);

        System.out.println("MAIN ACTUAL OPCODE YAY A");

        myOtos = hardwareMap.tryGet(SparkFunOTOS.class, "otos0");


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


        localization = new Localization(myOtos);
    }

    void initWebConfigStuff() {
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


        // ---

        // adjust these
        webInterface.addParameter("Kp_otos", 0.047, 0.15);
        webInterface.addParameter("Ki_otos", 0.00003, 1);
        webInterface.addParameter("Kd_otos", 0.067, 0.3);

        webInterface.addParameter("Kp_otosh", 0.01, 1);
        webInterface.addParameter("Ki_otosh", 0.00001, 1);
        webInterface.addParameter("Kd_otosh", 0.009, 1);


        webInterface.addParameter("Kp_aprilh", 0.002, 0.05);
        webInterface.addParameter("Ki_aprilh", 0.000002, 0.001);
        webInterface.addParameter("Kd_aprilh", 0.004, 0.05);

        //
        webInterface.addParameter("turretAngleRange", 0.49, 1);
//        webInterface.addParameter("turretAngleRange", 200, 2000, 0);


//        webInterface.addParameter("dbsizec", 0.3);
//        webInterface.addParameter("dbdepthc", 0.3);

        Thread webInterfaceThread = new Thread(webInterface);
        webInterfaceThread.start(); // start server

    }

    void generalWebTelemetry() {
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



        webTelemetryStreamer.sendData("otos0_x", localization.otos0Pos.x);
        webTelemetryStreamer.sendData("otos0_y", localization.otos0Pos.y);
        webTelemetryStreamer.sendData("otos0_h", localization.otos0Pos.h);

        // get voltage sensor (there are two one is on the expansion hub and this is not ideal as it does not specify which one to use)
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            webTelemetryStreamer.sendData("battery_voltage", sensor.getVoltage());
            break;
        }
    }

    protected void initAprilTag() {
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
}
