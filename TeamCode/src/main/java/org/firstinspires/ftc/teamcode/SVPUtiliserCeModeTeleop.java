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
public class SVPUtiliserCeModeTeleop extends Robot {
    WebTelemetryStreamer webTelemetryStreamer;
    WebInterface webInterface;
    Toggler aToggler = new Toggler();
    Toggler yToggler = new Toggler();
    ElapsedTime mainLoopTimer;
    PerfTimer perftime;
    Turret turret;
    Localization localization;
    LocalizationDrive localizationDrive;

    @Override
    public void runOpMode() {
        perftime = new PerfTimer();

        perftime.start("init");

        initHardware();

        localization = new Localization(myOtos);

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


        turret = new Turret(turret0, turret1, telemetry, webInterface);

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

        localization.update(gamepad1);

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

        perftime.end("web_telemetry");
        perftime.print("loop", "telem");


        // TODO: make opmode just to test every motors' current draw individually under no load

        perftime.start("drive");
        localizationDrive.drive(gamepad1);
        perftime.end("drive");

        perftime.print("loop", "drive");



        yToggler.update(gamepad1.y);


        localizationDrive.updateYawZero(gamepad1);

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
}
