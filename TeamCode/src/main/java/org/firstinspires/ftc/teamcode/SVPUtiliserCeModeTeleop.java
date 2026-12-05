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
    Toggler aToggler = new Toggler();
    Toggler yToggler = new Toggler();
    ElapsedTime mainLoopTimer;
    PerfTimer perftime;
    Turret turret;
    LocalizationDrive localizationDrive;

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
            generalWebTelemetry();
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
