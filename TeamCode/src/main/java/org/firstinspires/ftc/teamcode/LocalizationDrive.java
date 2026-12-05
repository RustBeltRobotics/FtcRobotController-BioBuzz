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

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class LocalizationDrive {
    Localization localization;
    Telemetry telemetry;
    WebInterface webInterface;
    DriveController driveController;
    PIDController otosXController;
    PIDController otosYController;
    PIDController otosRotationController;

    public LocalizationDrive(Localization localization, Telemetry telemetry, WebInterface webInterface, IMU imu, DcMotor frontRightDrive, DcMotor frontLeftDrive, DcMotor backLeftDrive, DcMotor backRightDrive) {
        this.localization = localization;
        this.telemetry = telemetry;
        this.webInterface = webInterface;

        // do not adjust these
        otosXController = new PIDController(0.0, 0.0, 0.0);
        otosYController = new PIDController(0.0, 0.0, 0.0);
        otosRotationController = new PIDController(0.0, 0.0, 0.0);

        driveController = new DriveController(imu, frontRightDrive, frontLeftDrive, backLeftDrive, backRightDrive, new PIDController(0.02, 0.001, 0.001));//new PIDController(0.0, 0.0, 0.0));
        driveController.init();
    }

    public void updateMeasuredYaw() {
        driveController.setMeasuredYaw(localization.otos0Pos.h);
    }

    public void updateCoefs() {
        driveController.drivingPID.setCoefs(
                webInterface.getParameter("Kp_drive"),
                webInterface.getParameter("Ki_drive"),
                webInterface.getParameter("Kd_drive")
        );

//        driveController.drivingPID.deadbandSizeCoef = webInterface.getParameter("dbsizec");
//        driveController.drivingPID.deadbandDepthCoef = webInterface.getParameter("dbdepthc");

//        driveController.drivingPID.setDeadbandStuff(webInterface.getParameter("dbsizec"), webInterface.getParameter("dbdepthc"));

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
    }

    public void drive(Gamepad gamepad1) {
        if (gamepad1.x) {
            telemetry.addLine("otosTest");

            // todo: use settable target
            otosXController.setTarget(0);
            otosYController.setTarget(0);
            otosRotationController.setTarget(0);

            double xSignal = otosXController.loop(localization.otos0Pos.x);
            double ySignal = otosYController.loop(localization.otos0Pos.y);
            double rotationSignal = otosRotationController.loop(localization.otos0Pos.h);

//            webTelemetryStreamer.sendData("xSignal", xSignal);
//            webTelemetryStreamer.sendData("ySignal", ySignal);
//            webTelemetryStreamer.sendData("rotationSignal", rotationSignal);

            driveController.driveFieldRelative(ySignal, xSignal, -rotationSignal);
        } else {
            driveController.driveFieldRelative(-jsrc(gamepad1.left_stick_y), jsrc(gamepad1.left_stick_x), jsrc(gamepad1.right_stick_x));
//            driveController.drive(jsrc(gamepad1.left_stick_y), -jsrc(gamepad1.left_stick_x), -jsrc(gamepad1.right_stick_x));
        }
    }

    public void updateYawZero(Gamepad gamepad1) {
        if (gamepad1.dpad_up) {
            driveController.yawZero = localization.otos0Pos.h;
        }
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
