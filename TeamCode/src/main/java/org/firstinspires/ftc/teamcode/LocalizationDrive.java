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

    double speedLimit; // in inches per tick (ew fix this)

    public LocalizationDrive(Localization localization, Telemetry telemetry, WebInterface webInterface, IMU imu, DcMotor frontRightDrive, DcMotor frontLeftDrive, DcMotor backLeftDrive, DcMotor backRightDrive) {
        this.localization = localization;
        this.telemetry = telemetry;
        this.webInterface = webInterface;
        this.speedLimit = 9999;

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

    public void drive(double x, double y, double h) {
        telemetry.addLine("otosTest");

        otosXController.setTarget(x);
        otosYController.setTarget(y);
        otosRotationController.setTarget(h);

        double xSignal = otosXController.loop(localization.otos0Pos.x);
        double ySignal = otosYController.loop(localization.otos0Pos.y);
        double rotationSignal = otosRotationController.loop(localization.unwrappedRotation);

        // probably should handle in driveFieldRelative instead but whatever
        double xyMag = Math.sqrt(xSignal * xSignal + ySignal * ySignal);
        double xyMag2 = xyMag;

        // todo: change to inches per second
        if (xyMag2 > speedLimit) {
            xyMag2 = speedLimit;
        }

        double xSig2 = (xSignal/xyMag) * xyMag2;
        double ySig2 = (ySignal/xyMag) * xyMag2;


        driveController.driveFieldRelative(ySig2, xSig2, -rotationSignal);
    }
}
