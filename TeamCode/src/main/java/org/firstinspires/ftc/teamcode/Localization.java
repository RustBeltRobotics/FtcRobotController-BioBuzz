package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import com.qualcomm.robotcore.hardware.Gamepad;

public class Localization {
    // Orientation angles
    SparkFunOTOS.Pose2D otos0Pos;
    SparkFunOTOS myOtos;

    public double unwrappedRotation = 0.0;
    double prevAngle = 0.0;

    public Localization(SparkFunOTOS myOtos) {
        this.myOtos = myOtos;

        System.out.println("calibrating otos IMU");
        myOtos.calibrateImu();
        myOtos.resetTracking();

        myOtos.setLinearUnit(DistanceUnit.INCH);
        myOtos.setAngularUnit(AngleUnit.DEGREES);

        myOtos.setOffset(new SparkFunOTOS.Pose2D(-6, 2, -90));
    }

    public void updatePosition() {
        this.otos0Pos = myOtos.getPosition();

        double diff = otos0Pos.h - prevAngle;

        // Wrap diff into [-180, 180]
        while (diff > 180.0f)  diff -= 360.0f;
        while (diff < -180.0f) diff += 360.0f;

        this.unwrappedRotation += diff;
        this.prevAngle = otos0Pos.h;
    }
}
