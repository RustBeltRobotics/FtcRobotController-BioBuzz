package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import com.qualcomm.robotcore.hardware.Gamepad;

public class Localization {
    // Orientation angles
    SparkFunOTOS.Pose2D otos0Pos;
    SparkFunOTOS myOtos;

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
        otos0Pos = myOtos.getPosition();
    }

    public void update(Gamepad gamepad1) {
//        boolean doingOtosTest = gamepad1.back;

        // dpad down to reset otos
        if (gamepad1.dpad_down) {
            myOtos.resetTracking();
        }

        otos0Pos = myOtos.getPosition();
    }
}
