package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "autoparktestred", group = "Robot")
public class autoparktestred extends AutoBase {

    @Override
    public void runOpMode() {
        this.FIELDSIDE = "RED";

        this.SCRIPT = loadScriptFromFile("/mnt/sdcard/autoparktestred.txt");
        telemetry.addData("script loaded:", this.SCRIPT.length() + " chars");
        telemetry.update();

        runopmode2();

        waitForStart();

        runopmodeAfterStart();
    }
}