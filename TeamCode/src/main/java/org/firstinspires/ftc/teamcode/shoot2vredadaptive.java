package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "shoot2vredadaptive", group = "Robot")
public class shoot2vredadaptive extends AutoBase {

    @Override
    public void runOpMode() {

        this.FIELDSIDE = "RED";

        this.SCRIPT = loadScriptFromFile("/mnt/sdcard/shoot2vredadaptive.txt");
        telemetry.addData("script loaded:", this.SCRIPT.length() + " chars");
        telemetry.update();

        runopmode2();

        waitForStart();

        runopmodeAfterStart();
    }
}