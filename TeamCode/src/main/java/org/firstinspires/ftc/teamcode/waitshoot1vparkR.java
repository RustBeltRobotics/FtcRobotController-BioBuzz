package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "waitshoot1vparkR", group = "Robot")
public class waitshoot1vparkR extends AutoBase {

    @Override
    public void runOpMode() {
        this.FIELDSIDE = "RED"; // does not matter

        this.SCRIPT = loadScriptFromFile("/mnt/sdcard/waitshoot1vparkR.txt");
        telemetry.addData("script loaded:", this.SCRIPT.length() + " chars");
        telemetry.update();

        runopmode2();

        waitForStart();

        runopmodeAfterStart();
    }
}