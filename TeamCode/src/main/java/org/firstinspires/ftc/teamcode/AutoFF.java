package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto for testing", group = "Robot")
public class AutoFF extends AutoBase {
    AutoFF() {
        super();
    }

    @Override
    public void runOpMode() {
        this.SCRIPT = loadScriptFromFile("/mnt/sdcard/auto_script.txt");
        telemetry.addData("script loaded:", this.SCRIPT.length() + " chars");
        telemetry.update();

        super.runOpMode();
    }
}