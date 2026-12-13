package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "shoot2vblueadaptive", group = "Robot")
public class shoot2vblueadaptive extends AutoBase {

    @Override
    public void runOpMode() {
        this.FIELDSIDE = "BLUE";

        this.SCRIPT = loadScriptFromFile("/mnt/sdcard/shoot2vblueadaptive.txt");
        telemetry.addData("script loaded:", this.SCRIPT.length() + " chars");
        telemetry.update();

        runopmode2();

        waitForStart();

        runopmodeAfterStart();
    }
}