package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

//@Autonomous(name = "Auto Shoot 2-v Adaptive", group = "Robot")
@Disabled
public class AutoShoot2vAdaptive extends AutoBase {
    AutoShoot2vAdaptive() {
        super();
    }

    @Override
    public void runOpMode() {
        this.SCRIPT = loadScriptFromFile("/mnt/sdcard/AutoShoot2vAdaptive.txt");
        telemetry.addData("script loaded:", this.SCRIPT.length() + " chars");
        telemetry.update();


        runopmode2();

        waitForStart();

        runopmodeAfterStart();
    }
}