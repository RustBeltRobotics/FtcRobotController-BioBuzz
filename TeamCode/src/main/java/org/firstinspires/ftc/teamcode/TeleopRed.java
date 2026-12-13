package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Teleop red", group = "Robot")
public class TeleopRed extends SVPUtiliserCeModeTeleop {
    @Override
    public void runOpMode() {
        this.FIELDSIDE = "RED";
        runnow();
    }
}
