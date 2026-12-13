package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Teleop blue", group = "Robot")
public class TeleopBlue extends SVPUtiliserCeModeTeleop {
    @Override
    public void runOpMode() {
        this.FIELDSIDE = "BLUE";
        runnow();
    }
}
