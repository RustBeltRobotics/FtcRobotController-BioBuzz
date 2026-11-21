package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;

import java.util.List;
import java.util.Set;
import java.util.ArrayList;

@Autonomous(name = "Motor Port Scanner", group = "Testing")
public class MotorPortScanner extends LinearOpMode {

    private static final double POWER = 0.15;
    private static final long PORT_TIME = 4000;
    private static final long SWITCH_TIME = 250;

    @Override
    public void runOpMode() {

        List<DcMotor> motors = hardwareMap.getAll(DcMotor.class);

        // Collect each unique motor controller (one per hub)
        List<DcMotorController> controllers = new ArrayList<>();

        for (DcMotor motor : motors) {
            DcMotorController controller = motor.getController();

            if (!controllers.contains(controller)) {
                controllers.add(controller);
            }
        }

        telemetry.addLine("Motor Port Scanner");
        telemetry.addData("Motors mapped", motors.size());
        telemetry.addData("Controllers found", controllers.size());
        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Scan each controller, ports 0 through 3
        for (int hubIndex = 0; hubIndex < controllers.size(); hubIndex++) {

            DcMotorController controller = controllers.get(hubIndex);

            for (int port = 0; port < 4; port++) {

                DcMotor motorAtPort = null;

                // Find motor by controller and port number
                for (DcMotor motor : motors) {
                    if (motor.getController() == controller
                            && motor.getPortNumber() == port) {
                        motorAtPort = motor;
                        break;
                    }
                }

                // Port not configured in the Robot Configuration
                if (motorAtPort == null) {
                    telemetry.clearAll();
                    telemetry.addData("Hub/Controller", hubIndex);
                    telemetry.addData("Port", port);
                    telemetry.addLine("No mapped motor on this port");
                    telemetry.update();

                    sleep(500);
                    continue;
                }

                Set<String> mappedNames = hardwareMap.getNamesOf(motorAtPort);
                String motorName = mappedNames.toString();

                telemetry.clearAll();
                telemetry.addLine("MOTOR TEST");
                telemetry.addData("Controller", controller.getDeviceName());
                telemetry.addData("Controller Index", hubIndex);
                telemetry.addData("Port Number", port);
                telemetry.addData("Hardware Map Name", motorName);
                telemetry.update();

                motorAtPort.setZeroPowerBehavior(
                        DcMotor.ZeroPowerBehavior.BRAKE);

                motorAtPort.setMode(
                        DcMotor.RunMode.RUN_WITHOUT_ENCODER);

                long start = System.currentTimeMillis();
                long lastChange = start;
                boolean forward = true;

                while (opModeIsActive()
                        && System.currentTimeMillis() - start < PORT_TIME) {

                    long now = System.currentTimeMillis();

                    if (now - lastChange >= SWITCH_TIME) {
                        forward = !forward;
                        lastChange = now;
                    }

                    motorAtPort.setPower(forward ? POWER : -POWER);

                    telemetry.clearAll();
                    telemetry.addLine("MOTOR CURRENTLY RUNNING");
                    telemetry.addData("Controller", controller.getDeviceName());
                    telemetry.addData("Port", port);
                    telemetry.addData("Map Name", motorName);
                    telemetry.addData("Direction",
                            forward ? "FORWARD" : "REVERSE");
                    telemetry.addData("PWM", forward ? 0.15 : -0.15);
                    telemetry.update();

                    sleep(10);
                }

                motorAtPort.setPower(0);

                if (!opModeIsActive()) return;

                sleep(200);
            }
        }

        // Stop all motors at the end
        for (DcMotor motor : motors) {
            motor.setPower(0);
        }

        telemetry.clearAll();
        telemetry.addLine("Scan complete");
        telemetry.update();
    }
}