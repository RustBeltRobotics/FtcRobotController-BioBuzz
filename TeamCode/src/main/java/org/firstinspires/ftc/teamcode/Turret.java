package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

public class Turret {
    Servo turret0;
    Servo turret1;
    Telemetry telemetry;
    WebInterface webInterface;
    PIDController apriltagRotationController;
    double turretAngle;
    boolean turretResetReleaseRequiredL;
    boolean turretResetReleaseRequiredR;
    double apriltagrollhorribletesting;
    boolean sawapriltagthing = false;
    ElapsedTime aprilTagSeenTimer;

    DcMotor shooterL;
    DcMotor shooterR;

    String FIELDSIDE;

    public Turret(Servo turret0, Servo turret1, DcMotor shooterL, DcMotor shooterR, Telemetry telemetry, WebInterface webInterface, String FIELDSIDE) {
        this.turret0 = turret0;
        this.turret1 = turret1;
        this.shooterL = shooterL;
        this.shooterR = shooterR;
        this.telemetry = telemetry;
        this.webInterface = webInterface;
        this.FIELDSIDE = FIELDSIDE;

        apriltagRotationController = new PIDController(0.0, 0.0, 0.0);
    }

    public void initAprilTagSeenTimer() {
        aprilTagSeenTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    }

    public void updateCoefs() {
        apriltagRotationController.setCoefs(
                webInterface.getParameter("Kp_aprilh"),
                webInterface.getParameter("Ki_aprilh"),
                webInterface.getParameter("Kd_aprilh")
        );

        updateShooterCoefs();
    }

    void updateShooterCoefs() {
        // todo: only update when changed
        ((DcMotorEx) shooterL).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        webInterface.getParameter("Kp_shooter"),
                        webInterface.getParameter("Ki_shooter"),
                        webInterface.getParameter("Kd_shooter"),
                        webInterface.getParameter("Kf_shooter")
                )
        );

        ((DcMotorEx) shooterR).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        webInterface.getParameter("Kp_shooter"),
                        webInterface.getParameter("Ki_shooter"),
                        webInterface.getParameter("Kd_shooter"),
                        webInterface.getParameter("Kf_shooter")
                )
        );
    }

    public void updateAprilTag(AprilTagProcessor aprilTag, VisionPortal visionPortal) {
        sawapriltagthing = false;
        if (aprilTag != null) {
            List<AprilTagDetection> currentDetections = aprilTag.getDetections();
            telemetry.addData("# AprilTags Detected", currentDetections.size());
            telemetry.addData("FPS: ", visionPortal.getFps());

            double closestRange = 9999;
            for (AprilTagDetection detection : currentDetections) {
                if (detection instanceof AprilTagClusterDetection) {
                    String name = ((AprilTagClusterDetection) detection).metadata.name;

                    telemetry.addData("turret: fieldside", FIELDSIDE);

                    // fix
                    if (this.FIELDSIDE.equals("RED")) {
                        telemetry.addLine("eq RED");
                        if (!(name.equals("RED SCORING") || name.equals("RED AUDIENCE"))) {
                            telemetry.addLine("continue r");
                            continue;
                        }
                    } else if (this.FIELDSIDE.equals("BLUE")) {
                        telemetry.addLine("eq BLUE");
                        if (!(name.equals("BLUE SCORING") || name.equals("BLUE AUDIENCE"))) {
                            telemetry.addLine("continue b");
                            continue;
                        }
                    }

                    if (detection.ftcPose != null) {
                        if (detection.ftcPose.range < closestRange) {
                            closestRange = detection.ftcPose.range;
                            apriltagrollhorribletesting = detection.ftcPose.bearing;
                            sawapriltagthing = true;
                            aprilTagSeenTimer.reset();
                        }
                    }
                }
            }

            for (AprilTagDetection detection : currentDetections) {

                if (detection instanceof AprilTagSingleDetection) {

                    AprilTagSingleDetection single =
                            (AprilTagSingleDetection) detection;

                    telemetry.addData("Type", "Single Tag");
                    telemetry.addData("ID", single.id);

                    if (single.metadata != null) {
                        telemetry.addData("Name", single.metadata.name);
                    }

                } else if (detection instanceof AprilTagClusterDetection) {

                    AprilTagClusterDetection cluster =
                            (AprilTagClusterDetection) detection;

                    telemetry.addData("Type", "Cluster");
                    telemetry.addData("Cluster Name", cluster.metadata.name);
                    telemetry.addData("Visible", "%d%%",
                            cluster.percentClusterFound);

                }

                if (detection.ftcPose != null) {
                    telemetry.addData("Range (in)", "%.1f",
                            detection.ftcPose.range);
                    telemetry.addData("Bearing", "%.1f",
                            detection.ftcPose.bearing);
                    telemetry.addData("Roll", "%.1f",
                            detection.ftcPose.roll);

//                    if (!sawapriltagthing) { // only use first one
//                        apriltagrollhorribletesting = detection.ftcPose.bearing;
//                        sawapriltagthing = true;
//                        aprilTagSeenTimer.reset();
//                    }

                }

                telemetry.addLine("------------------");
            }

        }
    }

    public void setPosition(double value) {
        turret0.setPosition((value + 1) / 2);
        turret1.setPosition((value + 1) / 2);

        telemetry.addData("turret pos:", value);
    }

    public void manualControl(Gamepad gamepad1) {
        // turret
//            double in_value = gamepad1.right_stick_y;

        double in_value = gamepad1.right_trigger - gamepad1.left_trigger;

        boolean r = gamepad1.right_trigger > 0.3;
        boolean l = gamepad1.left_trigger > 0.3;

        if (r && l) {
            // reset
            turretAngle = 0;
            turretResetReleaseRequiredL = true;
            turretResetReleaseRequiredR = true;
        } else if (turretResetReleaseRequiredL || turretResetReleaseRequiredR) {
            if (!r) {
                turretResetReleaseRequiredR = false;
            }
            if (!l) {
                turretResetReleaseRequiredL = false;
            }
        } else {
            turretAngle += 0.4 * in_value;
            double limit = webInterface.getParameter("turretAngleRange");
            if (turretAngle > limit) {
                turretAngle = limit;
            } else if (turretAngle < -limit) {
                turretAngle = -limit;
            }
        }

//            double a = (double) (webInterface.getParameter("turretAngleRange") * in_value);

        setPosition(turretAngle);
    }

    public void aprilTagAiming() {
            telemetry.addLine("apriltag aiming");
            if (aprilTagSeenTimer.milliseconds() < 1000) {
                apriltagRotationController.setTarget(0); // 300 pixels

                double rotationSignal = apriltagRotationController.loop(apriltagrollhorribletesting);

                turretAngle += rotationSignal;

                double mx = webInterface.getParameter("turretAngleRange");
                if (turretAngle > mx) {
                    turretAngle = mx;
                }
                if (turretAngle < -mx) {
                    turretAngle = -mx;
                }
            } else {
                turretAngle = 0;
            }
            telemetry.addData("turretAngle tgt", turretAngle);
            turret0.setPosition((turretAngle + 1) / 2);
            turret1.setPosition((turretAngle + 1) / 2);
    }
}
