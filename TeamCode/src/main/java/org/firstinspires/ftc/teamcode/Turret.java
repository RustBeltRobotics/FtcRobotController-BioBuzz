/* Copyright (c) 2025 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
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

    public Turret(Servo turret0, Servo turret1, Telemetry telemetry, WebInterface webInterface) {
        this.turret0 = turret0;
        this.turret1 = turret1;
        this.telemetry = telemetry;
        this.webInterface = webInterface;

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
            turret0.setPosition((turretAngle + 1) / 2);
            turret1.setPosition((turretAngle + 1) / 2);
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
