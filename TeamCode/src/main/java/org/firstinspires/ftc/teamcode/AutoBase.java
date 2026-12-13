package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Auto driven by a tiny script DSL. One command per line:
 *
 *   [<seconds>s] name(arg, arg, ...)   // comment
 *
 * "<seconds>s" = how long to wait after starting the command before running the next one.
 * No prefix = run the next command immediately. Commands set persistent state
 * (drive target, motor speeds, autotarget) that is re-applied every loop until changed.
 *
 * Commands:  drive(x in, y in, heading deg) | intake([rpm]) | feed([rpm]) | shooter([rpm]) | autotarget(bool)
 * Omitted rpm falls back to the web interface parameter (intake_speed / feeder_speed / shooter_speed).
 */
public abstract class AutoBase extends Robot {

    public String SCRIPT;

//    private static final String SCRIPT = String.join("\n",
//            "2s drive(2in, 5in, 45deg)",
//            "2s intake(2700rpm)",
//            "intake(0)",
//            "2s drive(10in, 10in, 0deg)",
//            "0.5s autotarget(true)",
//            "4s shooter(2500rpm)",
//            "3s feed(2500rpm)",
//            "shooter(0)",
//            "feed(0)",
//            "autotarget(false)",
//            "2s drive(2in, 5in, 45deg)");

    private static final int TICKS_PER_REV = 28; // same constant the teleop uses for the shooter

    private static final Pattern LINE = Pattern.compile("^(?:(\\d+(?:\\.\\d+)?)s\\s+)?(\\w+)\\((.*)\\)$");

    private static class Step {
        final double waitSec; final String name; final String[] args;
        Step(double waitSec, String name, String[] args) { this.waitSec = waitSec; this.name = name; this.args = args; }
    }

    private static class Program {
        List<Step> steps;
        HashMap<String, Integer> tags;

        Program() {
            this.tags = new HashMap<>();
            this.steps = new ArrayList<>();
        }
    }

    // Persistent state, applied every loop in tick()
    private boolean driving, autoTarget;
    private double driveX, driveY, driveH;
    private double intakeVel, feedVel, shooterVel; // ticks/sec

    private final Map<String, Consumer<String[]>> commands = new HashMap<>();
    private ElapsedTime mainLoopTimer;
    private PerfTimer perftime;
    private Turret turret;
    private LocalizationDrive localizationDrive;

    boolean boolflagregister;
    int stepIndex;

    Program prog;

    public AutoBase() {
        commands.put("jumpif", a -> {
            String targetTag = a[0];
            int index = prog.tags.get(targetTag);
            if (boolflagregister == true) {
                this.stepIndex = index;
            }
        });

        commands.put("jump", a -> {
            String targetTag = a[0];
            int index = prog.tags.get(targetTag);
            this.stepIndex = index;
        });

        commands.put("resetbool", a -> {
            boolflagregister = false;
        });

        commands.put("sawApriltag", a -> {
            boolflagregister |= turret.sawapriltagthing;
        });

        commands.put("drive", a -> {
            driveX = num(a[0]); driveY = num(a[1]); driveH = num(a[2]); driving = true;
        });
        commands.put("intake",     a -> intakeVel  =  velocity(a, "intake_speed", false));
        commands.put("feed",       a -> feedVel    = -velocity(a, "feeder_speed", false)); // feeder is negated in teleop
        commands.put("shooter",    a -> shooterVel =  velocity(a, "shooter_speed", true));  // web param is rpm
        commands.put("autotarget", a -> autoTarget = Boolean.parseBoolean(a[0].trim()));
        commands.put("cfg", a -> {
            webInterface.setParameter(a[0], num(a[1]));
        });
        commands.put("bar", a -> barpos = num(a[0]));
        commands.put("drivespeed", a -> localizationDrive.speedLimit = num(a[0]));
    }


    public void runopmode2() {
        perftime = new PerfTimer();
        perftime.start("init");
        initHardware();
        initWebConfigStuff();
        turret = new Turret(turret0, turret1, shooterL, shooterR, telemetry, webInterface, FIELDSIDE);

        // Source - https://stackoverflow.com/a/4716623
        // Posted by Knubo, modified by community. See post 'Timeline' for change history
        // Retrieved 2026-12-05, License - CC BY-SA 3.0

        this.prog = parse(this.SCRIPT);
        telemetry.addData("script", prog.steps.size() + " steps OK");
        telemetry.update();

        resetMechanisms();
    }

    public void runopmodeAfterStart() {
        localizationDrive = new LocalizationDrive(localization, telemetry, webInterface, imu, frontRightDrive, frontLeftDrive, backLeftDrive, backRightDrive);
        localization.updatePosition();
        initAprilTag();
        mainLoopTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
        turret.initAprilTagSeenTimer();
        perftime.end("init");

        this.boolflagregister = false;
        this.stepIndex = 0;
        while (stepIndex < prog.steps.size()) {
            Step s = prog.steps.get(stepIndex);
            if (!opModeIsActive()) break;
            commands.get(s.name).accept(s.args);
            ElapsedTime t = new ElapsedTime();
            do { tick(); } while (opModeIsActive() && t.seconds() < s.waitSec);
            stepIndex++;
        }

        while (opModeIsActive()) tick(); // script done: keep holding state until auto ends

        webInterface.stop();
        try { webTelemetryStreamer.stop(); } catch (IOException e) {}
    }

    public String loadScriptFromFile(String path) { // "/mnt/sdcard/auto_script.txt"
        int triesl = 4;
        boolean exited = false;
        String script = "";
        while (triesl > 0) {
            triesl--;
            try (BufferedReader br = new BufferedReader(new FileReader(path))) {
                StringBuilder sb = new StringBuilder();
                String line = br.readLine();

                while (line != null) {
                    sb.append(line);
                    sb.append(System.lineSeparator());
                    line = br.readLine();
                }
                script = sb.toString();
                if (script.length() > 0) {
                    exited = true;
                    break;
                }
            } catch (IOException e) {
                System.out.println(e);
            }
        }

        if (!exited) {
            System.out.println("still len 0");
        }

        return script;
    }

    /** One loop iteration: same update order as the teleop, with the driver input replaced by script state. */
    private void tick() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        perftime.start("loop");

        localization.updatePosition();
        localizationDrive.updateMeasuredYaw();
        localizationDrive.updateCoefs();
        turret.updateCoefs();
        telemetry.addData("connection", imu.getConnectionInfo());
        turret.updateAprilTag(aprilTag, visionPortal);
        if (autoTarget) turret.aprilTagAiming();
        this.updateBar();

        if (driving) localizationDrive.drive(driveX, driveY, driveH);

        ((DcMotorEx) intake).setVelocity(intakeVel);
        ((DcMotorEx) feeder).setVelocity(feedVel);
        ((DcMotorEx) shooterR).setVelocity(shooterVel);
        ((DcMotorEx) shooterL).setVelocity(shooterVel);

        generalWebTelemetry();
        double loopTimeMs = mainLoopTimer.milliseconds();
        telemetry.addData("loop time ms: ", loopTimeMs);
        telemetry.addData("rate hz: ", 1000 / loopTimeMs);
        mainLoopTimer.reset();
        telemetry.update();
        perftime.end("loop");
    }

    // ---- DSL parsing ----

    private Program parse(String script) {
        Program bla = new Program();

        int i = 0;
        for (String raw : script.split("\n")) {
            String line = raw.replaceAll("//.*", "").trim();
            if (line.isEmpty()) continue;

            if (line.charAt(0) == '#') {
                // tag or whatever
                String name = line.substring(1);
                bla.tags.put(name, i);
            } else {
                Matcher m = LINE.matcher(line);
                if (!m.matches()) throw new IllegalArgumentException("Bad syntax: " + line);
                String name = m.group(2);
                if (!commands.containsKey(name))
                    throw new IllegalArgumentException("Unknown command: " + line);
                String argStr = m.group(3).trim();
                String[] args = argStr.isEmpty() ? new String[0] : argStr.split("\\s*,\\s*");
                bla.steps.add(new Step(m.group(1) == null ? 0 : Double.parseDouble(m.group(1)), name, args));
                i++;
            }
        }
        return bla;
    }

    /** "2700rpm" / "45deg" / "2in" / "0" -> number. Units are documentation only; the command decides the meaning. */
    private static double num(String s) {
        return Double.parseDouble(s.trim().replaceAll("[a-zA-Z]+$", ""));
    }

    /** Explicit rpm arg if given, else web parameter. Returns ticks/sec. */
    private double velocity(String[] a, String webParam, boolean paramIsRpm) {
        if (a.length > 0) return num(a[0]) * TICKS_PER_REV / 60.0;
        double p = webInterface.getParameter(webParam);
        return paramIsRpm ? p * TICKS_PER_REV / 60.0 : p; // intake/feeder params are raw ticks/sec in the teleop
    }
}