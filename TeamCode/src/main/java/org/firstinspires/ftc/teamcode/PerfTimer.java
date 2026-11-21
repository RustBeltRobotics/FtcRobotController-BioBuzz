package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.HashMap;
import java.util.Map;

public class PerfTimer {
    Map<String, ElapsedTime> timers;

    PerfTimer() {
        this.timers = new HashMap<String, ElapsedTime>();
    }

    void start(String name) {
        if (this.timers.containsKey(name)) {
            ElapsedTime timer = this.timers.get(name);
            if (timer != null) {
                timer.reset();
            }
        } else {
            ElapsedTime timer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
            this.timers.put(name, timer);
        }
    }

    double end(String name) {
        ElapsedTime timer = this.timers.get(name);
        if (timer == null) {
            return -1;
        }
        double ms = timer.milliseconds();
        System.out.println("[timer] " + name + ": " + ms + "ms");
        return ms;
    }

    double print(String name, String tag) {
        ElapsedTime timer = this.timers.get(name);
        if (timer == null) {
            return -1;
        }
        double ms = timer.milliseconds();
        System.out.println("[timer] " + name + " @" + tag + ": " + ms + "ms");
        return ms;
    }

    double endf(String name) {
        ElapsedTime timer = this.timers.get(name);
        if (timer == null) {
            return -1;
        }
        return timer.milliseconds();
    }

    double endDeletef(String name) {
        ElapsedTime timer = this.timers.remove(name);
        if (timer == null) {
            return -1;
        }

        return timer.milliseconds();
    }
}
