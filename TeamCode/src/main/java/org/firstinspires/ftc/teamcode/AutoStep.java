package org.firstinspires.ftc.teamcode;

public class AutoStep {
    enum Type {
        DRIVE,
        AUTOTARGETTING,
        MOTORS
    }

    Type type;
    double[] values;

    double duration;

    AutoStep(Type type, double duration, double[] values) {
        this.values = values;
        this.type = type;
        this.duration = duration;
    }
}
