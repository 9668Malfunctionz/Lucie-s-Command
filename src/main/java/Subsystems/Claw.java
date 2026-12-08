package Subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Claw extends SubsystemBase {
    private static final int SERVO_PWM_PORT = 0;
    private static final int CLOSED_PULSE = 1000;
    private static final int OPEN_PULSE = 2000;
    private static final double TRIGGER_DEADBAND = 0.05;
    // At full input, travel the 1000 µs range in 100 scheduler cycles (about two seconds).
    private static final double MAX_PULSE_STEP = 10.0;

    private Servo claw;
    private double targetPulse;

    public void init() {
        claw = new Servo(SERVO_PWM_PORT);
        stop();
    }

    public void open() {
        setTargetPulse(OPEN_PULSE);
    }

    public void close() {
        setTargetPulse(CLOSED_PULSE);
    }

    public void moveWithTriggers(double openTrigger, double closeTrigger) {
        double input = MathUtil.applyDeadband(openTrigger, TRIGGER_DEADBAND)
            - MathUtil.applyDeadband(closeTrigger, TRIGGER_DEADBAND);
        if (input != 0.0) {
            setTargetPulse(targetPulse + input * MAX_PULSE_STEP);
        }
    }

    public void stop() {
        close();
    }

    private void setTargetPulse(double pulse) {
        targetPulse = MathUtil.clamp(pulse, CLOSED_PULSE, OPEN_PULSE);
        claw.setPulseTimeMicroseconds((int) Math.round(targetPulse));
    }
}
