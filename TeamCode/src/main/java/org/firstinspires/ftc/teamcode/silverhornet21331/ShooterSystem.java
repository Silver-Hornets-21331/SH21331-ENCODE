package org.firstinspires.ftc.teamcode.silverhornet21331;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * ShooterSystem
 * Handles shooter + intake control with PID-based velocity regulation.
 */
public class ShooterSystem {

    private static final double TICKS_PER_REV = 4000.0;
    private static final double GEAR_RATIO = 1.0;
    private static final double COUNTS_PER_REV = TICKS_PER_REV * GEAR_RATIO;

    private final PIDController pid = new PIDController(
            ENCODE_Teleop.Kp, ENCODE_Teleop.Ki, ENCODE_Teleop.Kd
    );

    private DcMotorEx shooter1, shooter2, intake;
    private double targetRPM = 0, currentSpeed = 0, shooterPower = 0;
    private long lastTime;
    private int lastPos;
    private final ElapsedTime runtime = new ElapsedTime();
    public CRServo continuousServo; // servo for continuous rotation
    public static final double SERVO_POWER = 1; // speed of rotation

    public ShooterSystem(HardwareMap hw) {
        shooter1 = hw.get(DcMotorEx.class, "shootermotor1");
        shooter2 = hw.get(DcMotorEx.class, "shootermotor2");
        intake = hw.get(DcMotorEx.class, "intakemotor1");
        continuousServo = hw.get(CRServo.class, "servo1");
        lastTime = System.nanoTime();
        lastPos = shooter1.getCurrentPosition();
    }

    public void setShooterTarget(double rpm) {
        targetRPM = rpm;
    }

    public void setIntakePower(double power) {
        intake.setPower(-power);
    }

    public void updateShooter() {
        pid.setPID(ENCODE_Teleop.Kp, ENCODE_Teleop.Ki, ENCODE_Teleop.Kd);
        double correction = pid.calculate(targetRPM, currentSpeed);
        correction = (targetRPM > 0) ? Math.max(-0.8, Math.min(0.8, correction)) : 0;

        shooter1.setPower(-correction);
        shooter2.setPower(correction);
        shooterPower = correction;
        currentSpeed = calculateRPM();
    }

    private double calculateRPM() {
        long now = System.nanoTime();
        int pos = shooter1.getCurrentPosition();
        long dt = now - lastTime;
        int delta = pos - lastPos;

        double rpm = 0;
        if (dt > 0) {
            double ticksPerSec = (double) delta / (dt / 1e9);
            rpm = (ticksPerSec / COUNTS_PER_REV) * 60.0;
        }

        lastTime = now;
        lastPos = pos;
        return rpm;
    }

    public double getCurrentSpeed() { return currentSpeed; }
    public double getShooterPower() { return shooterPower; }
}
