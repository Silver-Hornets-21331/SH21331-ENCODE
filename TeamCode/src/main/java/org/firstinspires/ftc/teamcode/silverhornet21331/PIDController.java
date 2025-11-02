package org.firstinspires.ftc.teamcode.silverhornet21331;

public class PIDController {
    private double Kp, Ki, Kd;
    private double integralSum = 0;
    private double lastError = 0;
    private long lastTime = 0;


    public PIDController(double Kp, double Ki, double Kd)
    {
        this.Kp = Kp;
        this.Ki= Kp;
        this.Kd = Kp;
        this.lastTime = System.nanoTime();
    }
    public void setPID(double Kp, double Ki, double Kd) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
    }

    public double calculate(double target, double current) {
        double error = target - current;
        long currentTime = System.nanoTime();
        double deltaTime = (currentTime - lastTime) / 1e9; // Convert to seconds

        integralSum += error * deltaTime;
        double derivative = (error - lastError) / deltaTime;

        double output = (Kp * error) + (Ki * integralSum) + (Kd * derivative);

        lastError = error;
        lastTime = currentTime;

        return output;
    }


    public double calculate(double error) {

        long currentTime = System.nanoTime();
        double deltaTime = (currentTime - lastTime) / 1e9; // Convert to seconds

        integralSum += error * deltaTime;
        double derivative = (error - lastError) / deltaTime;

        double output = (Kp * error) + (Ki * integralSum) + (Kd* derivative);

        lastError = error;
        lastTime = currentTime;


        return output;
    }

    public void reset() {
        integralSum = 0;
        lastError = 0;
        lastTime = System.nanoTime();
    }
}
