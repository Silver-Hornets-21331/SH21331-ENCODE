package org.firstinspires.ftc.teamcode.silverhornet21331;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * FTC_2025_TeleOp
 * Author: Silver Hornet Team 21331
 * Description: TeleOp control mode using PedroPathing, Limelight, and PID-controlled shooter.
 */
@Config
@TeleOp(name = "SH 21331 ENCODE TeleOp", group = "Competition")
public class ENCODE_Teleop extends OpMode {

    // ---------------------------------------------------
    // VARIABLES
    // ---------------------------------------------------
    private PathChain shoot, ending;
    private FtcDashboard dashboard;
    private final ElapsedTime runtime = new ElapsedTime();

    private Follower follower;
    private ShooterSystem shooterSystem;
    private LimelightSystem limelightSystem;

    public static double Kp = 0.006;
    public static double Ki = 0.000;
    public static double Kd = 0.0001;
    // ---------------------------------------------------
    // INIT
    // ---------------------------------------------------
    @Override
    public void init() {
        dashboard = FtcDashboard.getInstance();
        follower = Constants.createFollower(hardwareMap);
        follower.update();

        shooterSystem = new ShooterSystem(hardwareMap);
        limelightSystem = new LimelightSystem(hardwareMap);

        telemetry.addLine("Initialized");
        telemetry.update();
    }

    // ---------------------------------------------------
    // START
    // ---------------------------------------------------
    @Override
    public void start() {
        follower.startTeleopDrive();
        limelightSystem.start();
        shooterSystem.setShooterTarget(0);
    }

    // ---------------------------------------------------
    // MAIN LOOP
    // ---------------------------------------------------
    @Override
    public void loop() {
        follower.update();

        // Dashboard Visualization
        TelemetryPacket packet = new TelemetryPacket();
        Canvas fieldOverlay = packet.fieldOverlay();

        double x = follower.getPose().getX();
        double y = follower.getPose().getY();
        double heading = follower.getPose().getHeading();

        double robotRadius = 5;
        fieldOverlay.setStroke("#3F51B5");
        fieldOverlay.strokeCircle(x, y, robotRadius);

        double headingX = x + robotRadius * Math.cos(heading);
        double headingY = y + robotRadius * Math.sin(heading);
        fieldOverlay.strokeLine(x, y, headingX, headingY);

        packet.put("x", x);
        packet.put("y", y);
        packet.put("heading", Math.toDegrees(heading));
        dashboard.sendTelemetryPacket(packet);

        // TeleOp Drive Control
        follower.setTeleOpDrive(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                false
        );
        if (gamepad2.aWasPressed()) {
            shooterSystem.continuousServo.setPower(shooterSystem.SERVO_POWER); // rotate
        } else {
            shooterSystem.continuousServo.setPower(0); // stop
        }
        // Shooter Control
        if (gamepad2.left_stick_y < 0) shooterSystem.setShooterTarget(2400);
        else if (gamepad2.left_stick_y > 0) shooterSystem.setShooterTarget(3000);
        else if (gamepad2.left_stick_x < 0) shooterSystem.setShooterTarget(0);

        shooterSystem.updateShooter();

        // Intake Control
        if (gamepad2.right_stick_y < 0) shooterSystem.setIntakePower(1);
        else if (gamepad2.right_stick_y > 0) shooterSystem.setIntakePower(-0.5);
        else if (gamepad2.right_stick_x < 0) shooterSystem.setIntakePower(0);

        // Telemetry
        telemetry.addData("Shooter Speed (RPM)", shooterSystem.getCurrentSpeed());
        telemetry.addData("Shooter Power", shooterSystem.getShooterPower());
        telemetry.addData("AprilTag ID", limelightSystem.getTagId());
        telemetry.addData("Target Distance (in)", limelightSystem.getTargetDistance());
        Pose3D botPose = limelightSystem.getBotPose3d();

        if (botPose != null) {
            telemetry.addData("Bot Pose (in)", "x=%.2f, y=%.2f, yaw=%.2f°",
                    botPose.getPosition().x * 39.3701,
                    botPose.getPosition().y * 39.3701,
                    botPose.getOrientation().getYaw());
        }

        telemetry.update();
    }
}
