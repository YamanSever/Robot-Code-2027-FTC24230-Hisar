package org.firstinspires.ftc.teamcode.red.teleop;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.Constants;

@TeleOp(name = "redTeleop")
public class redTeleop extends OpMode {
    private TelemetryManager panels;
    private Follower follower;

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.create(hardwareMap);
        Superstructure.init(hardwareMap);
        Superstructure.vision.setPipeline(0);   // kırmızı
        follower.setPose(new Pose(0, 0, 0));
        Superstructure.reset();
    }

    @Override
    public void loop() {
        Superstructure.read();

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        Pose robotPose = follower.pose(); // returns a Pose object

        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));

        if(gamepad1.right_bumper){
            Superstructure.setShootSystem();
        }else if(gamepad1.left_bumper){
            Superstructure.startIntake();
        }else {
            Superstructure.stopSystem();
        }
        Superstructure.updateLight();
        Superstructure.periodic();
        Superstructure.write();

        panels.debug("Controller hedef", Superstructure.flywheel.getTarget());
        panels.debug("Gerçek RPM", Superstructure.flywheel.getShooterRPM());
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        Superstructure.vision.stop();
    }
}