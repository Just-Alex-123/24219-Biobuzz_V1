package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;

@Autonomous(name = "one_tip2", group = "Auto")
public class blue1tip extends LinearOpMode {
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Shooter pfw;
    private Flaps lflap;
    private Flaps rflap;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose = poseFactory.of(82, 131, 270);
    private final Pose startPose2 = poseFactory.of(82,128,270);
    private final Pose controlPoint = poseFactory.of(130,95,270);
    private final Pose parkPose = poseFactory.of(132,39,270);

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        lflap = new Flaps(hardwareMap);
        rflap = new Flaps(hardwareMap);
        pfw = new Shooter(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        waitForStart();
        schedule(runauto());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.update();
        }
    }
    public Command runauto(){
        return sequential(
                parallel(
                        instant(()->lflap.set_lflap(0.35)),
                        instant(()->rflap.set_rflap(0.8))),
                follow(follower, movelittle()),
                waitMs(2000),
                instant(()->pfw.setPFWVelocityPIDFCoefficients(1.4,0,0,15)),
                instant(()->transfer.start()),
                instant(()->intake.start()),
                instant(()->pfw.setPFWVelocity(1490)),
                waitUntil(() -> Math.abs(pfw.getPFWVelocity() - 1200) < 50),
                parallel(
                        instant(()->lflap.set_lflap(0.55)),
                        instant(()->rflap.set_rflap(0.6))),
                instant(()->sleep(3000)),
                parallel(
                        instant(()->intake.stop()),
                        instant(()->transfer.stop())),
                follow(follower, topark())
        );
    }
    public Path movelittle(){
        return Paths.line(startPose,startPose2).linear(startPose, startPose2);
    }
    public Path topark() {
        return Paths.curve(startPose2, controlPoint, parkPose).tangent();
    }
}