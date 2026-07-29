package frc.robot.autos;

import choreo.auto.*;
import choreo.trajectory.TrajectorySample;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.Superstructure.WantedSuperState;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import frc.robot.util.FieldUtil;
import frc.robot.util.OperatorDashboard;

import java.util.*;

public class AutoBrain {
    private final AutoFactory autoFactory;

    private final Superstructure superstructure;
    private final SwerveSubsystem swerveSubsystem;

    private AutoRoutine cachedAuto;
    private String autoThatIsCached;

    private static final Set<String> SHOOT_POINTS = Set.of(
        "4", "4a", "4b",
        "6", "6a", "6b"
    );

    private static final Set<String> WAIT_POINTS = Set.of(
        "67"
    );

    private static final Set<String> INTAKE_PATHS = Set.of(
        "Auto2__2_5", "Auto2__5_6a", "Auto2__2_3",
        "Auto3__5_6", "Auto1__2_3", "Auto2__2_4a",
        "Auto2__5_2", "Auto1__2_5", "Auto3__5_2",
        "Auto1__2_4", "Auto1__4_11", "Auto1__2_9",
        "Auto3__5_10", "Auto1__1_3", "Auto1__5_2",
        "Auto1__4_3", "Auto1__4_13"
    );

    public AutoBrain(Superstructure superstructure, SwerveSubsystem swerveSubsystem) {
        this.superstructure = superstructure;
        this.swerveSubsystem = swerveSubsystem;

        SmartDashboard.putData("Rebuild Auto", new InstantCommand(() -> {
            /* note from testing:
             * this thing will not work without creating a new thread or scheduling
             * a command because of ConcurrentModificationExceptions
             */
            new Thread(() -> {
                this.cachedAuto = null;
                buildAuto();
                System.out.println("Tried to build auto!");
                updateBuiltBoolean();
            }).start();
        }).ignoringDisable(true));

        updateBuiltBoolean();

        autoFactory = new AutoFactory(
            swerveSubsystem::getPose,
            swerveSubsystem::resetOdometry,
            superstructure::requestFollowTrajectory,
            true,
            swerveSubsystem
        );
    }

    private Pose2d buildPreload(String startPoint, ArrayList<AutoTrajectory> trajectories) {
        AutoRoutine auto = autoFactory.newRoutine("preload");

        AutoTrajectory path = auto.trajectory(startPoint + "__1_Preload");
        auto.active().onTrue(Commands.sequence(
            path.resetOdometry(),
            path.cmd().withName("preloadPathSequence"),
            superstructure.shootCommand().withTimeout(3)
        ));

        cachedAuto = auto;
        autoThatIsCached = "";

        trajectories.add(path);

        return FieldUtil.rotateIfRed(path.getRawTrajectory().samples().get(0).getPose());
    }

    private Pose2d buildWaypoints(String startPoint, String requestedPath, String[] points, ArrayList<AutoTrajectory> trajectories) {
        AutoRoutine auto = autoFactory.newRoutine("auto:" + requestedPath);

        String[] pathNames = new String[points.length - 1];
        AutoTrajectory[] paths = new AutoTrajectory[points.length - 1];

        for (int i = 0; i < points.length - 1; i++) {
            pathNames[i] = startPoint + "__" + points[i] + "_" + points[i + 1];
            paths[i] = auto.trajectory(pathNames[i]);
        }

        // Debug only
        for (String s : pathNames) {
            System.out.println(s);
        }

        auto.active().onTrue(Commands.sequence(
            paths[0].resetOdometry(),
            paths[0].cmd()
        ));

        for (int i = 0; i < paths.length - 1; i++) {
            String EP = points[i + 1];
            String pathN = pathNames[i];

            if (SHOOT_POINTS.contains(EP)) {
                paths[i].done().onTrue(Commands.sequence(
                    superstructure.shootCommand().withTimeout(6),
                    paths[i + 1].cmd()
                ));
            } else if (INTAKE_PATHS.contains(pathN)) {
                paths[i].active().onTrue(
                    Commands.runOnce(
                        () -> superstructure.setWantedSuperState(
                            WantedSuperState.INTAKE
                        )
                    )
                );

                paths[i].done().onTrue(
                    Commands.runOnce(
                        () -> superstructure.setWantedSuperState(
                            WantedSuperState.DRIVE
                        )
                    )
                );

                paths[i].done().onTrue(paths[i + 1].cmd());
            } else if (WAIT_POINTS.contains(EP)) {
                paths[i].done().onTrue(
                    paths[i + 1].cmd()
                );
            } else {
                paths[i].done().onTrue(
                    paths[i + 1].cmd()
                );
            }
        }

        String lastEP = points[points.length - 1];
        AutoTrajectory lastPath = paths[paths.length - 1];

        if (SHOOT_POINTS.contains(lastEP)) {
            paths[paths.length - 1].done().onTrue(Commands.sequence(
                superstructure.shootCommand()
            ));
        }

        trajectories.addAll(Arrays.stream(paths).toList());

        cachedAuto = auto;
        autoThatIsCached = requestedPath;

        return FieldUtil.rotateIfRed(paths[0].getRawTrajectory().samples().get(0).getPose());
    }

    private void buildAuto() {
        String startPoint = OperatorDashboard.getSelectedAutoStartLocation();
        String requestedPath = OperatorDashboard.getRequestedAutoPath();

        String[] points = requestedPath.split(",");
        ArrayList<AutoTrajectory> trajectories = new ArrayList<>();
        Pose2d startPose = null;

        if (requestedPath.isEmpty()) {
            startPose = buildPreload(startPoint, trajectories);
        } else if (points.length < 2) {
            System.out.println("Not enough points");
            cachedAuto = null;
            autoThatIsCached = "";
        } else {
            startPose = buildWaypoints(startPoint, requestedPath, points, trajectories);
        }

        updateFieldTrajectories(trajectories, startPose);
    }

    private void updateFieldTrajectories(List<AutoTrajectory> trajectories, Pose2d startPose) {
        List<Pose2d> allPoses = new ArrayList<>();

        for (AutoTrajectory traj : trajectories) {
            allPoses.addAll(
                traj.getRawTrajectory()
                    .samples()
                    .stream()
                    .map(TrajectorySample::getPose)
                    .map(FieldUtil::rotateIfRed)
                    .toList()
            );
        }

        OperatorDashboard.getField().getObject("traj").setPoses(allPoses);
        if (startPose != null) OperatorDashboard.getField().getObject("start").setPose(startPose);
    }

    public AutoRoutine fetchAuto() {
        if (cachedAuto == null) {
            System.out.println("No cached auto detected. Building auto again...");
            buildAuto();
            System.out.println("Finished building auto.");
        }
        updateBuiltBoolean();
        return cachedAuto;
    }

    private void updateBuiltBoolean() {
        SmartDashboard.putBoolean("AutoHasBeenBuiltAndCached", cachedAuto != null && autoThatIsCached.equals(OperatorDashboard.getRequestedAutoPath()));
    }
}
