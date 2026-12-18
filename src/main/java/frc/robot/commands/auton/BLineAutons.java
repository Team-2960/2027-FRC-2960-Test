package frc.robot.commands.auton;

import java.io.File;
import java.util.Arrays;
import java.util.List;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.lib.BLine.BLineCommands;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public final class BLineAutons {

    private static final File BLINE_DIR = new File(Filesystem.getDeployDirectory(), "autos/bLine");

    private static final File PATHS_DIR = new File(BLINE_DIR, "paths");

    public static final String CHOOSER_KEY = "BLine Auton Chooser";

    private final SendableChooser<Command> autonChooser = new SendableChooser<>();

    public BLineAutons(CommandSwerveDrivetrain drivetrain, FollowPath.Builder pathBuilder) {
        autonChooser.setDefaultOption("None", Commands.none());

        for (String name : getPathNames()) {
            try {
                Command auton = pathBuilder
                    .withPoseReset(drivetrain::resetPose)
                    .build(new Path(BLINE_DIR, name))
                    .withName(name);
                autonChooser.addOption(name, auton);
            } catch (Exception e) {
                DriverStation.reportError("[BLine] Failed to load path '" + name + "': " + e.getMessage(), e.getStackTrace());
            }
        }

        addGroup(drivetrain, pathBuilder, "Example Group", "New Path", "New Path 2");
    }

    private void addGroup(CommandSwerveDrivetrain drivetrain, FollowPath.Builder pathBuilder,
                          String displayName, String... pathNames) {
        try {
            Command[] steps = new Command[pathNames.length];

            for (int i = 0; i < pathNames.length; i++) {
                if (i == 0) {
                    pathBuilder.withPoseReset(drivetrain::resetPose);
                } else {
                    pathBuilder.withPoseReset(pose -> {});
                }
                steps[i] = pathBuilder.build(new Path(BLINE_DIR, pathNames[i]));
            }

            // BLineCommands.sequence (not Commands.sequence) so path events can't cancel the whole auto
            autonChooser.addOption(displayName, BLineCommands.sequence(steps).withName(displayName));
        } catch (Exception e) {
            DriverStation.reportError("[BLine] Failed to build group '" + displayName + "': " + e.getMessage(), e.getStackTrace());
        } finally {
            // Restore the default so later builds from this builder still reset pose
            pathBuilder.withPoseReset(drivetrain::resetPose);
        }
    }

    public static List<String> getPathNames() {
        File[] files = PATHS_DIR.listFiles((dir, fileName) -> fileName.toLowerCase().endsWith(".json"));

        if (files == null) {
            DriverStation.reportWarning("[BLine] No paths folder found at " + PATHS_DIR.getAbsolutePath(), false);
            return List.of();
        }

        return Arrays.stream(files)
            .map(f -> f.getName().substring(0, f.getName().length() - ".json".length()))
            .sorted(String.CASE_INSENSITIVE_ORDER)
            .toList();
    }

    public SendableChooser<Command> getAutonChooser() {
        return autonChooser;
    }

    /**
     * @return the currently selected BLine auton
     */
    public Command getSelectedAuton() {
        Command selected = autonChooser.getSelected();
        return selected == null ? Commands.none() : selected;
    }
}
