package org.firstinspires.ftc.teamcode.utils.extensions

import com.seattlesolvers.solverslib.geometry.Pose2d
import com.seattlesolvers.solverslib.trajectory.Trajectory
import com.seattlesolvers.solverslib.trajectory.TrajectoryConfig
import com.seattlesolvers.solverslib.trajectory.TrajectoryGenerator

fun generateTrajectory(poses: List<Pose2d>, trajectoryConfig: TrajectoryConfig): Trajectory {
    return TrajectoryGenerator.generateTrajectory(
        poses, trajectoryConfig
    )
}