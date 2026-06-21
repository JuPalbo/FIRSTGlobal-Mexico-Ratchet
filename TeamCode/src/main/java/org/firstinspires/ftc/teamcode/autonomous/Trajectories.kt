package org.firstinspires.ftc.teamcode.autonomous

import com.seattlesolvers.solverslib.geometry.Pose2d
import com.seattlesolvers.solverslib.geometry.Rotation2d
import com.seattlesolvers.solverslib.trajectory.Trajectory
import com.seattlesolvers.solverslib.trajectory.TrajectoryConfig
import com.seattlesolvers.solverslib.trajectory.TrajectoryGenerator
import org.firstinspires.ftc.teamcode.utils.Distance
import org.firstinspires.ftc.teamcode.utils.extensions.generateTrajectory

object Trajectories {

    val FIRST_TRAJECTORY = generateTrajectory(
        listOf(
            Pose2d(0.0, 0.0, Rotation2d(0.0)),
            Pose2d(0.05, 0.0, Rotation2d(0.0)),
            Pose2d(0.05, 0.0, Rotation2d(-90.0))
        ), TrajectoryConfig(2.0, 0.5)
    )
}