package org.firstinspires.ftc.teamcode.autonomous

import com.seattlesolvers.solverslib.geometry.Pose2d
import com.seattlesolvers.solverslib.geometry.Rotation2d
import com.seattlesolvers.solverslib.trajectory.Trajectory
import com.seattlesolvers.solverslib.trajectory.TrajectoryConfig
import com.seattlesolvers.solverslib.trajectory.TrajectoryGenerator
import org.firstinspires.ftc.teamcode.utils.Distance
import org.firstinspires.ftc.teamcode.utils.extensions.generateTrajectory

object Trajectories {
    val scoreRange: ClosedFloatingPointRange<Double> = 0.64..0.86

    val FIRST_SAMPLE = generateTrajectory(
        listOf(
            Pose2d(0.0, 0.0, Rotation2d(0.0)),
            Pose2d(0.84, 0.0, Rotation2d(-90.0)),
            Pose2d(0.84, 0.1, Rotation2d(-90.0))
        ), TrajectoryConfig(1.0, 0.5)
    )

    fun scoreTraj(forwardDistance: Distance): Trajectory {
        return generateTrajectory(
            listOf(
                Pose2d(forwardDistance.meters, scoreRange.start, Rotation2d(-90.0))
            ),
            TrajectoryConfig(1.0, 0.5)
        )
    }
}