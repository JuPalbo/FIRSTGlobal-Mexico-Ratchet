package org.firstinspires.ftc.teamcode.subsystems.servo

import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.ParallelCommandGroup
import org.firstinspires.ftc.teamcode.utils.Angle

class StandardClaw(private val leftServo: PositionServo, private val rightServo: PositionServo) {

    fun openClawCMD(): Command {
        return ParallelCommandGroup(
            leftServo.setPositionCMD(Angle.fromDegrees(25.0)),
            rightServo.setPositionCMD(Angle.fromDegrees(25.0))
        )
    }

    fun closeClawRingCMD(): Command {
        return ParallelCommandGroup(
            leftServo.setPositionCMD(Angle.fromDegrees(10.0)),
            rightServo.setPositionCMD(Angle.fromDegrees(10.0))
        )
    }

    fun closeClawOrbCMD(): Command {
        return ParallelCommandGroup(
            leftServo.setPositionCMD(Angle.fromDegrees(0.0)),
            rightServo.setPositionCMD(Angle.fromDegrees(0.0))
        )
    }

    fun retractCMD(): Command {
        return ParallelCommandGroup(
            leftServo.setPositionCMD(Angle.fromDegrees(180.0)),
            rightServo.setPositionCMD(Angle.fromDegrees(180.0))
        )
    }
}