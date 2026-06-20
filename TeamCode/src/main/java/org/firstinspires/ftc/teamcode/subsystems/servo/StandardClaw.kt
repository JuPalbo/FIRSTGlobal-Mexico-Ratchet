package org.firstinspires.ftc.teamcode.subsystems.servo

import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.ParallelCommandGroup
import org.firstinspires.ftc.teamcode.utils.Angle

class StandardClaw(private val rightServo: PositionServo, private val leftServo: PositionServo) {

    fun openClawCMD(): Command {
        return ParallelCommandGroup(
            leftServo.setPositionCMD(Angle.fromDegrees(45.0)),
            rightServo.setPositionCMD(Angle.fromDegrees(45.0))
        )
    }

    fun closeClawCMD(): Command {
        return ParallelCommandGroup(
            leftServo.setPositionCMD(Angle.fromDegrees(0.0)),
            rightServo.setPositionCMD(Angle.fromDegrees(0.0))
        )
    }
}