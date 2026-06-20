package org.firstinspires.ftc.teamcode.subsystems.servo

import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.ParallelCommandGroup
import org.firstinspires.ftc.teamcode.utils.Angle

class StandardClaw(private val servo: PositionServo) {

    fun openClawCMD(): Command {
        return servo.setPositionCMD(Angle.fromDegrees(45.0))
    }

    fun closeClawCMD(): Command {
        return servo.setPositionCMD(Angle.fromDegrees(0.0))
    }
}