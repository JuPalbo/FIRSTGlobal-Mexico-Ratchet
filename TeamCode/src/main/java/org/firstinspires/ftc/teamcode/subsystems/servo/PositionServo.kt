package org.firstinspires.ftc.teamcode.subsystems.servo

import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.hardware.servos.ServoEx
import com.seattlesolvers.solverslib.util.InterpLUT
import org.firstinspires.ftc.teamcode.utils.Angle
import org.firstinspires.ftc.teamcode.subsystems.servo.ServoConstants.PhysicalLimits.MAX_ANGLE
import org.firstinspires.ftc.teamcode.subsystems.servo.ServoConstants.PhysicalLimits.MIN_ANGLE
import java.util.Optional

class PositionServo(private val hardwareMap: HardwareMap, private val servoId: Optional<String>, private val inverted: Optional<Boolean>) {

    private lateinit var servo: ServoEx

    private var angleInterpolatedLUT = InterpLUT()

    init {
        configureServo()
        setPosition(Angle.fromDegrees(0.0))
    }

    private fun setPosition(angle: Angle) {
        val clampedAngle = angle.degrees.coerceIn(MIN_ANGLE.degrees, MAX_ANGLE.degrees)

        val servoPosition = angleInterpolatedLUT.get(clampedAngle)

        servo.set(servoPosition)
    }

    fun setPositionCMD(angle: Angle): Command {
        return InstantCommand({ setPosition(angle) })
    }

    fun openClawCMD(): Command {
        return setPositionCMD(Angle.fromDegrees(45.0))
    }

    fun closeClawCMD(): Command {
        return setPositionCMD(Angle.fromDegrees(0.0))
    }

    fun configureServo() {
        servo = ServoEx(hardwareMap, servoId.get())

        if (inverted.isPresent) {
            servo.setInverted(inverted.get())
        } else {
            servo.setInverted(ServoConstants.Configuration.inverted)
        }

        angleInterpolatedLUT.add(0.0, 0.0)
        angleInterpolatedLUT.add(67.5, 0.25)
        angleInterpolatedLUT.add(135.0, 0.5)
        angleInterpolatedLUT.add(202.5, 0.75)
        angleInterpolatedLUT.add(270.0, 1.0)
        angleInterpolatedLUT.createLUT()
    }
}