package org.firstinspires.ftc.teamcode.subsystems.servo

import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx

class ContinuousRotationServo(private val hardwareMap: HardwareMap, private val servoId: String) {

    private lateinit var servo: CRServoEx

    init {
        configureServo()
    }

    private fun enableServo() {
        servo.set(1.0)
    }

    private fun disableServo() {
        servo.set(0.0)
    }

    fun enableServoCMD(): Command {
        return InstantCommand({ enableServo() })
    }

    fun disableServoCMD(): Command {
        return InstantCommand({ disableServo() })
    }

    fun configureServo() {
        servo = CRServoEx(hardwareMap, servoId)
        servo.setInverted(ServoConstants.Configuration.inverted)
        servo.setRunMode(ServoConstants.Configuration.runMode)
    }
}