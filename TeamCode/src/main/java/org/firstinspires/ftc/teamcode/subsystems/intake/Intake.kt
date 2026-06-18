package org.firstinspires.ftc.teamcode.subsystems.intake

import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.hardware.motors.MotorEx

class Intake(private val hardwareMap: HardwareMap) {

    private lateinit var motor: MotorEx

    init {
        configureMotors()
    }

    private fun enableIntake() {
        motor.set(1.0)
    }

    private fun disableIntake() {
        motor.set(0.0)
    }

    fun enableIntakeCMD(): Command {
        return InstantCommand({ enableIntake() })
    }

    fun disableIntakeCMD(): Command {
        return InstantCommand({ disableIntake() })
    }

    private fun configureMotors() {
        motor.inverted = IntakeConstants.Configuration.motorInverted
        motor.setZeroPowerBehavior(IntakeConstants.Configuration.zeroPowerBehavior)
        motor.setRunMode(IntakeConstants.Configuration.runMode)
    }
}