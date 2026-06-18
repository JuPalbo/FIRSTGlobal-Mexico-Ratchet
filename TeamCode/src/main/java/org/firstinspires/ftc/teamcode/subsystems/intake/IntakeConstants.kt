package org.firstinspires.ftc.teamcode.subsystems.intake

import com.bylazar.configurables.annotations.Configurable
import com.seattlesolvers.solverslib.hardware.motors.Motor

object IntakeConstants {

    object Identification {
        const val LEAD_MOTOR_ID = "intakeMotor"
    }

    @Configurable
    object Configuration {
        @JvmField
        val motorInverted = false

        val zeroPowerBehavior = Motor.ZeroPowerBehavior.FLOAT

        val runMode = Motor.RunMode.RawPower
    }
}