package org.firstinspires.ftc.teamcode.subsystems.shooter

import com.bylazar.configurables.annotations.Configurable
import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.teamcode.utils.AngularVelocity

object ShooterConstants {

    object Identification {
        const val SHOOTER_MOTOR_ID = "shooterMotor"
    }

    object PhysicalDescription {
        const val COUNTS_PER_ROTATION = 28
        const val GEAR_RATIO = 1.0
        val MAX_VELOCITY = AngularVelocity.fromRpm(6000.0 / GEAR_RATIO)
        val MIN_VELOCITY = AngularVelocity.fromRpm(6000.0 / GEAR_RATIO)
    }

    @Configurable
    object Configuration {
        @JvmField
        var inverted = true

        val runMode = Motor.RunMode.VelocityControl
        val zeroPowerBehavior = Motor.ZeroPowerBehavior.FLOAT
    }
}