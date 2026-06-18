package org.firstinspires.ftc.teamcode.subsystems.tankdrive

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.PIDCoefficients
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward
import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.teamcode.utils.AngularVelocity
import org.firstinspires.ftc.teamcode.utils.Distance
import org.firstinspires.ftc.teamcode.utils.LinearVelocity

object TankDriveConstants {

    object Identification {
        const val RIGHT_MOTOR_ID = "rightMotor"
        const val LEFT_MOTOR_ID = "leftMotor"
    }

    object PhysicalCharacteristics {
        // Real value
        const val GEAR_RATIO = 12.0
        // Real value
        const val COUNTS_PER_REV = 28.0
        // TODO Measure the distance between the sets of wheels
        val TRACK_WIDTH = Distance.fromMeters(1.0)
        // Real value
        val WHEEL_RADIUS = Distance.fromInches((3.0 + (5.0/8.0)) / 2)
        // Real value
        val MAX_MOTOR_VELOCITY = AngularVelocity.fromRpm(6000.0 / 12.0)
        // Real value
        val MIN_MOTOR_VELOCITY = AngularVelocity.fromRpm(MAX_MOTOR_VELOCITY.rpm.unaryMinus())
        // Real value
        val LINEAR_VELOCITY = LinearVelocity(MAX_MOTOR_VELOCITY.radPerSec * WHEEL_RADIUS.meters)
        // Real value
        val ANGULAR_VELOCITY = AngularVelocity(LINEAR_VELOCITY.mps / WHEEL_RADIUS.meters)
    }

    @Configurable
    object Tunables {
        @JvmField
        var leftDriveCoefficients = PIDCoefficients(0.05, 0.0, 0.0)
        @JvmField
        var leftDriveFeedForward = SimpleMotorFeedforward(0.0, 0.1, 0.0)
        @JvmField
        var rightDriveCoefficients = PIDCoefficients(0.1, 0.0, 0.0)
        @JvmField
        var rightDriveFeedForward = SimpleMotorFeedforward(0.0, 0.1, 0.0)
    }

    @Configurable
    object Configuration {
        @JvmField
        val leftMotorInverted = false
        @JvmField
        val rightMotorInverted = true

        val runMode = Motor.RunMode.VelocityControl
        val zeroPowerBehavior = Motor.ZeroPowerBehavior.BRAKE
    }
}