package org.firstinspires.ftc.teamcode.subsystems.shooter

import androidx.core.util.Supplier
import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.hardware.motors.MotorEx
import org.firstinspires.ftc.teamcode.utils.AngularVelocity
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants.PhysicalDescription.MAX_VELOCITY
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants.PhysicalDescription.MIN_VELOCITY
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants.Telemetry.pTelemetry

class Shooter(private val hardwareMap: HardwareMap) {

    private lateinit var motor: MotorEx

    init {
        configureMotor()
    }

    private fun setVelocity(velocity: AngularVelocity) {
        val clampedVelocity = velocity.rps.coerceIn(MIN_VELOCITY.rps, MAX_VELOCITY.rps)

        val transformedVelocity = clampedVelocity * ShooterConstants.PhysicalDescription.GEAR_RATIO

        val velocityInTicksPerSecond = transformedVelocity * ShooterConstants.PhysicalDescription.COUNTS_PER_ROTATION

        motor.velocity = velocityInTicksPerSecond
    }

    private fun setVelocityCMD(velocity: AngularVelocity): Command {
        return InstantCommand({ setVelocity(velocity) })
    }

    fun getVelocity(): Supplier<AngularVelocity> {
        val ticksPerSecond = motor.velocity

        val motorRPMs = ticksPerSecond / ShooterConstants.PhysicalDescription.COUNTS_PER_ROTATION * 60.0

        val subsystemRPMs = motorRPMs * ShooterConstants.PhysicalDescription.GEAR_RATIO

        return { AngularVelocity.fromRpm(subsystemRPMs) }
    }

    fun logTelemetry() {
        pTelemetry.addData("Shooter velocity RPM", getVelocity().get().rpm)
    }

    private fun configureMotor() {
        motor = MotorEx(hardwareMap, ShooterConstants.Identification.SHOOTER_MOTOR_ID)
        motor.setRunMode(ShooterConstants.Configuration.runMode)
        motor.inverted = ShooterConstants.Configuration.inverted
        motor.setZeroPowerBehavior(ShooterConstants.Configuration.zeroPowerBehavior)
    }
}