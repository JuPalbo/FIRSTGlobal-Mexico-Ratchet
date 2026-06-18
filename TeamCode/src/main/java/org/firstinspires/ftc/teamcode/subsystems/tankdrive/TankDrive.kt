package org.firstinspires.ftc.teamcode.subsystems.tankdrive

import androidx.core.util.Supplier
import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.RunCommand
import com.seattlesolvers.solverslib.command.SubsystemBase
import com.seattlesolvers.solverslib.geometry.Pose2d
import com.seattlesolvers.solverslib.geometry.Rotation2d
import com.seattlesolvers.solverslib.hardware.motors.MotorEx
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.ChassisSpeeds
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.DifferentialDriveKinematics
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.DifferentialDriveOdometry
import org.firstinspires.ftc.teamcode.utils.Angle
import org.firstinspires.ftc.teamcode.utils.LinearVelocity
import org.firstinspires.ftc.teamcode.utils.toAngularVelocity
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDriveConstants.PhysicalCharacteristics.MIN_MOTOR_VELOCITY
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDriveConstants.PhysicalCharacteristics.MAX_MOTOR_VELOCITY
import org.firstinspires.ftc.teamcode.utils.extensions.setVelocityCoefficients
import org.firstinspires.ftc.teamcode.utils.extensions.setVelocityFeedforward
import java.util.function.DoubleSupplier

class TankDrive(private val hardwareMap: HardwareMap, private val rotationSupplier: Supplier<Angle>): SubsystemBase() {

    private lateinit var rightMotor: MotorEx
    private lateinit var leftMotor: MotorEx

    private val kinematics = DifferentialDriveKinematics(TankDriveConstants.PhysicalCharacteristics.TRACK_WIDTH.meters)

    private val odometry = DifferentialDriveOdometry(
        Rotation2d(rotationSupplier.get().radians),
        Pose2d(0.0, 0.0, 0.0)
    )

    init {
        configureMotors()
    }

    override fun periodic() {
        updateConfigurables()
    }

    private fun setMotorVelocity(motor: MotorEx, speed: LinearVelocity) {
        val angularVelocity = speed.toAngularVelocity(TankDriveConstants.PhysicalCharacteristics.WHEEL_RADIUS)

        val clampedVelocity = angularVelocity.rpm.coerceIn(MIN_MOTOR_VELOCITY.rpm, MAX_MOTOR_VELOCITY.rpm)

        val transformedVelocity = clampedVelocity * TankDriveConstants.PhysicalCharacteristics.GEAR_RATIO

        val ticksVelocity = (transformedVelocity / 60.0) * TankDriveConstants.PhysicalCharacteristics.COUNTS_PER_REV

        motor.velocity = ticksVelocity
    }

    private fun runVelocity(speeds: ChassisSpeeds) {
        val wheelSpeeds = kinematics.toWheelSpeeds(speeds)

        val leftVelocity = LinearVelocity.fromMps(wheelSpeeds.leftMetersPerSecond)
        val rightVelocity = LinearVelocity.fromMps(wheelSpeeds.rightMetersPerSecond)

        setMotorVelocity(leftMotor, leftVelocity)
        setMotorVelocity(rightMotor, rightVelocity)
    }

    fun driveCMD(forward: DoubleSupplier, turn: DoubleSupplier): Command {
        val forwardVelocity = forward.asDouble * TankDriveConstants.PhysicalCharacteristics.LINEAR_VELOCITY.mps
        val turnVelocity = turn.asDouble * TankDriveConstants.PhysicalCharacteristics.ANGULAR_VELOCITY.radPerSec

        return RunCommand({
            runVelocity(ChassisSpeeds(forwardVelocity, 0.0, turnVelocity))
        })
    }

    private fun arcadeDrive(forward: Double, turn: Double) {
        rightMotor.set(forward + turn)
        leftMotor.set(forward - turn)
    }

    fun arcadeDriveCommand(forward: DoubleSupplier, turn: DoubleSupplier): Command {
        return RunCommand({
            arcadeDrive(forward.asDouble, turn.asDouble)
        }).addRequirements(this)
    }

    private fun updateConfigurables() {
        rightMotor.inverted = TankDriveConstants.Configuration.rightMotorInverted
        leftMotor.inverted = TankDriveConstants.Configuration.leftMotorInverted
    }

    private fun configureMotors() {
        rightMotor = MotorEx(hardwareMap, TankDriveConstants.Identification.RIGHT_MOTOR_ID)
        rightMotor.inverted = TankDriveConstants.Configuration.rightMotorInverted
        rightMotor.setRunMode(TankDriveConstants.Configuration.runMode)
        rightMotor.setZeroPowerBehavior(TankDriveConstants.Configuration.zeroPowerBehavior)
        rightMotor.setVelocityCoefficients(TankDriveConstants.Tunables.rightDriveCoefficients)
        rightMotor.setVelocityFeedforward(TankDriveConstants.Tunables.rightDriveFeedForward)

        leftMotor = MotorEx(hardwareMap, TankDriveConstants.Identification.LEFT_MOTOR_ID)
        leftMotor.inverted = TankDriveConstants.Configuration.leftMotorInverted
        leftMotor.setRunMode(TankDriveConstants.Configuration.runMode)
        leftMotor.setZeroPowerBehavior(TankDriveConstants.Configuration.zeroPowerBehavior)
        leftMotor.setVelocityCoefficients(TankDriveConstants.Tunables.leftDriveCoefficients)
        leftMotor.setVelocityFeedforward(TankDriveConstants.Tunables.leftDriveFeedForward)
    }
}