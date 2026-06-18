package org.firstinspires.ftc.teamcode.subsystems.tankdrive

import java.util.function.DoubleSupplier
import androidx.core.util.Supplier
import com.qualcomm.robotcore.hardware.HardwareMap

import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.RunCommand
import com.seattlesolvers.solverslib.command.SubsystemBase
import com.seattlesolvers.solverslib.geometry.Pose2d
import com.seattlesolvers.solverslib.geometry.Rotation2d
import com.seattlesolvers.solverslib.hardware.motors.Motor
import com.seattlesolvers.solverslib.hardware.motors.MotorEx
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.ChassisSpeeds
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.DifferentialDriveKinematics
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.DifferentialDriveOdometry

import org.firstinspires.ftc.teamcode.utils.Angle
import org.firstinspires.ftc.teamcode.utils.LinearVelocity
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDriveConstants.PhysicalCharacteristics.MIN_MOTOR_VELOCITY
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDriveConstants.PhysicalCharacteristics.MAX_MOTOR_VELOCITY
import org.firstinspires.ftc.teamcode.utils.Distance
import org.firstinspires.ftc.teamcode.utils.extensions.setVelocityCoefficients
import org.firstinspires.ftc.teamcode.utils.extensions.setVelocityFeedforward

class TankDrive(private val hardwareMap: HardwareMap, private val rotationSupplier: Supplier<Angle>, startingPose: Pose2d): SubsystemBase() {

    // ------ Motor Declaration ------ //
    private lateinit var rightMotor: MotorEx
    private lateinit var leftMotor: MotorEx

    // ------ Kinematics and Odometry Initialization ------ //

    private val kinematics = DifferentialDriveKinematics(TankDriveConstants.PhysicalCharacteristics.TRACK_WIDTH.meters)

    private val odometry = DifferentialDriveOdometry(
        Rotation2d(rotationSupplier.get().radians),
        startingPose
    )

    /**
     * Called upon the creation of [TankDrive]
     */
    init {
        configureMotors()
    }

    /**
     * Called every loop
     */
    override fun periodic() {
        // Update tunables
        updateConfigurables()
        // Update odometry
        odometry.update(
            Rotation2d(rotationSupplier.get().radians),
            getEncoderDistance(leftMotor).meters,
            getEncoderDistance(rightMotor).meters
        )
    }

    // ------ Runables ------ //

    /**
     * Raw power only
     */
    private fun arcadeDrive(forward: Double, turn: Double) {
        // Differential drive logic
        rightMotor.set(forward + turn)
        leftMotor.set(forward - turn)
    }

    /**
     * Set a linear velocity to a motor
     */
    private fun setMotorVelocity(motor: MotorEx, speed: LinearVelocity) {
        // Transform linear to angular velocity
        val angularVelocity = speed.toAngularVelocity(TankDriveConstants.PhysicalCharacteristics.WHEEL_RADIUS)

        // Clamp velocity into our wheel's max achievable velocity
        val clampedVelocity = angularVelocity.rpm.coerceIn(MIN_MOTOR_VELOCITY.rpm, MAX_MOTOR_VELOCITY.rpm)

        // Transform into motor velocity
        val transformedVelocity = clampedVelocity * TankDriveConstants.PhysicalCharacteristics.GEAR_RATIO

        // Convert to ticks per second
        val ticksVelocity = (transformedVelocity / 60.0) * TankDriveConstants.PhysicalCharacteristics.COUNTS_PER_REV

        // Set velocity
        motor.velocity = ticksVelocity
    }

    /**
     * Set a [ChassisSpeeds] to our chassis
     */
    private fun runVelocity(speeds: ChassisSpeeds) {
        // Chassis speeds to wheel speeds
        val wheelSpeeds = kinematics.toWheelSpeeds(speeds)

        // Each side velocity
        val leftVelocity = LinearVelocity.fromMps(wheelSpeeds.leftMetersPerSecond)
        val rightVelocity = LinearVelocity.fromMps(wheelSpeeds.rightMetersPerSecond)

        // Set their respective velocities
        setMotorVelocity(leftMotor, leftVelocity)
        setMotorVelocity(rightMotor, rightVelocity)
    }

    // ------ Commands ------ //

    /**
     * Raw power command
     */
    fun arcadeDriveCommand(forward: DoubleSupplier, turn: DoubleSupplier): Command {
        return RunCommand({
            arcadeDrive(forward.asDouble, turn.asDouble)
        })
            .addRequirements(this)
            .beforeStarting(
                Runnable{
                    rightMotor.setRunMode(Motor.RunMode.RawPower)
                    leftMotor.setRunMode(Motor.RunMode.RawPower)
                }
            )
    }

    /**
     * Run a [ChassisSpeeds] taking into account the max velocity
     */
    fun driveCMD(forward: DoubleSupplier, turn: DoubleSupplier): Command {
        // Taking into account the maximum chassis velocity
        val forwardVelocity = forward.asDouble * TankDriveConstants.PhysicalCharacteristics.LINEAR_VELOCITY.mps
        val turnVelocity = turn.asDouble * TankDriveConstants.PhysicalCharacteristics.ANGULAR_VELOCITY.radPerSec

        return RunCommand({
            runVelocity(
                ChassisSpeeds(
                    forwardVelocity,
                    0.0,
                    turnVelocity
                )
            )
        })
            .addRequirements(this)
            .beforeStarting(Runnable{
                rightMotor.setRunMode(Motor.RunMode.VelocityControl)
                leftMotor.setRunMode(Motor.RunMode.VelocityControl)
            })
    }

    /**
     * Reset the [odometry] with a given [Pose2d]
     */
    fun setPose(pose: Pose2d) {
        odometry.resetPosition(pose, Rotation2d(rotationSupplier.get().radians))
    }

    /**
     * Get the motor's encoder [Distance] useful to update odometry
     */
    private fun getEncoderDistance(motor: MotorEx): Distance {
        // Motor position in ticks
        val encoderPositionInTicks = motor.currentPosition

        // Motor traveled angle
        val encoderTraveledAngle = Angle.fromRotations(encoderPositionInTicks / TankDriveConstants.PhysicalCharacteristics.COUNTS_PER_REV)

        val wheelTraveledAngle = Angle.fromRotations(encoderTraveledAngle.rotations / TankDriveConstants.PhysicalCharacteristics.GEAR_RATIO)
        // Angle to distance using wheel radius
        val wheelTraveledDistance = wheelTraveledAngle.toDistance(TankDriveConstants.PhysicalCharacteristics.WHEEL_RADIUS)

        // Transform to robot
        return  wheelTraveledDistance
    }

    /**
     * Returns the robot's pose
     */
    fun getPose(): Supplier<Pose2d> {
        return { odometry.poseMeters }
    }

    /**
     * Update Panels Configurables
     */
    private fun updateConfigurables() {
        rightMotor.inverted = TankDriveConstants.Configuration.rightMotorInverted
        leftMotor.inverted = TankDriveConstants.Configuration.leftMotorInverted

        rightMotor.setVelocityCoefficients(TankDriveConstants.Tunables.rightDriveCoefficients)
        rightMotor.setVelocityFeedforward(TankDriveConstants.Tunables.rightDriveFeedForward)
        leftMotor.setVelocityCoefficients(TankDriveConstants.Tunables.leftDriveCoefficients)
        leftMotor.setVelocityFeedforward(TankDriveConstants.Tunables.leftDriveFeedForward)
    }

    /**
     * Configure motors
     */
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