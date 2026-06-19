package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.CommandScheduler
import com.seattlesolvers.solverslib.command.ParallelCommandGroup
import com.seattlesolvers.solverslib.command.Robot
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import com.seattlesolvers.solverslib.geometry.Pose2d
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.subsystems.gyroscope.RevHubImu
import org.firstinspires.ftc.teamcode.subsystems.joint.Joint
import org.firstinspires.ftc.teamcode.subsystems.servo.PositionServo
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDrive
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDriveConstants
import org.firstinspires.ftc.teamcode.utils.Alliance
import org.firstinspires.ftc.teamcode.utils.Angle
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants.Telemetry.pTelemetry
import org.firstinspires.ftc.teamcode.utils.extensions.a
import org.firstinspires.ftc.teamcode.utils.extensions.onFalse
import org.firstinspires.ftc.teamcode.utils.extensions.onTrue
import org.firstinspires.ftc.teamcode.utils.extensions.rightBumper
import java.util.Optional

class Robot(private val alliance: Alliance, private val hardwareMap: HardwareMap, private val telemetry: Telemetry, private val controller: GamepadEx): Robot() {

    /* Declare your subsystems here */
    private lateinit var imu: RevHubImu
    private lateinit var drive: TankDrive

    private lateinit var arm: Joint

    private lateinit var leftServo: PositionServo

    private lateinit var rightServo: PositionServo

    /* Call the subsystemInitialization method, done in class init */
    init {
        subsystemInitialization()
    }

    /* Initialize your subsystems here */
    fun subsystemInitialization() {
        imu = RevHubImu(hardwareMap)
        drive = TankDrive(hardwareMap, imu.getYaw(), Pose2d())
        arm = Joint(hardwareMap)
        leftServo = PositionServo(hardwareMap, Optional.of("leftServo"), Optional.of(false))
        rightServo = PositionServo(hardwareMap, Optional.of("rightServo"), Optional.of(true))
    }

    /* Initialize your teleop controller commands here, set Chassis alliance */
    fun initTeleOp() {
        drive.defaultCommand = drive.driveCMD(
            { controller.leftY * TankDriveConstants.Control.FORWARD_MULTIPLIER },
            { controller.rightX * TankDriveConstants.Control.TURN_MULTIPLIER }
        )

        controller.a()
            .onTrue(openClawCMD())
            .onFalse(closeClawCMD())

        controller.rightBumper()
            .onTrue(moveTo(Angle.fromDegrees(90.0)))
            .onFalse(moveTo(Angle.fromDegrees(0.0)))
    }

    /* Initialize your auto commands here, set chassis alliance and starting pose */
    fun initAuto() {
        // TODO Set starting position auto
    }

    override fun run() {
        CommandScheduler.getInstance().run()
        arm.logTelemetry()
        drive.logTelemetry()
        imu.logTelemetry()
        pTelemetry.update(telemetry)
    }

    /* When the teleop ends, declare what to do */
    fun onEnd() {}

    fun openClawCMD(): Command {
        return ParallelCommandGroup(
            leftServo.setPositionCMD(Angle.fromDegrees(90.0)),
            rightServo.setPositionCMD(Angle.fromDegrees(90.0))
        )
    }

    fun closeClawCMD(): Command {
        return ParallelCommandGroup(
            leftServo.setPositionCMD(Angle.fromDegrees(0.0)),
            rightServo.setPositionCMD(Angle.fromDegrees(0.0))
        )
    }

    fun moveTo(angle: Angle): Command {
        return arm.setAngleCMD(angle)
    }
}