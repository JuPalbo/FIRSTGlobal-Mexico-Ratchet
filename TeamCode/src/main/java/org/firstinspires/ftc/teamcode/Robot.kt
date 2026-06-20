package org.firstinspires.ftc.teamcode

import android.text.Selection
import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.CommandScheduler
import com.seattlesolvers.solverslib.command.ParallelCommandGroup
import com.seattlesolvers.solverslib.command.Robot
import com.seattlesolvers.solverslib.command.SelectCommand
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.command.SubsystemBase
import com.seattlesolvers.solverslib.command.WaitCommand
import com.seattlesolvers.solverslib.command.WaitUntilCommand
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import com.seattlesolvers.solverslib.geometry.Pose2d
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.subsystems.gyroscope.RevHubImu
import org.firstinspires.ftc.teamcode.subsystems.joint.Joint
import org.firstinspires.ftc.teamcode.subsystems.servo.PositionServo
import org.firstinspires.ftc.teamcode.subsystems.servo.StandardClaw
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDrive
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDriveConstants
import org.firstinspires.ftc.teamcode.utils.Alliance
import org.firstinspires.ftc.teamcode.utils.Angle
import org.firstinspires.ftc.teamcode.utils.LinearVelocity
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants.Telemetry.pTelemetry
import org.firstinspires.ftc.teamcode.utils.extensions.a
import org.firstinspires.ftc.teamcode.utils.extensions.b
import org.firstinspires.ftc.teamcode.utils.extensions.dpadDown
import org.firstinspires.ftc.teamcode.utils.extensions.dpadUp
import org.firstinspires.ftc.teamcode.utils.extensions.leftBumper
import org.firstinspires.ftc.teamcode.utils.extensions.onFalse
import org.firstinspires.ftc.teamcode.utils.extensions.onTrue
import org.firstinspires.ftc.teamcode.utils.extensions.rightBumper
import org.firstinspires.ftc.teamcode.utils.extensions.x
import org.firstinspires.ftc.teamcode.utils.extensions.y
import java.util.Optional
import java.util.function.Supplier
import kotlin.collections.mapOf

class Robot(private val alliance: Alliance, private val hardwareMap: HardwareMap, private val telemetry: Telemetry, private val controller: GamepadEx): Robot() {

    enum class RingStages(val firstJPose: Double, val secondJPose: Angle) {
        BOTTOM(0.0, Angle.fromDegrees(0.0)), MIDDLE(0.0, Angle.fromDegrees(0.0)), TOP(0.0, Angle.fromDegrees(0.0))
    }

    /* Declare your subsystems here */
    private lateinit var imu: RevHubImu
    lateinit var drive: TankDrive
//    lateinit var joint: Joint
//
//    lateinit var claw: PositionServo

    /* Call the subsystemInitialization method, done in class init */
    init {
        subsystemInitialization()
    }

    /* Initialize your subsystems here */
    fun subsystemInitialization() {
        imu = RevHubImu(hardwareMap)
        drive = TankDrive(hardwareMap, imu.getYaw(), Pose2d())
//        joint = Joint(hardwareMap)
//        claw = PositionServo(hardwareMap, Optional.of("clawServo"), Optional.of(false))
    }

    /* Initialize your teleop controller commands here, set Chassis alliance */
    fun initTeleOp() {
        drive.defaultCommand = drive.driveCMD(
            { controller.leftY * TankDriveConstants.Control.FORWARD_MULTIPLIER },
            { controller.rightX * TankDriveConstants.Control.TURN_MULTIPLIER }
        )

        // TODO Uncomment commands
//        controller.y()
//            .onTrue(goToStageCMD(RingStages.TOP))
//
//        controller.b()
//            .onTrue(goToStageCMD(RingStages.MIDDLE))
//
//        controller.a()
//            .onTrue(goToStageCMD(RingStages.BOTTOM))
//
//        controller.rightBumper()
//            .onTrue(openClawCMD())
//            .onFalse(closeClawCMD())
    }

    /* Initialize your auto commands here, set chassis alliance and starting pose */
    fun initAuto(startingPose: Pose2d) {

    }

    override fun run() {
//        CommandScheduler.getInstance().run()
        drive.logTelemetry()
        pTelemetry.update(telemetry)
    }

    /* When the teleop ends, declare what to do */
    fun onEnd() {}

    fun driveCMD(forwardVelocity: LinearVelocity, angularVelocity: LinearVelocity): Command {
        return drive.driveCMD({ forwardVelocity.mps }, { angularVelocity.mps })
    }

    // TODO Uncomment commands
    fun goToStageCMD(stage: RingStages): Command {
        return SequentialCommandGroup(
//            secondJoint.setPositionCMD(stage.secondJPose),
//            WaitCommand(800),
//            joint.setAngleCMD(stage.firstJPose)
        )
    }

    // TODO Change return type to command
    fun openClawCMD(): Unit {
        //return claw.openClawCMD()
    }

    fun closeClawCMD(): Unit {
        //return claw.closeClawCMD()
    }
}