package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.CommandScheduler
import com.seattlesolvers.solverslib.command.Robot
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.command.WaitCommand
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
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants.Telemetry.pTelemetry
import org.firstinspires.ftc.teamcode.utils.extensions.a
import org.firstinspires.ftc.teamcode.utils.extensions.b
import org.firstinspires.ftc.teamcode.utils.extensions.dpadDown
import org.firstinspires.ftc.teamcode.utils.extensions.dpadLeft
import org.firstinspires.ftc.teamcode.utils.extensions.dpadUp
import org.firstinspires.ftc.teamcode.utils.extensions.leftBumper
import org.firstinspires.ftc.teamcode.utils.extensions.onFalse
import org.firstinspires.ftc.teamcode.utils.extensions.onTrue
import org.firstinspires.ftc.teamcode.utils.extensions.rightBumper
import org.firstinspires.ftc.teamcode.utils.extensions.x
import org.firstinspires.ftc.teamcode.utils.extensions.y
import java.util.Optional

class Robot(private val alliance: Alliance, private val hardwareMap: HardwareMap, private val telemetry: Telemetry, private val controller: GamepadEx): Robot() {

    enum class RingStages(val firstJPose: Double) {
        BOTTOM(575.0), MIDDLE(160.0), TOP(265.0)
    }

    /* Declare your subsystems here */
    private lateinit var imu: RevHubImu
    lateinit var drive: TankDrive
    lateinit var joint: Joint
//
    lateinit var rightServo: PositionServo
    lateinit var leftServo: PositionServo
    lateinit var claw: StandardClaw

    /* Call the subsystemInitialization method, done in class init */
    init {
        subsystemInitialization()
    }

    /* Initialize your subsystems here */
    fun subsystemInitialization() {
        imu = RevHubImu(hardwareMap)
        drive = TankDrive(hardwareMap, imu.getYaw(), Pose2d())
        joint = Joint(hardwareMap)
        rightServo = PositionServo(hardwareMap, Optional.of("rightServo"), Optional.of(false))
        leftServo = PositionServo(hardwareMap, Optional.of("leftServo"), Optional.of(true))
        claw = StandardClaw(leftServo, rightServo)
//        claw = PositionServo(hardwareMap, Optional.of("clawServo"), Optional.of(false))
    }

    /* Initialize your teleop controller commands here, set Chassis alliance */
    fun initTeleOp() {
        drive.defaultCommand = drive.driveCMD(
            { controller.leftY * TankDriveConstants.Control.FORWARD_MULTIPLIER },
            { controller.rightX * TankDriveConstants.Control.TURN_MULTIPLIER }
        )

        controller.rightBumper()
            .onTrue(claw.openClawCMD())
            .onFalse(claw.closeClawOrbCMD())

        controller.dpadUp()
            .onTrue(joint.modifyAngleCMD(5.0))

        controller.dpadDown()
            .onTrue(joint.modifyAngleCMD(-5.0))

        // TODO Uncomment commands
        controller.y()
            .onTrue(goToStageCMD(RingStages.TOP))

        controller.b()
            .onTrue(goToStageCMD(RingStages.MIDDLE))

        controller.a()
            .onTrue(goToStageCMD(RingStages.BOTTOM))

        controller.x()
            .onTrue(joint.setAngleCMD(0.0))

        controller.dpadLeft()
            .onTrue(claw.retractCMD())
    }

    /* Initialize your auto commands here, set chassis alliance and starting pose */
    fun initAuto(startingPose: Pose2d) {

    }

    override fun run() {
        CommandScheduler.getInstance().run()
        //joint.logTelemetry()
        //drive.logTelemetry()
        //imu.logTelemetry()
        pTelemetry.update(telemetry)
    }

    /* When the teleop ends, declare what to do */
    fun onEnd() {}

    // TODO Uncomment commands
    fun goToStageCMD(stage: RingStages): Command {
        return joint.setAngleCMD(stage.firstJPose)
    }

    fun initialCMD(): Command {
        return SequentialCommandGroup(
            joint.setAngleCMD(100.0),
            WaitCommand(200),
            claw.openClawCMD()
        )
    }
}