package org.firstinspires.ftc.teamcode.autonomous

import com.seattlesolvers.solverslib.command.CommandBase
import com.seattlesolvers.solverslib.controller.wpilibcontroller.RamseteController
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.ChassisSpeeds
import com.seattlesolvers.solverslib.trajectory.Trajectory
import com.seattlesolvers.solverslib.util.Timing
import org.firstinspires.ftc.teamcode.Robot
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDrive
import java.util.concurrent.TimeUnit

class RamseteCMD(private val tankDrive: TankDrive, private val trajectory: Trajectory): CommandBase() {

    private var autoController: RamseteController

    private var timer: Timing.Timer

    init {
        addRequirements(tankDrive)
        autoController = RamseteController(AutoConstants.Tunables.b, AutoConstants.Tunables.zeta)
        timer = Timing.Timer(30L, TimeUnit.SECONDS)
    }

    override fun initialize() {
        timer.start()
    }

    override fun execute() {
        //autoController = RamseteController(AutoConstants.Tunables.b, AutoConstants.Tunables.zeta)
        val desiredState = trajectory.sample(timer.elapsedTime().toDouble())
        val velocity = autoController.calculate(tankDrive.getPose().get(), desiredState)
        tankDrive.driveCMD(velocity)
    }

    override fun end(interrupted: Boolean) {
        tankDrive.driveCMD(ChassisSpeeds())
    }

    override fun isFinished(): Boolean {
        return timer.done()
    }
}