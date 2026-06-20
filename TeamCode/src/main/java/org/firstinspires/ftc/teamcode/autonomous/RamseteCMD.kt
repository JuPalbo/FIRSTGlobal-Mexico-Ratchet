package org.firstinspires.ftc.teamcode.autonomous

import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.CommandBase
import com.seattlesolvers.solverslib.controller.wpilibcontroller.RamseteController
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.ChassisSpeeds
import com.seattlesolvers.solverslib.trajectory.Trajectory
import com.seattlesolvers.solverslib.util.Timing
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDrive
import java.util.concurrent.TimeUnit
import java.util.function.BooleanSupplier

class RamseteCMD(private val tankDrive: TankDrive, private val trajectory: Trajectory): CommandBase() {

    private var autoController: RamseteController = RamseteController(AutoConstants.Tunables.b, AutoConstants.Tunables.zeta)

    private var timer: Timing.Timer = Timing.Timer(30000L, TimeUnit.MILLISECONDS)

    override fun initialize() {
        timer.start()
    }

    override fun execute() {
        //autoController = RamseteController(AutoConstants.Tunables.b, AutoConstants.Tunables.zeta)
        val desiredState = trajectory.sample(timer.elapsedTime().toDouble() / 1000.0)
        val velocity = autoController.calculate(tankDrive.getPose().get(), desiredState)
        tankDrive.runVelocity(velocity)
    }

    override fun end(interrupted: Boolean) {
        tankDrive.runVelocity(ChassisSpeeds())
    }

    override fun isFinished(): Boolean {
        return timer.done()
    }
}