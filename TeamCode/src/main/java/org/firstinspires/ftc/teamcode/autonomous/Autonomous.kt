package org.firstinspires.ftc.teamcode.autonomous

import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.RunCommand
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.controller.PIDFController
import com.seattlesolvers.solverslib.geometry.Pose2d
import com.seattlesolvers.solverslib.geometry.Translation2d
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDrive
import org.firstinspires.ftc.teamcode.utils.Angle
import org.firstinspires.ftc.teamcode.utils.Distance
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.max

class PathingTankDrive(private val tankDrive: TankDrive) {

    private var driveController = PIDFController(AutoConstants.Tunables.driveCoefficients)

    private var targetDistance = Distance.fromMeters(0.0)
    private var turnController = PIDFController(AutoConstants.Tunables.turnCoefficients)

    private var targetAngle = Angle.fromRadians(0.0)

    private var maxPower = 1.0

    private fun forwardBy(distance: Distance): Command {
        return RunCommand({
            driveController.setPoint = distance.meters
            targetDistance = Distance.fromMeters(driveController.setPoint)

            val velocity = driveController.calculate(tankDrive.getPose().get().x)

            tankDrive.driveCMD({ velocity * maxPower }, { 0.0 })
        })
            .interruptOn { tankDrive.getPose().get().x < 0.1 }
    }

    private fun turnBy(angle: Angle): Command {
        return RunCommand({
            turnController.setPoint = angle.degrees
            targetAngle = Angle.fromDegrees(turnController.setPoint)

            val velocity = turnController.calculate(tankDrive.getPose().get().heading)

            tankDrive.driveCMD({ 0.0 }, { velocity * maxPower })
        })
            .interruptOn { tankDrive.getPose().get().heading < 0.3 }
    }

    fun setMaxPower(newPower: Double) {
        maxPower = newPower
    }

    fun update(): RunCommand {
        return RunCommand({
            driveController.setPIDF(
                AutoConstants.Tunables.driveCoefficients.p,
                AutoConstants.Tunables.driveCoefficients.i,
                AutoConstants.Tunables.driveCoefficients.d,
                AutoConstants.Tunables.driveCoefficients.f
            )

            turnController.setPIDF(
                AutoConstants.Tunables.turnCoefficients.p,
                AutoConstants.Tunables.turnCoefficients.i,
                AutoConstants.Tunables.turnCoefficients.d,
                AutoConstants.Tunables.turnCoefficients.f
            )
        })
    }
}