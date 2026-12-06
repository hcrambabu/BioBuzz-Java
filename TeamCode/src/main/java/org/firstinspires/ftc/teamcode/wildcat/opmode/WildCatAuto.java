package org.firstinspires.ftc.teamcode.wildcat.opmode;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.wildcat.opmode.routines.BlueAudienceFlowerRoutine;
import org.firstinspires.ftc.teamcode.wildcat.opmode.routines.BlueAutonFlowerRoutine;
import org.firstinspires.ftc.teamcode.wildcat.opmode.routines.BlueAutonHiveRoutine;
import org.firstinspires.ftc.teamcode.wildcat.opmode.routines.RedAutonFlowerRoutine;
import org.firstinspires.ftc.teamcode.wildcat.opmode.routines.RedAutonHiveRoutine;
import org.firstinspires.ftc.teamcode.wildcat.opmode.routines.RedBackFlowerRoutine;
import org.firstinspires.ftc.teamcode.wildcat.robot.OpModeStorage;

/**
 * Unified Configurable Autonomous OpMode for FTC BioBuzz WildCat.
 * Select the start position on Driver Station during INIT using Gamepad1 D-pad Up/Down.
 * Dynamically instantiates the corresponding Strategy Routine class.
 */
@Autonomous(name = "WildCat Autonomous", group = "WildCat")
public class WildCatAuto extends CommonAutoOp {

    @Override
    public Command autoRoutine() {
        switch (OpModeStorage.startPosition) {
            case BLUE_BACK:
                return new BlueAutonHiveRoutine(this).autoRoutine();
            case BLUE_AUDIENCE_FLOWER:
                return new BlueAudienceFlowerRoutine(this).autoRoutine();
            case BLUE_AUDIENCE:
                return new BlueAutonFlowerRoutine(this).autoRoutine();
            case RED_AUDIENCE:
                return new RedAutonHiveRoutine(this).autoRoutine();
            case RED_BACK:
                return new RedAutonFlowerRoutine(this).autoRoutine();
            case RED_BACK_FLOWER:
                return new RedBackFlowerRoutine(this).autoRoutine();
            case FIELD_CENTER:
            case AUTO_END_POSE:
            default:
                return defaultTestRoutine();
        }
    }

    private Command defaultTestRoutine() {
        return sequential(
                waitMs(500),
                fireShooter()
        );
    }
}
