package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

public class ConstantsFromTests {
    // DONT CHANGE
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3324926714605243);
                Controller secondaryTranslationalForward = Controller.proportional(0.12284715773685656);
                Controller primaryTranslationalLateral = Controller.proportional(0.7023873618853863);
                Controller secondaryTranslationalLateral = Controller.proportional(0.25951336208068293);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010004060734982502));
                c.brake.set(Controller.proportionalFeedforward(0.008503451624735127));

                c.headingFeedback.set(Controller.proportional(4.476137460288087));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06921931567718387, 0.0039050261067849314));

                c.linearBrakeCoefficients.set(Matrix.diag(0.2905465716091588, 0.0552269559609672));
                c.quadraticBrakeCoefficients.set(Matrix.diag(-0.0027541529753367503, 0.0022218012943142755));

                c.maxAchievableForwardVelocity.set(90.43607702180873);
                c.maxAchievableStrafeVelocity.set(72.54560416352537);
                c.naturalForwardDeceleration.set(34.29609257899495);
                c.naturalStrafeDeceleration.set(69.29444010714538);

            }
    );
}
