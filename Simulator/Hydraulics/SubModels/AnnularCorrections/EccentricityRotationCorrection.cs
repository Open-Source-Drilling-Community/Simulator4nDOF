namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections
{
    /// <summary>
    /// Eccentricity and rotation factors on the frictional gradient of a concentric annulus, from sections 2.1.1.6 and
    /// 2.1.1.7 of E. Cayeux's Dr. Philos. thesis (University of Stavanger, 2019), which is reference [26] of Cayeux,
    /// OMAE2026-176602: (dp/ds)_ecc+rot ≈ C_rot·C_ecc·(dp/ds)_conc (thesis eq. 24). The concentric gradient includes the
    /// clinging of the moving string (thesis eq. 29), through the inner-wall velocity of the friction law.
    /// </summary>
    /// <remarks>
    /// <list type="bullet">
    ///   <item><b>Eccentricity</b>, e = 2r/(d_w − d_o), κ = d_o/d_w. Laminar, Haciislamoglu and Langlinais (1990), thesis
    ///   eq. (22): C = 1 − 0.072·(e/n)·κ^0.8454 − 1.5·e²√n·κ^0.1852 + 0.96·e³√n·κ^0.2527. Turbulent, Haciislamoglu and
    ///   Cartalos (1994), eq. (23): C = 1 − 0.048·(e/n)·κ^0.8454 − (2/3)·e²√n·κ^0.1852 + 0.285·e³√n·κ^0.2527. In transition
    ///   they are blended with the turbulence weight of the friction law, the turbulent share of the Churchill blend of Reed
    ///   and Pilehvari. n is the generalised flow-behaviour index n′.</item>
    ///   <item><b>Rotation</b>, fitted to full-scale measurements on the Ullrigg test rig, eq. (25) and (26):
    ///   C_rot = 1 + max(0, 1.639 − 394.63/Re′)·√Ta/Re′ with Ta = d_o·(d_w − d_o)³/16·(ρ·θ̇/(2π·μ_eff))². Re′ is the Reynolds
    ///   number of Reed and Pilehvari, 8ρv²/τ_w, and μ_eff the apparent viscosity at the wall behind it, τ_w/(8v/D_eff)
    ///   (decision 1 of stage 7).</item>
    ///   <item><b>Limits</b> (decision 2 of stage 7): e is limited to 1 and κ is extrapolated; n′ is held in [0.4, 1], below
    ///   which eq. (22) can turn negative; Ta is held at 420 000; Re′ is not limited, since eq. (25) vanishes below
    ///   Re′ = 241. Every input outside the range its correlation was fitted on is reported in
    ///   <see cref="AnnularCorrection.OutsideFittedRange"/>, when its factor differs from 1.</item>
    /// </list>
    /// </remarks>
    public sealed class EccentricityRotationCorrection : IAnnularFlowCorrection
    {
        /// <summary>Largest eccentricity of the fits.</summary>
        public const double FittedEccentricityMaximum = 0.95;
        /// <summary>Smallest diameter ratio of the fits.</summary>
        public const double FittedDiameterRatioMinimum = 0.3;
        /// <summary>Largest diameter ratio of the fits.</summary>
        public const double FittedDiameterRatioMaximum = 0.9;
        /// <summary>Smallest flow-behaviour index of the fits; n′ is held there.</summary>
        public const double FittedFlowBehaviourIndexMinimum = 0.4;
        /// <summary>Largest flow-behaviour index of the fits; n′ is held there.</summary>
        public const double FittedFlowBehaviourIndexMaximum = 1.0;
        /// <summary>
        /// Margin on the fitted range of n′ before it is reported: a Newtonian fluid seen through a tabulated flow curve
        /// can report n′ a little above 1.
        /// </summary>
        public const double FlowBehaviourIndexTolerance = 0.005;
        /// <summary>Largest Reynolds number in the graphs of Haciislamoglu and Cartalos (1994), as the thesis reports it.</summary>
        public const double FittedTurbulentReynoldsNumberMaximum = 10000.0;
        /// <summary>Smallest Reynolds number of the rotation fit.</summary>
        public const double FittedRotationReynoldsNumberMinimum = 10.0;
        /// <summary>Largest Reynolds number of the rotation fit.</summary>
        public const double FittedRotationReynoldsNumberMaximum = 2000.0;
        /// <summary>Largest Taylor number of the rotation fit; Ta is held there.</summary>
        public const double FittedTaylorNumberMaximum = 420000.0;

        /// <summary>Applies the eccentricity factor C_ecc (default true).</summary>
        public bool Eccentricity { get; init; } = true;

        /// <summary>Applies the rotation factor C_rot (default true).</summary>
        public bool Rotation { get; init; } = true;

        /// <inheritdoc/>
        public AnnularCorrection Evaluate(in AnnularFlowContext context)
        {
            double factor = 1.0;
            AnnularCorrectionRange outside = AnnularCorrectionRange.Within;
            double kappa = context.OuterDiameter > 0.0 ? context.InnerDiameter / context.OuterDiameter : 0.0;
            double eccentricity = Math.Clamp(double.IsFinite(context.Eccentricity) ? context.Eccentricity : 0.0, 0.0, 1.0);
            double reynolds = context.ReynoldsNumber;
            double taylor = 0.0;
            if (Eccentricity && eccentricity > 0.0 && kappa > 0.0 && kappa < 1.0)
            {
                // n′ held in the range of the fits; without a reported n′ the fluid is taken as Newtonian
                double index = context.FlowBehaviourIndex > 0.0 ? context.FlowBehaviourIndex : 1.0;
                double held = Math.Clamp(index, FittedFlowBehaviourIndexMinimum, FittedFlowBehaviourIndexMaximum);
                double weight = Math.Clamp(double.IsFinite(context.TurbulenceWeight) ? context.TurbulenceWeight : 0.0, 0.0, 1.0);
                double laminar = LaminarEccentricityFactor(eccentricity, held, kappa);
                double turbulent = weight > 0.0 ? TurbulentEccentricityFactor(eccentricity, held, kappa) : laminar;
                factor *= (1.0 - weight) * laminar + weight * turbulent;
                if (eccentricity > FittedEccentricityMaximum)
                    outside |= AnnularCorrectionRange.Eccentricity;
                if (kappa < FittedDiameterRatioMinimum || kappa > FittedDiameterRatioMaximum)
                    outside |= AnnularCorrectionRange.DiameterRatio;
                if (index < FittedFlowBehaviourIndexMinimum - FlowBehaviourIndexTolerance || index > FittedFlowBehaviourIndexMaximum + FlowBehaviourIndexTolerance)
                    outside |= AnnularCorrectionRange.FlowBehaviourIndex;
                if (weight > 0.0 && reynolds > FittedTurbulentReynoldsNumberMaximum)
                    outside |= AnnularCorrectionRange.TurbulentReynoldsNumber;
            }
            if (Rotation && context.AngularVelocity != 0.0 && double.IsFinite(context.AngularVelocity)
                && reynolds > 0.0 && context.ApparentViscosity > 0.0 && kappa > 0.0 && kappa < 1.0)
            {
                taylor = TaylorNumber(context.InnerDiameter, context.OuterDiameter, context.Density, context.AngularVelocity, context.ApparentViscosity);
                double rotation = RotationFactor(reynolds, Math.Min(taylor, FittedTaylorNumberMaximum));
                if (rotation != 1.0)
                {
                    factor *= rotation;
                    if (taylor > FittedTaylorNumberMaximum)
                        outside |= AnnularCorrectionRange.TaylorNumber;
                    if (reynolds < FittedRotationReynoldsNumberMinimum || reynolds > FittedRotationReynoldsNumberMaximum)
                        outside |= AnnularCorrectionRange.RotationReynoldsNumber;
                }
            }
            return new AnnularCorrection(factor, outside)
            {
                Eccentricity = eccentricity,
                DiameterRatio = kappa,
                FlowBehaviourIndex = context.FlowBehaviourIndex,
                ReynoldsNumber = reynolds,
                TaylorNumber = taylor
            };
        }

        /// <summary>Laminar eccentricity factor, Haciislamoglu and Langlinais (1990), thesis eq. (22).</summary>
        /// <param name="eccentricity">e [-].</param>
        /// <param name="flowBehaviourIndex">n′ [-].</param>
        /// <param name="diameterRatio">κ = d_o/d_w [-].</param>
        public static double LaminarEccentricityFactor(double eccentricity, double flowBehaviourIndex, double diameterRatio)
        {
            double e = eccentricity, n = flowBehaviourIndex, root = Math.Sqrt(n);
            return 1.0
                - 0.072 * (e / n) * Math.Pow(diameterRatio, 0.8454)
                - 1.5 * e * e * root * Math.Pow(diameterRatio, 0.1852)
                + 0.96 * e * e * e * root * Math.Pow(diameterRatio, 0.2527);
        }

        /// <summary>Turbulent eccentricity factor, Haciislamoglu and Cartalos (1994), thesis eq. (23).</summary>
        /// <param name="eccentricity">e [-].</param>
        /// <param name="flowBehaviourIndex">n′ [-].</param>
        /// <param name="diameterRatio">κ = d_o/d_w [-].</param>
        public static double TurbulentEccentricityFactor(double eccentricity, double flowBehaviourIndex, double diameterRatio)
        {
            double e = eccentricity, n = flowBehaviourIndex, root = Math.Sqrt(n);
            return 1.0
                - 0.048 * (e / n) * Math.Pow(diameterRatio, 0.8454)
                - 2.0 / 3.0 * e * e * root * Math.Pow(diameterRatio, 0.1852)
                + 0.285 * e * e * e * root * Math.Pow(diameterRatio, 0.2527);
        }

        /// <summary>Rotation factor of the Ullrigg fit, thesis eq. (25): 1 + max(0, 1.639 − 394.63/Re′)·√Ta/Re′.</summary>
        /// <param name="reynoldsNumber">Re′, positive [-].</param>
        /// <param name="taylorNumber">Ta [-].</param>
        public static double RotationFactor(double reynoldsNumber, double taylorNumber)
        {
            if (!(reynoldsNumber > 0.0))
                return 1.0;
            double gate = Math.Max(0.0, 1.639 - 394.63 / reynoldsNumber);
            return gate > 0.0 ? 1.0 + gate * Math.Sqrt(Math.Max(taylorNumber, 0.0)) / reynoldsNumber : 1.0;
        }

        /// <summary>Taylor number of the rotating string, thesis eq. (26): d_o·(d_w − d_o)³/16·(ρ·θ̇/(2π·μ_eff))².</summary>
        /// <param name="pipeDiameter">d_o [m].</param>
        /// <param name="holeDiameter">d_w [m].</param>
        /// <param name="density">ρ [kg/m³].</param>
        /// <param name="angularVelocity">θ̇ [rad/s].</param>
        /// <param name="viscosity">μ_eff [Pa·s].</param>
        public static double TaylorNumber(double pipeDiameter, double holeDiameter, double density, double angularVelocity, double viscosity)
        {
            double gap = holeDiameter - pipeDiameter;
            double ratio = density * angularVelocity / (2.0 * Math.PI * viscosity);
            return pipeDiameter * gap * gap * gap / 16.0 * ratio * ratio;
        }
    }
}
