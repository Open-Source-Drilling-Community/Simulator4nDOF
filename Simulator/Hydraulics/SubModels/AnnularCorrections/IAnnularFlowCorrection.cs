namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections
{
    /// <summary>
    /// Local inputs of an annular-flow correction (stage 7 of the integration plan): the position and rotation of the
    /// string in the hole, and the flow parameters that the wall-friction law computed for the concentric annulus.
    /// </summary>
    /// <remarks>
    /// In the thesis that is reference [26] of Cayeux (OMAE2026-176602), <see cref="InnerDiameter"/> is d_o, the pipe
    /// diameter, and <see cref="OuterDiameter"/> is d_w, the hole diameter.
    /// </remarks>
    public readonly struct AnnularFlowContext
    {
        /// <summary>e = r/((D_o − D_i)/2), the offset r of the pipe axis from the hole axis over the concentric clearance, in [0, 1].</summary>
        public double Eccentricity { get; init; }

        /// <summary>Angular velocity of the string surface that the fluid wets [rad/s].</summary>
        public double AngularVelocity { get; init; }

        /// <summary>String outer diameter, d_o of the thesis [m].</summary>
        public double InnerDiameter { get; init; }

        /// <summary>Hole or casing inner diameter, d_w of the thesis [m].</summary>
        public double OuterDiameter { get; init; }

        /// <summary>Fluid density [kg/m³].</summary>
        public double Density { get; init; }

        /// <summary>Generalised Reynolds number Re′ of Reed and Pilehvari, 8ρv²/τ_w, of the concentric flow; 0 without flow.</summary>
        public double ReynoldsNumber { get; init; }

        /// <summary>Generalised flow-behaviour index n′ at the wall shear rate.</summary>
        public double FlowBehaviourIndex { get; init; }

        /// <summary>Share of the turbulent law in the friction, 0 in laminar and 1 in turbulent flow.</summary>
        public double TurbulenceWeight { get; init; }

        /// <summary>
        /// Apparent viscosity at the wall behind Re′, ρ·|u − V|·D_eff/Re′ with V the wall velocity the law uses and D_eff the
        /// effective diameter of Reed and Pilehvari [Pa·s]; 0 without flow.
        /// </summary>
        public double ApparentViscosity { get; init; }
    }

    /// <summary>
    /// Inputs of an annular-flow correction that lie outside the range its correlations were fitted on (decision 2 of
    /// stage 7). A kind is only reported when its factor differs from 1.
    /// </summary>
    [Flags]
    public enum AnnularCorrectionRange
    {
        /// <summary>Every input is inside the fitted ranges.</summary>
        Within = 0,

        /// <summary>e above 0.95; the correlation is extrapolated up to e = 1.</summary>
        Eccentricity = 1 << 0,

        /// <summary>κ = D_i/D_o outside [0.3, 0.9]; the correlation is extrapolated in κ.</summary>
        DiameterRatio = 1 << 1,

        /// <summary>n′ outside [0.4, 1]; n′ is held at the nearer limit.</summary>
        FlowBehaviourIndex = 1 << 2,

        /// <summary>Re′ above 10 000 where the turbulent eccentricity correlation contributes; extrapolated.</summary>
        TurbulentReynoldsNumber = 1 << 3,

        /// <summary>Re′ outside [10, 2000] of the rotation correlation; extrapolated.</summary>
        RotationReynoldsNumber = 1 << 4,

        /// <summary>Taylor number above 420 000; held at that value.</summary>
        TaylorNumber = 1 << 5
    }

    /// <summary>
    /// Factor that multiplies the wall stresses of the concentric annulus, and the inputs that lay outside the fitted
    /// ranges, with the values the correction used to decide it.
    /// </summary>
    /// <param name="Factor">C_rot·C_ecc, positive; 1 for a centred, non-rotating string.</param>
    /// <param name="OutsideFittedRange">Inputs outside the fitted ranges.</param>
    public readonly record struct AnnularCorrection(double Factor, AnnularCorrectionRange OutsideFittedRange)
    {
        /// <summary>The neutral result: factor 1, inside every range.</summary>
        public static AnnularCorrection Neutral => new(1.0, AnnularCorrectionRange.Within);

        /// <summary>Eccentricity used [-].</summary>
        public double Eccentricity { get; init; }

        /// <summary>Diameter ratio κ = D_i/D_o [-].</summary>
        public double DiameterRatio { get; init; }

        /// <summary>Flow-behaviour index n′ of the friction law, before it is held in its fitted range [-].</summary>
        public double FlowBehaviourIndex { get; init; }

        /// <summary>Generalised Reynolds number Re′ [-].</summary>
        public double ReynoldsNumber { get; init; }

        /// <summary>Taylor number of the rotation, before it is held at its fitted maximum; 0 without rotation [-].</summary>
        public double TaylorNumber { get; init; }

        /// <summary>The value of the input that <paramref name="kind"/> reports (a single kind).</summary>
        public double ValueOf(AnnularCorrectionRange kind) => kind switch
        {
            AnnularCorrectionRange.Eccentricity => Eccentricity,
            AnnularCorrectionRange.DiameterRatio => DiameterRatio,
            AnnularCorrectionRange.FlowBehaviourIndex => FlowBehaviourIndex,
            AnnularCorrectionRange.TurbulentReynoldsNumber or AnnularCorrectionRange.RotationReynoldsNumber => ReynoldsNumber,
            AnnularCorrectionRange.TaylorNumber => TaylorNumber,
            _ => double.NaN
        };
    }

    /// <summary>
    /// Correction of the friction of a concentric annulus for the eccentricity and the rotation of the string
    /// (section 4.2 of the integration plan, stage 7). The core multiplies both wall stresses by the factor.
    /// </summary>
    /// <remarks>
    /// Contract: the factor is 1 for a centred, non-rotating string; it is positive and finite; it is even in the
    /// angular velocity. A correction is a local law: it allocates nothing and keeps no state.
    /// </remarks>
    public interface IAnnularFlowCorrection
    {
        AnnularCorrection Evaluate(in AnnularFlowContext context);
    }
}
