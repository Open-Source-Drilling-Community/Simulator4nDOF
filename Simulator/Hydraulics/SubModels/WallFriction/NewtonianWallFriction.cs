namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction
{
    /// <summary>
    /// Wall friction of a Newtonian fluid in a pipe or a concentric annulus (eq. 21–23 and section 3.4 of
    /// Cayeux, OMAE2026-176602): laminar below Re = 2100, Colebrook–White above Re = 4000, and a
    /// Reynolds-weighted average of the two in between.
    /// </summary>
    /// <remarks>
    /// <list type="bullet">
    ///   <item><b>Laminar pipe:</b> τ_w = μ·γ̇_w with γ̇_w = 8·w/D, w = u − V_wall.</item>
    ///   <item><b>Laminar annulus:</b> the exact Couette–Poiseuille solution of the concentric annulus,
    ///   with the inner and outer walls moving at their own axial velocities. With stationary walls this is
    ///   Lamb's solution.</item>
    ///   <item><b>Turbulent:</b> τ = f·ρ·w|w|/8 on each wall, with w the bulk velocity relative to that wall
    ///   and the Darcy factor f of Colebrook–White at the Reynolds number of the section. With stationary
    ///   walls this is Darcy–Weisbach on the hydraulic diameter. With moving walls it is an approximation,
    ///   to be revisited with the clinging models of stage 6.</item>
    ///   <item><b>Transition:</b> τ = (1 − w_Re)·τ_laminar + w_Re·τ_turbulent with
    ///   w_Re = (Re − 2100)/(4000 − 2100).</item>
    /// </list>
    /// Re = ρ·|u − V̄|·D_h/μ, with V̄ the perimeter-weighted mean wall velocity (the pipe-wall velocity for a
    /// pipe) and D_h = D_o − D_i. The viscosity is the apparent viscosity of the rheology at the laminar
    /// wall shear rate 8·|u − V̄|/D_h, which is exact for a Newtonian rheology. Non-Newtonian laws use
    /// <see cref="GeneralizedNewtonianWallFriction"/>. The stresses also report Re, n′ = 1, the weight w_Re of the
    /// turbulent law and the viscosity, for the corrections of an annulus (stage 7).
    /// </remarks>
    public sealed class NewtonianWallFriction : IWallFrictionModel
    {
        /// <summary>Upper Reynolds number of the laminar regime.</summary>
        public const double LaminarReynoldsLimit = 2100.0;

        /// <summary>Lower Reynolds number of the turbulent regime.</summary>
        public const double TurbulentReynoldsLimit = 4000.0;

        /// <summary>Floor of the shear rate at which the apparent viscosity is read [1/s].</summary>
        private const double MinimumShearRate = 1e-6;

        /// <inheritdoc/>
        public WallShearStresses Evaluate(in WallFrictionContext context)
        {
            if (context.Rheology == null)
                throw new ArgumentException("The friction context has no rheology.", nameof(context));
            if (!(context.OuterDiameter > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "The outer diameter must be positive.");

            bool annulus = context.Geometry == FlowGeometry.Annulus && context.InnerDiameter > 0.0;
            double outerDiameter = context.OuterDiameter;
            double innerDiameter = annulus ? context.InnerDiameter : 0.0;
            if (annulus && !(innerDiameter < outerDiameter))
                throw new ArgumentOutOfRangeException(nameof(context), "The inner diameter must be smaller than the outer diameter.");
            double hydraulicDiameter = outerDiameter - innerDiameter;

            double meanWallVelocity = annulus
                ? (innerDiameter * context.InnerWallVelocity + outerDiameter * context.OuterWallVelocity) / (innerDiameter + outerDiameter)
                : context.OuterWallVelocity;
            double relativeSpeed = Math.Abs(context.BulkVelocity - meanWallVelocity);
            double viscosity = context.Rheology.ApparentViscosity(Math.Max(8.0 * relativeSpeed / hydraulicDiameter, MinimumShearRate));
            double reynoldsNumber = context.Density * relativeSpeed * hydraulicDiameter / viscosity;

            (double laminarInner, double laminarOuter) = annulus
                ? LaminarAnnulus(context.BulkVelocity, context.InnerWallVelocity, context.OuterWallVelocity, innerDiameter, outerDiameter, viscosity)
                : (0.0, 8.0 * viscosity * (context.BulkVelocity - context.OuterWallVelocity) / outerDiameter);
            if (!(reynoldsNumber > LaminarReynoldsLimit))
                return new WallShearStresses(laminarInner, laminarOuter, FlowRegime.Laminar) { ReynoldsNumber = reynoldsNumber, ApparentViscosity = viscosity };

            double frictionFactor = ColebrookWhite.FrictionFactor(reynoldsNumber, context.Roughness / hydraulicDiameter);
            double outerSlip = context.BulkVelocity - context.OuterWallVelocity;
            double turbulentOuter = 0.125 * frictionFactor * context.Density * outerSlip * Math.Abs(outerSlip);
            double turbulentInner = 0.0;
            if (annulus)
            {
                double innerSlip = context.BulkVelocity - context.InnerWallVelocity;
                turbulentInner = 0.125 * frictionFactor * context.Density * innerSlip * Math.Abs(innerSlip);
            }
            if (reynoldsNumber >= TurbulentReynoldsLimit)
                return new WallShearStresses(turbulentInner, turbulentOuter, FlowRegime.Turbulent) { ReynoldsNumber = reynoldsNumber, TurbulenceWeight = 1.0, ApparentViscosity = viscosity };

            double weight = (reynoldsNumber - LaminarReynoldsLimit) / (TurbulentReynoldsLimit - LaminarReynoldsLimit);
            return new WallShearStresses(
                (1.0 - weight) * laminarInner + weight * turbulentInner,
                (1.0 - weight) * laminarOuter + weight * turbulentOuter,
                FlowRegime.Transitional) { ReynoldsNumber = reynoldsNumber, TurbulenceWeight = weight, ApparentViscosity = viscosity };
        }

        /// <summary>
        /// Wall stresses of laminar Couette–Poiseuille flow in a concentric annulus with radii a &lt; b:
        /// u(r) = V_o + (V_i − V_o)·φ(r) + (G/4μ)·ψ(r), with φ = ln(b/r)/ln(b/a) and
        /// ψ = b² − r² − (b² − a²)·ln(b/r)/ln(b/a). The pressure gradient G follows from the mean velocity.
        /// </summary>
        /// <returns>τ_i = μ·du/dr at r = a and τ_o = −μ·du/dr at r = b, positive when they drag the fluid towards −s.</returns>
        internal static (double Inner, double Outer) LaminarAnnulus(
            double bulkVelocity, double innerWallVelocity, double outerWallVelocity, double innerDiameter, double outerDiameter, double viscosity)
        {
            double a = 0.5 * innerDiameter;
            double b = 0.5 * outerDiameter;
            double a2 = a * a, b2 = b * b;
            double logRatio = Math.Log(b / a);
            double meanPhi = 0.5 / logRatio - a2 / (b2 - a2);
            double meanPsi = 0.5 * (b2 + a2) - 0.5 * (b2 - a2) / logRatio;
            double wallDifference = innerWallVelocity - outerWallVelocity;
            double drivingTerm = (bulkVelocity - outerWallVelocity - wallDifference * meanPhi) / meanPsi;   // G/(4μ)

            // du/dr = (V_i − V_o)·φ'(r) + (G/4μ)·ψ'(r), φ' = −1/(r·ln(b/a)), ψ' = −2r + (b² − a²)/(r·ln(b/a))
            double slopeInner = -wallDifference / (a * logRatio) + drivingTerm * (-2.0 * a + (b2 - a2) / (a * logRatio));
            double slopeOuter = -wallDifference / (b * logRatio) + drivingTerm * (-2.0 * b + (b2 - a2) / (b * logRatio));
            return (viscosity * slopeInner, -viscosity * slopeOuter);
        }
    }
}
