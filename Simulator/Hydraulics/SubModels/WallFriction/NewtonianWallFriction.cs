using PackageFriction = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction
{
    /// <summary>
    /// Wall friction of a Newtonian fluid in a pipe or a concentric annulus (section 3.4 of Cayeux, OMAE2026-176602), with
    /// the transitional and turbulent friction of Reed and Pilehvari (1993) from the <c>OSDC.DotnetLibraries.Drilling.Rheology</c>
    /// package, as <see cref="GeneralizedNewtonianWallFriction"/> uses it for other fluids.
    /// </summary>
    /// <remarks>
    /// <list type="bullet">
    ///   <item><b>Laminar pipe:</b> τ_w = μ·γ̇_w with γ̇_w = 8·w/D, w = u − V_wall.</item>
    ///   <item><b>Laminar annulus:</b> the exact Couette–Poiseuille solution of the concentric annulus,
    ///   with the inner and outer walls moving at their own axial velocities. With stationary walls this is
    ///   Lamb's solution.</item>
    ///   <item><b>Reynolds number:</b> Re = ρ·|u − V̄|·D_eff/μ, with V̄ the perimeter-weighted mean wall velocity (the
    ///   pipe-wall velocity for a pipe) and the effective diameter of Reed and Pilehvari for n = 1: D_eff = D in a pipe and
    ///   2/3·D_h in an annulus, D_h = D_o − D_i. The viscosity is the apparent viscosity of the rheology at the laminar wall
    ///   shear rate 8·|u − V̄|/D_eff, which is exact for a Newtonian rheology.</item>
    ///   <item><b>Friction factor:</b> the Fanning factor f of the package's Reed–Pilehvari method at n = 1: the laminar
    ///   f_L = 16/Re and the turbulent factor of Colebrook's form with the relative roughness ε/D_eff, joined by the Churchill
    ///   blend. The transition starts at f·Re = 16.1, Re = 2100 in a pipe.</item>
    ///   <item><b>Stresses:</b> τ = (1 − w)·(f/f_L)·τ_laminar + w·f·ρ·s|s|/2 on each wall, with s = u − V_wall the slip at that
    ///   wall and w = 1 − (f_L/f)¹² the turbulent share of the blend. Laminar flow (f = f_L, w = 0) keeps the exact laminar
    ///   stresses. With still walls the mean stress is f·ρ·u²/2 in a pipe; in an annulus the laminar part keeps the ratio of the
    ///   exact solution to the narrow slot of the method. In turbulent flow (w = 1) each wall gets the stress of its own slip, an
    ///   approximation when the walls move.</item>
    /// </list>
    /// Non-Newtonian laws use <see cref="GeneralizedNewtonianWallFriction"/>. The stresses also report Re, n′ = 1, the weight w
    /// and the viscosity, for the corrections of an annulus (stage 7).
    /// </remarks>
    public sealed class NewtonianWallFriction : IWallFrictionModel
    {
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
            double effectiveDiameter = annulus ? 2.0 / 3.0 * hydraulicDiameter : outerDiameter;

            double meanWallVelocity = annulus
                ? (innerDiameter * context.InnerWallVelocity + outerDiameter * context.OuterWallVelocity) / (innerDiameter + outerDiameter)
                : context.OuterWallVelocity;
            double relativeSpeed = Math.Abs(context.BulkVelocity - meanWallVelocity);
            double viscosity = context.Rheology.ApparentViscosity(Math.Max(8.0 * relativeSpeed / effectiveDiameter, MinimumShearRate));
            double reynoldsNumber = context.Density * relativeSpeed * effectiveDiameter / viscosity;

            (double laminarInner, double laminarOuter) = annulus
                ? LaminarAnnulus(context.BulkVelocity, context.InnerWallVelocity, context.OuterWallVelocity, innerDiameter, outerDiameter, viscosity)
                : (0.0, 8.0 * viscosity * (context.BulkVelocity - context.OuterWallVelocity) / outerDiameter);
            WallShearStresses laminar = new(laminarInner, laminarOuter, FlowRegime.Laminar) { ReynoldsNumber = reynoldsNumber, ApparentViscosity = viscosity };
            if (!(reynoldsNumber > 0.0) || double.IsInfinity(reynoldsNumber))
                return laminar;

            // Fanning factors of the Reed–Pilehvari method at n = 1; the package returns exactly f_L where the blend is laminar
            double relativeRoughness = Math.Max(0.0, context.Roughness) / effectiveDiameter;
            double laminarFactor = 16.0 / reynoldsNumber;
            double factor = 0.25 * PackageFriction.ReedPilehvariDarcyFrictionFactor(reynoldsNumber, 1.0, relativeRoughness);
            if (!(factor > laminarFactor))
                return laminar;
            double laminarShare = laminarFactor / factor;
            laminarShare *= laminarShare;
            laminarShare *= laminarShare * laminarShare;
            double weight = 1.0 - laminarShare * laminarShare;

            FlowRegime regime = FlowRegime.Laminar;
            if (factor * reynoldsNumber > PackageFriction.ReedPilehvariTransitionStart)
            {
                double turbulentFactor = 0.25 * PackageFriction.DarcyFrictionFactor(reynoldsNumber, 1.0, relativeRoughness);
                regime = Math.Abs(factor - turbulentFactor) <= 0.01 * turbulentFactor ? FlowRegime.Turbulent : FlowRegime.Transitional;
            }

            // (1 − w)·(f/f_L)·τ_laminar + w·f·ρ·s|s|/2 on each wall
            double laminarScale = (1.0 - weight) * factor / laminarFactor;
            double slipFactor = 0.5 * weight * factor * context.Density;
            double outerSlip = context.BulkVelocity - context.OuterWallVelocity;
            double outer = laminarScale * laminarOuter + slipFactor * outerSlip * Math.Abs(outerSlip);
            double inner = 0.0;
            if (annulus)
            {
                double innerSlip = context.BulkVelocity - context.InnerWallVelocity;
                inner = laminarScale * laminarInner + slipFactor * innerSlip * Math.Abs(innerSlip);
            }
            return new WallShearStresses(inner, outer, regime) { ReynoldsNumber = reynoldsNumber, TurbulenceWeight = weight, ApparentViscosity = viscosity };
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
