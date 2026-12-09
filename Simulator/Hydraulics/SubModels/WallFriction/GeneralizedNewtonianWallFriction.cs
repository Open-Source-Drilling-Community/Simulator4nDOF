using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using OSDC.DotnetLibraries.Drilling.Rheology;
using PackageFriction = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFriction;
using PackageRegime = OSDC.DotnetLibraries.Drilling.Rheology.FlowRegime;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction
{
    /// <summary>
    /// Wall friction of a generalised Newtonian fluid in pipes and annuli, from the <c>OSDC.DotnetLibraries.Drilling.Rheology</c>
    /// package (stage 4 of the hydraulic integration plan).
    /// </summary>
    /// <remarks>
    /// <list type="bullet">
    ///   <item><b>Laminar:</b> the Rabinowitsch–Mooney relation in a pipe and its narrow-slot analogue in an annulus
    ///   (gap (D_o − D_i)/2), tabulated once per law against the nominal wall shear rate.</item>
    ///   <item><b>Turbulent:</b> Metzner–Reed Reynolds number, Guillot limits ReL = 3250 − 1150n′ and ReT = 4150 − 1150n′, and the
    ///   Dodge–Metzner friction factor with Reed–Pilehvari roughness and n′ ≥ 0.2.</item>
    ///   <item><b>Transition:</b> the laminar gradient plus a Reynolds-weighted share of the turbulent excess, so the stress is
    ///   continuous and never below the laminar one.</item>
    ///   <item><b>Moving walls (D6):</b> the stress is evaluated at the velocity relative to the perimeter-weighted mean wall
    ///   velocity V̄ = (D_i·V_i + D_o·V_o)/(D_i + D_o), and both walls carry the mean wall stress τ = (D_h/4)·dp/ds. The exact
    ///   Couette–Poiseuille flow is left to the clinging models of stage 6.</item>
    ///   <item><b>Fits at several (p, T) (D8):</b> for a <see cref="FitInterpolatedRheology"/> the stress is computed with each
    ///   neighbouring fit at the same velocity, and interpolated.</item>
    ///   <item><b>Yield stress (D7):</b> the law's stress tends to τ_y as the relative velocity tends to zero, a jump the
    ///   Newton iterations of the core cannot converge across. Until the core holds a static column itself (sticking up to
    ///   the yield gradient 4τ_y/D_h), the stress is regularised below <see cref="RegularizationVelocity"/>: it rises
    ///   linearly from zero at rest to its value at that velocity. A column loaded below its yield gradient then creeps
    ///   at less than <see cref="RegularizationVelocity"/> (1 cm/s by default) instead of standing still. Laws linear at low shear rates, such as
    ///   the Newtonian one, are unchanged.</item>
    /// </list>
    /// A <see cref="NewtonianRheology"/> is accepted as the Newtonian law; other rheologies must be a <see cref="LawRheology"/>
    /// or a <see cref="FitInterpolatedRheology"/>.
    /// </remarks>
    public sealed class GeneralizedNewtonianWallFriction : IWallFrictionModel
    {
        // A Newtonian rheology seen through this model gets a package law, kept for the last viscosity seen
        private LawRheology? lastNewtonian;

        /// <summary>
        /// Default <see cref="RegularizationVelocity"/>, 1 cm/s: with 1 and 3 mm/s the Newton iterations of the lumped
        /// annulus outlet did not converge when a Herschel–Bulkley mud started to circulate (SolverIntegrationTests).
        /// </summary>
        public const double DefaultRegularizationVelocity = 1e-2;

        /// <summary>
        /// Relative velocity [m/s] below which the stress is linear in the velocity, ≥ 0; 0 gives the law's own stress
        /// down to rest, with the jump of ±τ_y there.
        /// </summary>
        public double RegularizationVelocity
        {
            get => regularizationVelocity;
            init => regularizationVelocity = value >= 0.0 && double.IsFinite(value)
                ? value
                : throw new ArgumentOutOfRangeException(nameof(RegularizationVelocity), "The regularisation velocity must be finite and non-negative.");
        }

        private readonly double regularizationVelocity = DefaultRegularizationVelocity;

        /// <inheritdoc/>
        public WallShearStresses Evaluate(in WallFrictionContext context)
        {
            if (context.Rheology == null)
                throw new ArgumentException("The friction context has no rheology.", nameof(context));
            if (!(context.OuterDiameter > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "The outer diameter must be positive.");
            if (!(context.Density > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "The density must be positive.");

            bool annulus = context.Geometry == FlowGeometry.Annulus && context.InnerDiameter > 0.0;
            double innerDiameter = annulus ? context.InnerDiameter : 0.0;
            if (annulus && !(innerDiameter < context.OuterDiameter))
                throw new ArgumentOutOfRangeException(nameof(context), "The inner diameter must be smaller than the outer diameter.");
            Conduit conduit = annulus ? Conduit.Annulus(context.OuterDiameter, innerDiameter) : Conduit.Pipe(context.OuterDiameter);

            // V̄ = V_o + D_i/(D_i + D_o)·(V_i − V_o): exactly V_o when both walls move together, so a fluid moving with them
            // has exactly zero relative velocity and no yield stress
            double meanWallVelocity = annulus
                ? context.OuterWallVelocity + innerDiameter / (innerDiameter + context.OuterDiameter) * (context.InnerWallVelocity - context.OuterWallVelocity)
                : context.OuterWallVelocity;
            double velocity = context.BulkVelocity - meanWallVelocity;
            // Regularisation: below the regularisation velocity, the stress at that velocity scaled by |u|/u_reg
            double scale = 1.0;
            if (Math.Abs(velocity) < regularizationVelocity)
            {
                scale = Math.Abs(velocity) / regularizationVelocity;
                velocity = velocity < 0.0 ? -regularizationVelocity : regularizationVelocity;
            }
            var input = new FlowInput(conduit, context.Density, velocity, Math.Max(0.0, context.Roughness));

            double stress;
            FlowRegime regime;
            switch (context.Rheology)
            {
                case FitInterpolatedRheology interpolated:
                    stress = interpolated.Interpolate(input, static (flow, rheology) => Flow(rheology, flow).WallShearStress);
                    // the most developed regime among the fits that contribute
                    regime = interpolated.Provider.Interpolation.FitsUsed(interpolated.Pressure, interpolated.Temperature)
                        .Select(fit => Regime(Flow(interpolated.Provider.Fits[fit].Rheology, input).Regime))
                        .Max();
                    break;
                case LawRheology law:
                    (stress, regime) = Unpack(Flow(law, input));
                    break;
                case NewtonianRheology newtonian:
                    (stress, regime) = Unpack(Flow(Newtonian(newtonian.Viscosity), input));
                    break;
                default:
                    throw new ArgumentException(
                        $"GeneralizedNewtonianWallFriction needs a package-backed rheology (LawRheology, FitInterpolatedRheology or NewtonianRheology), not {context.Rheology.GetType().Name}.",
                        nameof(context));
            }
            stress *= scale;
            return new WallShearStresses(annulus ? stress : 0.0, stress, regime);
        }

        private readonly record struct FlowInput(Conduit Conduit, double Density, double Velocity, double Roughness);

        private static ConduitFlow Flow(LawRheology rheology, FlowInput input) =>
            PackageFriction.Evaluate(rheology.FlowCurve(input.Conduit.Shape), input.Conduit, input.Density, input.Velocity, input.Roughness);

        private static (double, FlowRegime) Unpack(ConduitFlow flow) => (flow.WallShearStress, Regime(flow.Regime));

        private static FlowRegime Regime(PackageRegime regime) => regime switch
        {
            PackageRegime.Turbulent => FlowRegime.Turbulent,
            PackageRegime.Transitional => FlowRegime.Transitional,
            _ => FlowRegime.Laminar
        };

        private LawRheology Newtonian(double viscosity)
        {
            LawRheology? cached = lastNewtonian;
            if (cached != null && cached.Law is NewtonianLaw law && law.Viscosity == viscosity)
                return cached;
            cached = LawRheology.From(new NewtonianLaw(viscosity));
            lastNewtonian = cached;
            return cached;
        }
    }
}
