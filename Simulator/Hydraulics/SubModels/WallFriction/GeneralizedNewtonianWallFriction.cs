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
    ///   <item><b>Moving walls of an annulus:</b> the friction is first evaluated at the velocity relative to V_c = V_o + k·(V_i − V_o),
    ///   with k the <see cref="LaminarClingingConstant"/> of the annulus, and both walls carry the mean wall stress τ = (D_h/4)·dp/ds. Laminar flow keeps that stress τ_c,
    ///   which is exact for a Newtonian fluid but for the slot approximation, and an approximation for other fluids.
    ///   Outside laminar flow each wall gets (1 − w)·τ_c + w·τ(u − V_wall), with w the <see cref="TurbulenceWeight"/> of
    ///   the flow relative to V_c and τ(u − V_wall) the stress at the velocity relative to that wall. Walls moving at the
    ///   same velocity give the stress at the velocity relative to them.</item>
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
    /// <para>
    /// The stresses report the Metzner–Reed Re′, n′, the Guillot weight of the turbulent law and μ′ = ρ·|u − V_c|·D_h/Re′ at
    /// the velocity relative to V_c (the regularisation velocity near rest), for the corrections of an annulus
    /// (stage 7). Between fits they are interpolated as the stress is, and only when the context requests them or the
    /// moving walls need the weight.
    /// </para>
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

            double roughness = Math.Max(0.0, context.Roughness);

            // V_c = V_o + k·(V_i − V_o): exactly V_o when both walls move together, so a fluid moving with them has exactly
            // zero relative velocity and no yield stress, and a string at rest keeps the friction of still walls bit for bit
            double wallDifference = annulus ? context.InnerWallVelocity - context.OuterWallVelocity : 0.0;
            bool sheared = wallDifference != 0.0;
            double clingingVelocity = sheared
                ? context.OuterWallVelocity + LaminarClingingConstant(innerDiameter, context.OuterDiameter) * wallDifference
                : context.OuterWallVelocity;
            (FlowInput input, double scale) = Regularised(conduit, context.Density, context.BulkVelocity - clingingVelocity, roughness);

            double stress;
            FlowRegime regime;
            // Flow parameters for the corrections of an annulus (stage 7): Re′ and n′ of the laminar flow curve
            double reynolds, index;
            if (context.Rheology is FitInterpolatedRheology interpolated)
            {
                stress = Stress(interpolated, input);
                // the most developed regime among the fits that contribute
                regime = interpolated.Provider.Interpolation.FitsUsed(interpolated.Pressure, interpolated.Temperature)
                    .Select(fit => Regime(Flow(interpolated.Provider.Fits[fit].Rheology, input).Regime))
                    .Max();
                // Re′ and n′ interpolated as the stress is, from the laminar flow curve of each fit; two more passes
                // over the fits, so only when the caller asks for them or the moving walls need the weight
                if (context.FlowParametersRequested || (sheared && regime != FlowRegime.Laminar))
                {
                    reynolds = interpolated.Interpolate(input, static (flow, rheology) => LaminarReynoldsNumber(rheology, flow));
                    index = interpolated.Interpolate(input, static (flow, rheology) => rheology.FlowCurve(flow.Conduit.Shape).FlowBehaviourIndex(Math.Abs(flow.Conduit.NominalShearRate(flow.Velocity))));
                }
                else
                {
                    reynolds = 0.0;
                    index = 1.0;
                }
            }
            else
            {
                (stress, regime, reynolds, index) = Unpack(Flow(Law(context.Rheology), input));
            }
            stress *= scale;
            double weight = TurbulenceWeight(reynolds, index);

            // Outside laminar flow each wall of a sheared annulus drags the fluid at its own relative velocity. The core
            // weights the two stresses with the wetted perimeters
            double innerStress = annulus ? stress : 0.0, outerStress = stress;
            if (sheared && weight > 0.0)
            {
                innerStress = (1.0 - weight) * stress + weight * StressAt(context.Rheology, conduit, context.Density, context.BulkVelocity - context.InnerWallVelocity, roughness);
                outerStress = (1.0 - weight) * stress + weight * StressAt(context.Rheology, conduit, context.Density, context.BulkVelocity - context.OuterWallVelocity, roughness);
            }
            return new WallShearStresses(innerStress, outerStress, regime)
            {
                ReynoldsNumber = reynolds,
                FlowBehaviourIndex = index,
                TurbulenceWeight = weight,
                // μ′ = ρ·|v|·D_h/Re′ at the velocity relative to V_c
                ApparentViscosity = reynolds > 0.0 ? context.Density * Math.Abs(input.Velocity) * conduit.HydraulicDiameter / reynolds : 0.0
            };
        }

        /// <summary>
        /// Laminar clinging constant k of a concentric annulus, with κ = D_i/D_o: k = −1/(2·ln κ) − κ²/(1 − κ²), between 0
        /// for a thin string and ½ for a narrow gap. A string moving at V drags a Newtonian fluid along at the mean velocity
        /// k·V when there is no pressure gradient, so the friction depends on u − k·V.
        /// </summary>
        /// <param name="innerDiameter">String outer diameter, 0 &lt; D_i &lt; D_o [m].</param>
        /// <param name="outerDiameter">Casing or hole inner diameter [m].</param>
        public static double LaminarClingingConstant(double innerDiameter, double outerDiameter)
        {
            double ratio = innerDiameter / outerDiameter;
            double squared = ratio * ratio;
            return -0.5 / Math.Log(ratio) - squared / (1.0 - squared);
        }

        /// <summary>
        /// Share of the turbulent law in the friction of the package: 0 up to the Guillot limit Re_L = 3250 − 1150n′, 1 from
        /// Re_T = 4150 − 1150n′, linear in Re′ in between, as the package blends the gradients; 0 for n′ ≥ 2, which the
        /// package treats as laminar.
        /// </summary>
        public static double TurbulenceWeight(double reynoldsNumber, double flowBehaviourIndex)
        {
            if (!(reynoldsNumber > 0.0) || !(flowBehaviourIndex < 2.0))
                return 0.0;
            double laminar = PackageFriction.ReynoldsNumberLimitLaminar(flowBehaviourIndex);
            double turbulent = PackageFriction.ReynoldsNumberLimitTurbulent(flowBehaviourIndex);
            return Math.Clamp((reynoldsNumber - laminar) / (turbulent - laminar), 0.0, 1.0);
        }

        /// <summary>Metzner–Reed Reynolds number of a fit, from its laminar wall shear stress at the nominal wall shear rate.</summary>
        private static double LaminarReynoldsNumber(LawRheology rheology, FlowInput input)
        {
            if (input.Velocity == 0.0)
                return 0.0;
            double laminarStress = rheology.FlowCurve(input.Conduit.Shape).WallShearStress(Math.Abs(input.Conduit.NominalShearRate(input.Velocity)));
            double reynolds = PackageFriction.MetznerReedReynoldsNumber(input.Conduit.Shape, input.Density, Math.Abs(input.Velocity), laminarStress);
            return double.IsFinite(reynolds) && reynolds > 0.0 ? reynolds : 0.0;
        }

        private readonly record struct FlowInput(Conduit Conduit, double Density, double Velocity, double Roughness);

        /// <summary>
        /// The flow to evaluate for a relative velocity, and the factor on its stress: below the regularisation velocity, the
        /// flow at that velocity and |v|/v_reg.
        /// </summary>
        private (FlowInput Input, double Scale) Regularised(Conduit conduit, double density, double velocity, double roughness)
        {
            double scale = 1.0;
            if (Math.Abs(velocity) < regularizationVelocity)
            {
                scale = Math.Abs(velocity) / regularizationVelocity;
                velocity = velocity < 0.0 ? -regularizationVelocity : regularizationVelocity;
            }
            return (new FlowInput(conduit, density, velocity, roughness), scale);
        }

        /// <summary>Regularised wall shear stress at a relative velocity.</summary>
        private double StressAt(IRheologyModel rheology, Conduit conduit, double density, double velocity, double roughness)
        {
            (FlowInput input, double scale) = Regularised(conduit, density, velocity, roughness);
            return scale * (rheology is FitInterpolatedRheology interpolated ? Stress(interpolated, input) : Flow(Law(rheology), input).WallShearStress);
        }

        private static double Stress(FitInterpolatedRheology interpolated, FlowInput input) =>
            interpolated.Interpolate(input, static (flow, rheology) => Flow(rheology, flow).WallShearStress);

        /// <summary>The package law behind a rheology that is not interpolated between fits.</summary>
        private LawRheology Law(IRheologyModel rheology) => rheology switch
        {
            LawRheology law => law,
            NewtonianRheology newtonian => Newtonian(newtonian.Viscosity),
            _ => throw new ArgumentException(
                $"GeneralizedNewtonianWallFriction needs a package-backed rheology (LawRheology, FitInterpolatedRheology or NewtonianRheology), not {rheology.GetType().Name}.",
                nameof(rheology))
        };

        private static ConduitFlow Flow(LawRheology rheology, FlowInput input) =>
            PackageFriction.Evaluate(rheology.FlowCurve(input.Conduit.Shape), input.Conduit, input.Density, input.Velocity, input.Roughness);

        private static (double, FlowRegime, double, double) Unpack(ConduitFlow flow) =>
            (flow.WallShearStress, Regime(flow.Regime), double.IsFinite(flow.ReynoldsNumber) && flow.ReynoldsNumber > 0.0 ? flow.ReynoldsNumber : 0.0,
             double.IsFinite(flow.FlowBehaviourIndex) && flow.FlowBehaviourIndex > 0.0 ? flow.FlowBehaviourIndex : 1.0);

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
