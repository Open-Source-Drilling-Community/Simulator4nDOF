using System.Buffers;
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
    ///   <item><b>Transitional and turbulent:</b> the package's method <see cref="Method"/>. By default, that of Reed and
    ///   Pilehvari (1993) (<see cref="ConduitFrictionMethod.ReedPilehvari"/>): Re′ = 8ρv²/τ_w with τ_w the laminar wall stress, in pipes and
    ///   annuli alike, which treats an annulus as a pipe of the effective diameter D_eff = D_h·2n′/(2n′ + 1); the Dodge–Metzner
    ///   factor with Reed–Pilehvari roughness ε/D_eff and n′ ≥ 0.1; and the Churchill blend of the laminar, transitional and
    ///   turbulent factors, which starts to leave the laminar one at f·Re′ = 16.1. The stress is continuous and never below the
    ///   laminar one. The faster <see cref="ConduitFrictionMethod.HydraulicDiameter"/>, used up to Rheology 1.2.0, takes the
    ///   Metzner–Reed Re′ (8ρv²/τ_w in a pipe, 12ρv²/τ_w in a slot), the roughness on D_h, and a share of the turbulent excess
    ///   that is linear in Re′ between the Guillot limits 3250 − 1150n′ and 4150 − 1150n′. The reduced
    ///   <see cref="ConduitFrictionMethod.ApparentPowerLaw"/> of the SimplifiedTransientModel package does not use the laminar
    ///   flow curve: the law becomes a power law through its stress at the wall shear rate of that power law, with the
    ///   Metzner–Reed Re′, smooth-wall Dodge–Metzner and the Guillot limits (see <see cref="WallFrictionMethod"/>).</item>
    ///   <item><b>Moving walls of an annulus:</b> the friction is first evaluated at the velocity relative to V_c = V_o + k·(V_i − V_o),
    ///   with k the <see cref="LaminarClingingConstant"/> of the annulus, and both walls carry the mean wall stress τ = (D_h/4)·dp/ds. Laminar flow keeps that stress τ_c,
    ///   which is exact for a Newtonian fluid but for the slot approximation, and an approximation for other fluids.
    ///   Outside laminar flow each wall gets (1 − w_s)·τ_c + w_s·τ(u − V_wall), with τ(u − V_wall) the stress at the velocity
    ///   relative to that wall and w_s = (w − w₀)/(1 − w₀), w the turbulence weight of the flow relative to V_c and w₀ the
    ///   weight at the start of the transition (<see cref="MovingWallWeightThreshold"/>; 0 with
    ///   <see cref="ConduitFrictionMethod.HydraulicDiameter"/> and <see cref="ConduitFrictionMethod.ApparentPowerLaw"/>, whose weight
    ///   is 0 in laminar flow). The weight of the Churchill blend is
    ///   already above 0 in laminar flow, where the friction is at most 0.6 % above the laminar one; below w₀ both walls keep
    ///   τ_c, which saves two evaluations per call there, and w_s keeps the stresses continuous. Walls moving at the same
    ///   velocity give the stress at the velocity relative to them.</item>
    ///   <item><b>Fits at several (p, T) (D8):</b> for a <see cref="FitInterpolatedRheology"/> the stress is computed with each
    ///   neighbouring fit at the same velocity, and interpolated.</item>
    ///   <item><b>Yield stress (D7):</b> the law's stress tends to ±τ_y as the velocity relative to V_c tends to zero. The law
    ///   reports that jump (<see cref="WallShearStresses.YieldStress"/>, <see cref="WallShearStresses.YieldVelocity"/>), and the
    ///   conduits and lumped passages hold the fluid there up to the yield gradient 4τ_y/D_h. Only the rest of the stress is
    ///   regularised below <see cref="RegularizationVelocity"/>: it rises linearly from zero to its value at that velocity.
    ///   With <see cref="HoldsYieldStress"/> false the whole stress is regularised and no jump is reported: a column loaded
    ///   below its yield gradient then creeps at less than that velocity (1 cm/s by default) instead of standing still. The
    ///   stress at the velocity relative to one moving wall, outside laminar flow, is always regularised as a whole.</item>
    /// </list>
    /// A <see cref="NewtonianRheology"/> is accepted as the Newtonian law; other rheologies must be a <see cref="LawRheology"/>
    /// or a <see cref="FitInterpolatedRheology"/>.
    /// <para>
    /// The stresses report Re′, n′, the turbulence weight w = 1 − (f_L/f)¹² (the turbulent share of the Churchill blend) and the
    /// apparent viscosity at the wall of Reed and Pilehvari, μ′ = τ_w/(8·|u − V_c|/D_eff) = ρ·|u − V_c|·D_eff/Re′ (with
    /// <see cref="ConduitFrictionMethod.HydraulicDiameter"/> and <see cref="ConduitFrictionMethod.ApparentPowerLaw"/>: the linear
    /// weight and μ′ = ρ·|u − V_c|·D_h/Re′), at the
    /// velocity relative to V_c (the regularisation velocity near rest), for the corrections of an annulus (stage 7). Between
    /// fits Re′ and n′ are interpolated as the stress is, and the weight is taken from them on a smooth wall
    /// (<see cref="TurbulenceWeight"/>); only when the context requests them or the moving walls need the weight.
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

        /// <summary>
        /// True (default) when the jump of a yield stress at rest is kept and reported, so that the conduits hold the fluid;
        /// false to regularise the whole stress, as before the conduits could do that.
        /// </summary>
        public bool HoldsYieldStress { get; init; } = true;

        /// <summary>
        /// Method of the friction: <see cref="ConduitFrictionMethod.ReedPilehvari"/>,
        /// <see cref="ConduitFrictionMethod.HydraulicDiameter"/> or <see cref="ConduitFrictionMethod.ApparentPowerLaw"/>;
        /// <see cref="WallFrictionMethod.Default"/> unless set.
        /// </summary>
        public ConduitFrictionMethod Method
        {
            get => method;
            init => method = WallFrictionMethod.Validate(value, nameof(Method));
        }

        private readonly ConduitFrictionMethod method = WallFrictionMethod.Default;

        /// <summary>
        /// Turbulence weight w₀ up to which the walls of a sheared annulus share the stress τ_c of the flow relative to V_c:
        /// the weight 1 − (16/16.1)¹² ≈ 0.072 at the start of the transition of Reed and Pilehvari, f·Re′ = 16.1, so the walls
        /// share τ_c exactly while the package reports laminar flow. Used with <see cref="ConduitFrictionMethod.ReedPilehvari"/>.
        /// </summary>
        public static readonly double MovingWallWeightThreshold = 1.0 - Math.Pow(16.0 / PackageFriction.ReedPilehvariTransitionStart, 12);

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
            double reynolds, index, weight;
            if (context.Rheology is FitInterpolatedRheology interpolated)
            {
                // One package call per contributing fit: the stress, the regime, Re′ and n′ all come from the same flows
                FitConditionInterpolation interpolation = interpolated.Provider.Interpolation;
                IReadOnlyList<RheologyFit> fits = interpolated.Provider.Fits;
                ConduitFlow[] flows = ArrayPool<ConduitFlow>.Shared.Rent(fits.Count);
                try
                {
                    // A cleared entry is laminar, so the maximum over all entries is that over the fits that contribute
                    Array.Clear(flows, 0, fits.Count);
                    stress = interpolation.Interpolate((input, fits, flows), static (s, fit) =>
                    {
                        ConduitFlow flow = Flow(s.fits[fit].Rheology, s.input);
                        s.flows[fit] = flow;
                        return flow.WallShearStress;
                    }, interpolated.Pressure, interpolated.Temperature);
                    // the most developed regime among the fits that contribute
                    regime = FlowRegime.Laminar;
                    for (int fit = 0; fit < fits.Count; fit++)
                    {
                        FlowRegime fitRegime = Regime(flows[fit].Regime);
                        if (fitRegime > regime)
                            regime = fitRegime;
                    }
                    // Re′ and n′ of the laminar flow curve of each fit, interpolated as the stress is. The weight needs one
                    // more friction factor, so only when the caller asks for them or the moving walls need the weight
                    if (context.FlowParametersRequested || (sheared && regime != FlowRegime.Laminar))
                    {
                        reynolds = interpolation.Interpolate(flows, static (f, fit) => ReynoldsNumber(f[fit]), interpolated.Pressure, interpolated.Temperature);
                        index = interpolation.Interpolate(flows, static (f, fit) => f[fit].FlowBehaviourIndex, interpolated.Pressure, interpolated.Temperature);
                        weight = TurbulenceWeight(reynolds, index, method);
                    }
                    else
                    {
                        reynolds = 0.0;
                        index = 1.0;
                        weight = 0.0;
                    }
                }
                finally
                {
                    ArrayPool<ConduitFlow>.Shared.Return(flows);
                }
            }
            else
            {
                (stress, regime, reynolds, index, weight) = Unpack(Flow(Law(context.Rheology), input));
            }
            // The jump of the yield stress stays outside the regularisation; the solver holds the fluid across it
            double yieldStress = HoldsYieldStress ? Math.Max(context.Rheology.YieldStress, 0.0) : 0.0;
            if (yieldStress > 0.0 && scale < 1.0)
            {
                yieldStress = Math.Min(yieldStress, Math.Abs(stress));
                double relative = context.BulkVelocity - clingingVelocity;
                stress = scale * (stress - Math.Sign(stress) * yieldStress) + Math.Sign(relative) * yieldStress;
            }
            else
            {
                stress *= scale;
            }
            double threshold = method == ConduitFrictionMethod.ReedPilehvari ? MovingWallWeightThreshold : 0.0;
            double wallWeight = weight > threshold ? (weight - threshold) / (1.0 - threshold) : 0.0;

            // Outside laminar flow each wall of a sheared annulus drags the fluid at its own relative velocity. The core
            // weights the two stresses with the wetted perimeters
            double innerStress = annulus ? stress : 0.0, outerStress = stress;
            if (sheared && wallWeight > 0.0)
            {
                innerStress = (1.0 - wallWeight) * stress + wallWeight * StressAt(context.Rheology, conduit, context.Density, context.BulkVelocity - context.InnerWallVelocity, roughness);
                outerStress = (1.0 - wallWeight) * stress + wallWeight * StressAt(context.Rheology, conduit, context.Density, context.BulkVelocity - context.OuterWallVelocity, roughness);
            }
            return new WallShearStresses(innerStress, outerStress, regime)
            {
                ReynoldsNumber = reynolds,
                FlowBehaviourIndex = index,
                TurbulenceWeight = weight,
                YieldStress = yieldStress,
                YieldVelocity = clingingVelocity,
                // μ′ = τ_w/(8·|v|/D_eff) = ρ·|v|·D_eff/Re′ at the velocity relative to V_c (D_h in place of D_eff with the
                // hydraulic-diameter method)
                ApparentViscosity = reynolds > 0.0
                    ? context.Density * Math.Abs(input.Velocity) / reynolds * (method == ConduitFrictionMethod.ReedPilehvari
                        ? PackageFriction.EffectiveDiameter(conduit.Shape, conduit.HydraulicDiameter, index)
                        : conduit.HydraulicDiameter)
                    : 0.0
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
        /// Share of the turbulent friction, the <see cref="ConduitFlow.TurbulenceWeight"/> of the package on a smooth wall; 0 for
        /// n′ ≥ 2, which the package treats as laminar. <see cref="ConduitFrictionMethod.ReedPilehvari"/>: the turbulent share of
        /// the Churchill blend, w = 1 − (f_L/f)¹² with f_L = 16/Re′ and f the Fanning factor of the package, 0 in laminar flow,
        /// rising steeply in the transition, and 1 in turbulent flow. <see cref="ConduitFrictionMethod.HydraulicDiameter"/> and
        /// <see cref="ConduitFrictionMethod.ApparentPowerLaw"/>: 0 up
        /// to the Guillot limit Re_L = 3250 − 1150n′, 1 from Re_T = 4150 − 1150n′, linear in Re′ in between.
        /// </summary>
        public static double TurbulenceWeight(double reynoldsNumber, double flowBehaviourIndex, ConduitFrictionMethod method)
        {
            if (!(reynoldsNumber > 0.0) || double.IsInfinity(reynoldsNumber) || !(flowBehaviourIndex > 0.0) || !(flowBehaviourIndex < 2.0))
                return 0.0;
            if (method is ConduitFrictionMethod.HydraulicDiameter or ConduitFrictionMethod.ApparentPowerLaw)
            {
                double laminarLimit = PackageFriction.ReynoldsNumberLimitLaminar(flowBehaviourIndex);
                double turbulentLimit = PackageFriction.ReynoldsNumberLimitTurbulent(flowBehaviourIndex);
                return Math.Clamp((reynoldsNumber - laminarLimit) / (turbulentLimit - laminarLimit), 0.0, 1.0);
            }
            double laminar = 16.0 / reynoldsNumber;
            double factor = 0.25 * PackageFriction.ReedPilehvariDarcyFrictionFactor(reynoldsNumber, flowBehaviourIndex);
            if (!(factor > laminar))
                return 0.0;
            double share = laminar / factor;
            share *= share;
            share *= share * share;
            return 1.0 - share * share;
        }

        /// <summary>
        /// Reynolds number of a flow of the package, from the laminar wall shear stress at the nominal wall shear rate: 8ρv²/τ_w
        /// of Reed and Pilehvari, or the Metzner–Reed number of the hydraulic-diameter method (12ρv²/τ_w in a slot); 0 when it
        /// is not positive and finite.
        /// </summary>
        private static double ReynoldsNumber(in ConduitFlow flow) =>
            double.IsFinite(flow.ReynoldsNumber) && flow.ReynoldsNumber > 0.0 ? flow.ReynoldsNumber : 0.0;

        private readonly record struct FlowInput(Conduit Conduit, double Density, double Velocity, double Roughness, ConduitFrictionMethod Method);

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
            return (new FlowInput(conduit, density, velocity, roughness, method), scale);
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
            PackageFriction.Evaluate(rheology.FlowCurve(input.Conduit.Shape), input.Conduit, input.Density, input.Velocity, input.Roughness,
                input.Method);

        private static (double, FlowRegime, double, double, double) Unpack(ConduitFlow flow) =>
            (flow.WallShearStress, Regime(flow.Regime), ReynoldsNumber(flow),
             double.IsFinite(flow.FlowBehaviourIndex) && flow.FlowBehaviourIndex > 0.0 ? flow.FlowBehaviourIndex : 1.0,
             double.IsFinite(flow.TurbulenceWeight) ? Math.Clamp(flow.TurbulenceWeight, 0.0, 1.0) : 0.0);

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
