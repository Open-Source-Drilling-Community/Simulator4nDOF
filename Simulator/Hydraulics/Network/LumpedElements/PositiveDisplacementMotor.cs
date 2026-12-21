namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// The power section of a mud motor in series with what lies below it down to the annulus (the bit nozzles, a float
    /// valve, the bearing leak): stage 9 of the integration plan, derivation note D4. The mass rate through the motor is
    /// ṁ = ρ·(V·ω_rel + Q_L(Δp_m)) (<see cref="MotorCharacteristics"/>), and the same mass rate crosses the element
    /// below it from the pressure p₁ − Δp_m to p₂.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The relative speed of the rotor ω_rel is an input of the mechanics, held during a hydraulic step
    /// (<see cref="RelativeSpeed"/>). With ω_rel ≠ 0 the element is not passive: a turning rotor displaces fluid without a
    /// pressure difference.
    /// </para>
    /// <para>
    /// Given p₁ and p₂, Δp_m solves f(Δp_m) = ρ·(V·ω_rel + Q_L(Δp_m)) − ṁ_below(p₁ − Δp_m, p₂) = 0, where f increases with
    /// Δp_m (the leakage increases, the flow below decreases). Differentiating both expressions of ṁ gives
    /// ∂ṁ/∂p₁ = ρQ_L'·g₁/(ρQ_L' + g₁) and ∂ṁ/∂p₂ = ρQ_L'·g₂/(ρQ_L' + g₁), with g₁ = ∂ṁ_below/∂p₁ and g₂ = ∂ṁ_below/∂p₂.
    /// </para>
    /// <para>
    /// The coupling of mode TwoWay replaces the law by that of the mechanics over the step (<see cref="Interface"/>):
    /// Q = Q̄ + (Δp_m − Δp̄)/Z, linear, with Q_L' replaced by 1/Z in the derivatives (note D4).
    /// </para>
    /// </remarks>
    public sealed class PositiveDisplacementMotor : ILumpedHydraulicElement
    {
        // Iterations allowed to bracket and to solve for the pressure drop of the power section
        private const int MaximumIterations = 400;

        /// <param name="characteristics">The motor law.</param>
        /// <param name="below">What the flow crosses after the power section, down to the annulus.</param>
        public PositiveDisplacementMotor(MotorCharacteristics characteristics, ILumpedHydraulicElement below)
        {
            Characteristics = characteristics ?? throw new ArgumentNullException(nameof(characteristics));
            Below = below ?? throw new ArgumentNullException(nameof(below));
        }

        /// <summary>The motor law.</summary>
        public MotorCharacteristics Characteristics { get; }

        /// <summary>What the flow crosses after the power section.</summary>
        public ILumpedHydraulicElement Below { get; }

        /// <summary>ω_rel, the speed of the rotor relative to the stator [rad/s], set by the coupling before each step.</summary>
        public double RelativeSpeed { get; set; }

        /// <summary>
        /// The law of the motor as the mechanics sees it over a step, set by the coupling in place of the motor law at
        /// <see cref="RelativeSpeed"/>; null for the latter.
        /// </summary>
        public MotorInterfaceLaw? Interface { get; set; }

        /// <inheritdoc/>
        public double Inertance => Below.Inertance;

        /// <inheritdoc/>
        public double StorageVolume => Below.StorageVolume;

        /// <summary>Pressure drop of the power section [Pa] at a mass rate through it, for the fluid density of <paramref name="density"/>.</summary>
        public double PressureDrop(double massRate, double density) => Interface is MotorInterfaceLaw law
            ? law.PressureDrop(massRate / density)
            : Characteristics.PressureDrop(massRate / density, RelativeSpeed).PressureDrop;

        /// <summary>Pressure drop of the power section [Pa] at given end pressures (the hydrostatic head included in p₁), the root Δp_m of <see cref="Evaluate"/>.</summary>
        public double PressureDrop(in LumpedElementContext context) => Solve(context).PressureDrop;

        /// <inheritdoc/>
        public LumpedElementFlow Evaluate(in LumpedElementContext context) => Solve(context).Flow;

        /// <summary>
        /// Power the rotor gives the shaft at given end pressures, T·ω_rel = η·V·Δp_m·ω_rel [W]: the part of the hydraulic
        /// power Δp_m·Q that does not heat the mud (stage 12).
        /// </summary>
        public double ShaftPower(in LumpedElementContext context) =>
            Characteristics.Efficiency * Characteristics.Displacement * PressureDrop(context) * RelativeSpeed;

        /// <summary>Δp_m and the flow at given end pressures.</summary>
        private (double PressureDrop, LumpedElementFlow Flow) Solve(in LumpedElementContext context)
        {
            if (!(context.Density > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "The density must be positive.");
            double density = context.Density;
            double displaced = Characteristics.Displacement * RelativeSpeed;
            MotorInterfaceLaw? coupled = Interface;
            // Flow through the power section at a pressure drop x and its slope dQ/dx > 0 [m³/s, m³/(s·Pa)]
            (double Flow, double Slope) Law(double x)
            {
                if (coupled is MotorInterfaceLaw law)
                    return (law.FlowRate + (x - law.MeanPressureDrop) / law.Impedance, 1.0 / law.Impedance);
                (double leakage, double leakageSlope) = Characteristics.Leakage(x);
                return (displaced + leakage, leakageSlope);
            }
            // Residual f(x) = ρ·Q(x) − ṁ_below(p₁ − x, p₂) [kg/s] and its slope ρ·Q'(x) + g₁ > 0
            LumpedElementContext local = context;
            (double Residual, double Slope, double MassRate, double LeakageSlope, LumpedElementFlow Flow) Residual(double x)
            {
                (double flow, double slope) = Law(x);
                LumpedElementFlow below = Below.Evaluate(local with { Pressure1 = local.Pressure1 - x });
                double massRate = density * flow;
                return (massRate - below.MassRate, density * slope + below.MassRateDerivativePressure1, massRate, slope, below);
            }

            double difference = context.Pressure1 - context.Pressure2;
            // A stopped rotor without a pressure difference: no flow and no drop, exactly
            if (coupled == null && displaced == 0.0 && difference == 0.0)
            {
                var atRest = Residual(0.0);
                double rest = density * atRest.LeakageSlope;
                double g = atRest.Flow.MassRateDerivativePressure1;
                return (0.0, new LumpedElementFlow(0.0, rest * g / (rest + g), rest * atRest.Flow.MassRateDerivativePressure2 / (rest + g)));
            }
            // Bracket: f is increasing; start from the total pressure difference and widen until the signs differ
            double span = Math.Max(Math.Abs(difference), Characteristics.ReferencePressureDrop);
            if (coupled is MotorInterfaceLaw centred)
                span = Math.Max(span, 2.0 * Math.Abs(centred.MeanPressureDrop));
            double lower = -span, upper = span;
            var atLower = Residual(lower);
            var atUpper = Residual(upper);
            for (int k = 0; k < MaximumIterations && atLower.Residual > 0.0; k++)
            {
                upper = lower;
                atUpper = atLower;
                lower *= 2.0;
                atLower = Residual(lower);
            }
            for (int k = 0; k < MaximumIterations && atUpper.Residual < 0.0; k++)
            {
                lower = upper;
                atLower = atUpper;
                upper *= 2.0;
                atUpper = Residual(upper);
            }
            if (atLower.Residual > 0.0 || atUpper.Residual < 0.0)
                throw new InvalidOperationException("Mud motor: no pressure drop of the power section balances the flow.");

            // Newton with bisection (rtsafe): a Newton step is taken only when it stays in the bracket and at least halves
            // the step before the last; otherwise the bracket is halved. Plain Newton would cycle across the root, since the
            // nozzles below behave like √Δp on both sides of it
            double x = Math.Abs(atLower.Residual) < Math.Abs(atUpper.Residual) ? lower : upper;
            var current = x == lower ? atLower : atUpper;
            double step = upper - lower, previousStep = step;
            for (int iteration = 0; iteration < MaximumIterations; iteration++)
            {
                // Converged when the two mass rates agree to round-off; the last term (the leakage at 1 Pa) keeps the
                // test meaningful at zero flow
                double scale = Math.Abs(current.MassRate) + Math.Abs(current.Flow.MassRate) + density * Characteristics.LinearLeakage;
                if (Math.Abs(current.Residual) <= 1e-15 * scale)
                    break;
                bool outside = ((x - upper) * current.Slope - current.Residual) * ((x - lower) * current.Slope - current.Residual) > 0.0;
                if (outside || Math.Abs(2.0 * current.Residual) > Math.Abs(previousStep * current.Slope))
                {
                    previousStep = step;
                    step = 0.5 * (upper - lower);
                    x = lower + step;
                }
                else
                {
                    previousStep = step;
                    step = current.Residual / current.Slope;
                    x -= step;
                }
                current = Residual(x);
                if (current.Residual > 0.0)
                    upper = x;
                else
                    lower = x;
                if (Math.Abs(step) <= 1e-15 * Math.Max(Math.Abs(x), 1e-6))
                    break;
            }

            // Derivatives of ṁ = ρ·Q(x) with x(p₁, p₂) from the implicit function theorem
            double a = density * current.LeakageSlope;
            double g1 = current.Flow.MassRateDerivativePressure1;
            double g2 = current.Flow.MassRateDerivativePressure2;
            double denominator = a + g1;
            return (x, new LumpedElementFlow(current.MassRate, a * g1 / denominator, a * g2 / denominator));
        }
    }

    /// <summary>
    /// The power section as the mechanics sees it over an outer step of mode TwoWay (note D4): a linear law around the
    /// means of the step, Q = Q̄ + (Δp_m − Δp̄)/Z.
    /// </summary>
    /// <param name="MeanPressureDrop">Δp̄, the mean pressure drop of the motor torque over the step, T̄/(η·V) [Pa].</param>
    /// <param name="FlowRate">Q̄, the mean flow through the motor that the mechanics took over the step [m³/s].</param>
    /// <param name="Impedance">Z, the rise of the mean pressure drop of the mechanics with the mean flow [Pa·s/m³], positive.</param>
    public readonly record struct MotorInterfaceLaw(double MeanPressureDrop, double FlowRate, double Impedance)
    {
        /// <summary>Pressure drop at a volumetric flow [Pa].</summary>
        public double PressureDrop(double flowRate) => MeanPressureDrop + Impedance * (flowRate - FlowRate);
    }
}
