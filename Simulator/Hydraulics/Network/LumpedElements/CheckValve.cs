namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// A basic check valve in series with a resistance, for example the float valve above the bit nozzles (stage
    /// 6 step 6 of the integration plan): flow in the normal direction meets the resistance alone, reverse flow
    /// meets it multiplied by <see cref="ReverseResistanceFactor"/>, so the valve stops flow from the annulus into
    /// the string and gives closed-end displacement. The full float valve with a cracking pressure comes in
    /// stage 10.
    /// </summary>
    /// <remarks>
    /// The law is R(ṁ) = R_inner(ṁ)·g(ṁ), with g = 1 for ṁ ≥ 0, g = K for ṁ ≤ −ṁ_s and a C¹ step in between, the
    /// regularisation that the Newton solve of the node cluster needs. R stays odd in its magnitude only for
    /// ṁ ≥ 0; it increases everywhere, since R_inner and dg/dṁ have opposite signs for reverse flow. With
    /// K = 10⁶ the reverse flow is a thousandth of the forward flow at the same pressure difference (on a
    /// square-root law).
    /// </remarks>
    public sealed class CheckValve : ResistanceElement
    {
        /// <summary>Default ratio of the reverse to the forward resistance.</summary>
        public const double DefaultReverseResistanceFactor = 1e6;

        /// <param name="inner">Resistance the flow meets in the normal direction, for example the nozzles.</param>
        /// <param name="regularizationMassRate">ṁ_s &gt; 0, the reverse mass rate over which the valve closes [kg/s].</param>
        /// <param name="reverseResistanceFactor">K &gt; 1.</param>
        public CheckValve(ResistanceElement inner, double regularizationMassRate, double reverseResistanceFactor = DefaultReverseResistanceFactor)
        {
            Inner = inner ?? throw new ArgumentNullException(nameof(inner));
            if (!(regularizationMassRate > 0.0) || double.IsInfinity(regularizationMassRate))
                throw new ArgumentOutOfRangeException(nameof(regularizationMassRate), "The regularisation mass rate must be positive and finite.");
            if (!(reverseResistanceFactor > 1.0) || double.IsInfinity(reverseResistanceFactor))
                throw new ArgumentOutOfRangeException(nameof(reverseResistanceFactor), "The reverse resistance factor must exceed 1.");
            RegularizationMassRate = regularizationMassRate;
            ReverseResistanceFactor = reverseResistanceFactor;
        }

        /// <summary>Resistance in the normal direction.</summary>
        public ResistanceElement Inner { get; }

        /// <summary>ṁ_s, the reverse mass rate over which the valve closes [kg/s].</summary>
        public double RegularizationMassRate { get; }

        /// <summary>K, the reverse resistance over the forward one.</summary>
        public double ReverseResistanceFactor { get; }

        /// <inheritdoc/>
        public override double StorageVolume => Inner.StorageVolume;

        /// <inheritdoc/>
        public override double Inertance => Inner.Inertance;

        /// <inheritdoc/>
        public override ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context)
        {
            ResistanceLoss inner = Inner.PressureLoss(massRate, context);
            if (massRate >= 0.0)
                return inner;
            // C¹ step 3t² − 2t³ in t = −ṁ/ṁ_s ∈ [0, 1], from g = 1 at zero flow to g = K in reverse flow
            double t = Math.Min(-massRate / RegularizationMassRate, 1.0);
            double step = t * t * (3.0 - 2.0 * t);
            double factor = 1.0 + (ReverseResistanceFactor - 1.0) * step;
            // dg/dṁ = (K − 1)·(6t − 6t²)·dt/dṁ with dt/dṁ = −1/ṁ_s inside the step, zero beyond it
            double factorDerivative = t < 1.0 ? -(ReverseResistanceFactor - 1.0) * 6.0 * t * (1.0 - t) / RegularizationMassRate : 0.0;
            return new ResistanceLoss(inner.PressureLoss * factor, inner.Derivative * factor + inner.PressureLoss * factorDerivative);
        }

        /// <inheritdoc/>
        /// <remarks>
        /// The law is not odd, so the inverse of the base class (which solves for |ṁ| and restores the sign) does
        /// not apply to reverse flow. Forward flow is that of the inner resistance; reverse flow is found by Newton
        /// with bisection in [ṁ_inner(Δp), 0], since the valve only adds resistance.
        /// </remarks>
        public override LumpedElementFlow Evaluate(in LumpedElementContext context)
        {
            double difference = context.Pressure1 - context.Pressure2;
            if (difference >= 0.0)
                return Inner.Evaluate(context);
            // Bracket: the inner resistance alone would pass more reverse flow than the valve
            double lower = Inner.Evaluate(context).MassRate, upper = 0.0;
            double m = 0.5 * lower;
            ResistanceLoss loss = PressureLoss(m, context);
            for (int iteration = 0; iteration < 100; iteration++)
            {
                // R increases with ṁ: the sign of R(m) − Δp tells on which side of the root m lies
                double residual = loss.PressureLoss - difference;
                if (residual > 0.0)
                    upper = m;
                else
                    lower = m;
                if (Math.Abs(residual) <= 1e-13 * Math.Abs(difference))
                    break;
                double next = m - residual / loss.Derivative;
                if (!(next > lower) || !(next < upper))
                    next = 0.5 * (lower + upper);
                if (Math.Abs(next - m) <= 1e-15 * Math.Abs(m))
                    break;
                m = next;
                loss = PressureLoss(m, context);
            }
            // dṁ/dΔp = 1/R'(ṁ), and ∂ṁ/∂p₂ = −∂ṁ/∂p₁
            double derivative = 1.0 / loss.Derivative;
            return new LumpedElementFlow(m, derivative, -derivative);
        }
    }
}
