namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>Frictional pressure loss of a resistance and its derivative.</summary>
    /// <param name="PressureLoss">R(ṁ) [Pa], with the sign of ṁ.</param>
    /// <param name="Derivative">dR/dṁ [Pa·s/kg], positive.</param>
    public readonly record struct ResistanceLoss(double PressureLoss, double Derivative);

    /// <summary>
    /// A passive lumped element described by its resistance law Δp = R(ṁ) (section 3.5 of the integration
    /// plan): the frictional pressure loss from node 1 to node 2 at the mass rate ṁ from node 1 to node 2. The
    /// mass rate ṁ(p₁, p₂) of <see cref="ILumpedHydraulicElement"/> is its inverse, found by a safeguarded
    /// Newton iteration; derived classes may override <see cref="Evaluate"/> with a closed form.
    /// </summary>
    /// <remarks>
    /// Contract of the law: R is odd in ṁ, increasing, continuous, and dR/dṁ &gt; 0 at ṁ = 0, so that the
    /// inverse is defined and smooth around Δp = 0. Laws that are quadratic in ṁ are regularised near zero
    /// flow for that reason. Gravity is not part of R: the network adds the hydrostatic head of the element.
    /// </remarks>
    public abstract class ResistanceElement : ILumpedHydraulicElement
    {
        private const int MaximumIterations = 200;

        /// <summary>R(ṁ) and dR/dṁ at a mass rate [kg/s], for the fluid described by <paramref name="context"/>.</summary>
        /// <param name="massRate">ṁ from node 1 to node 2 [kg/s].</param>
        /// <param name="context">Density and temperature of the fluid in the element; the pressures only select the rheology.</param>
        public abstract ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context);

        /// <inheritdoc/>
        public virtual double Inertance => 0.0;

        /// <inheritdoc/>
        public virtual double StorageVolume => 0.0;

        /// <inheritdoc/>
        public virtual LumpedElementFlow Evaluate(in LumpedElementContext context)
        {
            double massRate = MassRate(context.Pressure1 - context.Pressure2, context, out double derivative);
            return new LumpedElementFlow(massRate, derivative, -derivative);
        }

        /// <summary>
        /// ṁ such that R(ṁ) = Δp, and dṁ/dΔp = 1/R'(ṁ).
        /// </summary>
        /// <param name="pressureDifference">Δp = p₁ − p₂ without the hydrostatic head [Pa].</param>
        /// <param name="context">Fluid in the element.</param>
        /// <param name="derivative">dṁ/dΔp [kg/(s·Pa)].</param>
        public double MassRate(double pressureDifference, in LumpedElementContext context, out double derivative)
        {
            if (!double.IsFinite(pressureDifference))
                throw new ArgumentOutOfRangeException(nameof(pressureDifference), "The pressure difference must be finite.");
            ResistanceLoss atZero = PressureLoss(0.0, context);
            if (!(atZero.Derivative > 0.0) || double.IsInfinity(atZero.Derivative))
                throw new InvalidOperationException($"{GetType().Name}: dR/dṁ must be positive and finite at zero flow.");
            if (pressureDifference == 0.0)
            {
                derivative = 1.0 / atZero.Derivative;
                return 0.0;
            }

            double target = Math.Abs(pressureDifference);
            double sign = Math.Sign(pressureDifference);
            // R is odd, so solve R(m) = |Δp| for m ≥ 0. The laminar estimate |Δp|/R'(0) brackets the root from
            // above for laws that grow faster than linearly; otherwise the bracket is widened.
            double lower = 0.0;
            double upper = target / atZero.Derivative;
            ResistanceLoss loss = PressureLoss(upper, context);
            for (int k = 0; k < MaximumIterations && loss.PressureLoss < target; k++)
            {
                lower = upper;
                upper *= 2.0;
                loss = PressureLoss(upper, context);
            }
            if (loss.PressureLoss < target)
                throw new InvalidOperationException($"{GetType().Name}: no mass rate gives a pressure loss of {target:G6} Pa.");

            // Newton from the upper bracket, which converges monotonically for a convex law; bisection otherwise.
            double m = upper;
            for (int iteration = 0; iteration < MaximumIterations; iteration++)
            {
                double residual = loss.PressureLoss - target;
                if (residual > 0.0)
                    upper = m;
                else
                    lower = m;
                if (Math.Abs(residual) <= 1e-14 * target)
                    break;
                double next = m - residual / loss.Derivative;
                if (!(next > lower) || !(next < upper))
                    next = 0.5 * (lower + upper);
                if (Math.Abs(next - m) <= 1e-15 * Math.Abs(m))
                {
                    m = next;
                    loss = PressureLoss(m, context);
                    break;
                }
                m = next;
                loss = PressureLoss(m, context);
            }
            derivative = 1.0 / loss.Derivative;
            return sign * m;
        }
    }
}
