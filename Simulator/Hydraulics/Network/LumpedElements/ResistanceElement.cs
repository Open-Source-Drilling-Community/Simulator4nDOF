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
    /// <para>
    /// A passage with a yield stress adds a jump of ±<see cref="YieldPressureLoss"/> to R at ṁ = 0, which
    /// <see cref="PressureLoss"/> includes for ṁ ≠ 0; its derivative leaves the jump out. The inverse then has a dead band:
    /// ṁ = 0 while |Δp| is at most that loss.
    /// </para>
    /// </remarks>
    public abstract class ResistanceElement : ILumpedHydraulicElement
    {
        // Cap shared by the widening of the bracket (doublings of its upper bound) and by the safeguarded Newton
        // iteration of MassRate
        private const int MaximumIterations = 200;

        /// <summary>R(ṁ) and dR/dṁ at a mass rate [kg/s], for the fluid described by <paramref name="context"/>.</summary>
        /// <param name="massRate">ṁ from node 1 to node 2 [kg/s].</param>
        /// <param name="context">Density and temperature of the fluid in the element; the pressures only select the rheology.</param>
        public abstract ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context);

        /// <summary>
        /// Pressure difference that the element holds without flow [Pa]: L·4τ_y/D_h of a passage with a yield stress; 0 otherwise.
        /// </summary>
        /// <param name="context">Fluid in the element.</param>
        public virtual double YieldPressureLoss(in LumpedElementContext context) => 0.0;

        // dṁ/dΔp in the dead band of a yield stress, relative to that just outside it. The exact value is 0, which would make
        // the Jacobian of a cluster singular where nothing else holds a node pressure
        private const double DeadBandConductance = 1e-9;

        // A pure resistance has neither inertance nor storage. Derived classes that hold fluid (tools, short
        // passages, series of them) override StorageVolume, which the network gives to the nodes at their ends.
        /// <inheritdoc/>
        public virtual double Inertance => 0.0;

        /// <inheritdoc/>
        public virtual double StorageVolume => 0.0;

        /// <inheritdoc/>
        public virtual LumpedElementFlow Evaluate(in LumpedElementContext context)
        {
            // The flow depends on the pressures only through Δp = p₁ − p₂ (the link has already added the
            // hydrostatic head of the element to p₁), so ∂ṁ/∂p₁ = dṁ/dΔp and ∂ṁ/∂p₂ = −dṁ/dΔp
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
            // Slope of the law at zero flow, R'(0) [Pa·s/kg], the laminar resistance. The contract requires it to
            // be positive and finite; otherwise the inverse is not defined, or not smooth, around Δp = 0
            ResistanceLoss atZero = PressureLoss(0.0, context);
            if (!(atZero.Derivative > 0.0) || double.IsInfinity(atZero.Derivative))
                throw new InvalidOperationException($"{GetType().Name}: dR/dṁ must be positive and finite at zero flow.");
            // No pressure difference, no flow; the derivative there is the inverse laminar resistance 1/R'(0)
            if (pressureDifference == 0.0)
            {
                derivative = (YieldPressureLoss(context) > 0.0 ? DeadBandConductance : 1.0) / atZero.Derivative;
                return 0.0;
            }

            // Solve for the magnitude |Δp| and give the result the sign of Δp at the end
            double target = Math.Abs(pressureDifference);
            // Within the yield pressure loss the fluid sticks
            double held = YieldPressureLoss(context);
            if (target <= held)
            {
                derivative = DeadBandConductance / atZero.Derivative;
                return 0.0;
            }
            double sign = Math.Sign(pressureDifference);
            // R is odd, so solve R(m) = |Δp| for m ≥ 0. The laminar estimate |Δp|/R'(0) brackets the root from
            // above for laws that grow faster than linearly; otherwise the bracket is widened.
            double lower = 0.0;
            double upper = (target - held) / atZero.Derivative;
            ResistanceLoss loss = PressureLoss(upper, context);
            // Widening: while R(upper) < |Δp| the root lies above "upper", which becomes the lower bound, and the
            // upper bound doubles
            for (int k = 0; k < MaximumIterations && loss.PressureLoss < target; k++)
            {
                lower = upper;
                upper *= 2.0;
                loss = PressureLoss(upper, context);
            }
            // A law that levels off below |Δp| cannot produce this pressure loss at any mass rate
            if (loss.PressureLoss < target)
                throw new InvalidOperationException($"{GetType().Name}: no mass rate gives a pressure loss of {target:G6} Pa.");

            // Newton from the upper bracket, which converges monotonically for a convex law; bisection otherwise.
            double m = upper;
            for (int iteration = 0; iteration < MaximumIterations; iteration++)
            {
                // Residual R(m) − |Δp| [Pa]. R increases, so its sign tells on which side of the root m lies, and
                // m replaces the bound on that side: the bracket [lower, upper] shrinks around the root
                double residual = loss.PressureLoss - target;
                if (residual > 0.0)
                    upper = m;
                else
                    lower = m;
                // Converged when the pressure loss matches |Δp| to 10⁻¹⁴ relative
                if (Math.Abs(residual) <= 1e-14 * target)
                    break;
                // Newton step on R(m) = |Δp|. A step that leaves the bracket (or is not a number, e.g. where
                // R' = 0) is replaced by bisection of the bracket
                double next = m - residual / loss.Derivative;
                if (!(next > lower) || !(next < upper))
                    next = 0.5 * (lower + upper);
                // Stagnation: the step no longer changes m in floating point; take it, evaluate R and R' there
                // for the derivative below, and stop
                if (Math.Abs(next - m) <= 1e-15 * Math.Abs(m))
                {
                    m = next;
                    loss = PressureLoss(m, context);
                    break;
                }
                // Accept the step and evaluate the law at the new iterate
                m = next;
                loss = PressureLoss(m, context);
            }
            // Derivative of the inverse function, dṁ/dΔp = 1/R'(ṁ), at the converged rate (or at the last iterate
            // if the cap was reached; no error is raised then). R' is even, so it holds for either sign of Δp
            derivative = 1.0 / loss.Derivative;
            return sign * m;
        }
    }
}
