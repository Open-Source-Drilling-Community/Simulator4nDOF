namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// Pressure loss of a downhole tool (MWD, rotary steerable, sub) given by the pressure-loss constants of its
    /// drill-string part: Δp = C_low·Q² below the threshold flow rate Q_t and
    /// Δp = C_low·Q_t² + C_high·(Q² − Q_t²) above it, with Q = ṁ/ρ the volumetric rate through the tool.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Assumption.</b> The DrillString service does not document <c>PressureLossConstantLowFlowRate</c>,
    /// <c>PressureLossConstantHighFlowRate</c> and <c>FlowrateThresholdValue</c> (open question 4 of the plan).
    /// They are read here as C [Pa·s²/m⁶] in Δp = C·Q² and Q_t [m³/s]. The law is continuous at Q_t, its
    /// derivative jumps there when the constants differ. Confirm the definitions before relying on the
    /// values; the law sits behind <see cref="ILumpedHydraulicElement"/>, so a correction changes this class
    /// only.
    /// </para>
    /// <para>
    /// The quadratic law is regularised near zero flow like the orifice, on both sides of the threshold: Q² becomes
    /// q(Q) = Q·√(Q² + Q_ε²), so Δp = C_low·q(Q) up to Q_t and Δp = C_low·q(Q_t) + C_high·(q(Q) − q(Q_t)) above it.
    /// The slope dΔp/dQ is then at least min(C_low, C_high)·Q_ε at every flow rate, however small Q_t is (even 0),
    /// as the inversion in <see cref="ResistanceElement"/> needs. For Q ≫ Q_ε it is the quadratic law above.
    /// </para>
    /// </remarks>
    public sealed class ToolPressureLoss : ResistanceElement
    {
        /// <summary>Default regularisation flow rate Q_ε [m³/s] (0.1 L/s).</summary>
        public const double DefaultRegularizationFlowRate = 1e-4;

        // Fluid volume inside the tool [m³], which the network gives as storage to the nodes at its ends
        private readonly double storageVolume;

        /// <param name="lowFlowRateConstant">C_low ≥ 0 [Pa·s²/m⁶].</param>
        /// <param name="highFlowRateConstant">C_high ≥ 0 [Pa·s²/m⁶], positive when a threshold is given; C_low when null.</param>
        /// <param name="thresholdFlowRate">Q_t ≥ 0 [m³/s]; no threshold when null.</param>
        /// <param name="storageVolume">Fluid volume inside the tool [m³].</param>
        /// <param name="regularizationFlowRate">Q_ε &gt; 0 [m³/s].</param>
        public ToolPressureLoss(double lowFlowRateConstant, double? highFlowRateConstant = null, double? thresholdFlowRate = null, double storageVolume = 0.0, double regularizationFlowRate = DefaultRegularizationFlowRate)
        {
            // A missing high-flow constant means a single constant at all flow rates
            double high = highFlowRateConstant ?? lowFlowRateConstant;
            // Validation: finite non-negative constants, at least one of them positive, a finite non-negative
            // threshold when one is given, a finite non-negative storage volume and a finite positive
            // regularisation rate (the negated comparisons also catch NaN)
            if (!(lowFlowRateConstant >= 0.0) || double.IsInfinity(lowFlowRateConstant) || !(high >= 0.0) || double.IsInfinity(high))
                throw new ArgumentOutOfRangeException(nameof(lowFlowRateConstant), "The pressure-loss constants must be non-negative and finite.");
            if (!(lowFlowRateConstant > 0.0 || high > 0.0))
                throw new ArgumentOutOfRangeException(nameof(lowFlowRateConstant), "At least one pressure-loss constant must be positive.");
            if (thresholdFlowRate is double threshold && (!(threshold >= 0.0) || double.IsInfinity(threshold)))
                throw new ArgumentOutOfRangeException(nameof(thresholdFlowRate), "The threshold flow rate must be non-negative and finite.");
            // Above a threshold the law rises with C_high alone: a zero constant would make it flat there, and a flat
            // law has no inverse (no mass rate would give a pressure loss above the loss at Q_t)
            if (thresholdFlowRate != null && !(high > 0.0))
                throw new ArgumentOutOfRangeException(nameof(highFlowRateConstant), "With a threshold flow rate, the pressure-loss constant above it must be positive, so that the pressure loss keeps increasing with the flow rate.");
            if (!(storageVolume >= 0.0) || double.IsInfinity(storageVolume))
                throw new ArgumentOutOfRangeException(nameof(storageVolume), "The storage volume must be non-negative and finite.");
            if (!(regularizationFlowRate > 0.0) || double.IsInfinity(regularizationFlowRate))
                throw new ArgumentOutOfRangeException(nameof(regularizationFlowRate), "The regularisation flow rate must be positive and finite.");
            // Without a threshold the high-flow constant applies everywhere, unless only the low one is given.
            LowFlowRateConstant = thresholdFlowRate == null && highFlowRateConstant != null ? high : lowFlowRateConstant;
            HighFlowRateConstant = high;
            // No threshold: Q_t = ∞, so Law always takes its first branch, with the single constant chosen above
            ThresholdFlowRate = thresholdFlowRate ?? double.PositiveInfinity;
            RegularizationFlowRate = regularizationFlowRate;
            this.storageVolume = storageVolume;
            // The first branch of Law contains zero flow, where R'(0) = C_low·Q_ε/ρ must be positive for the
            // inversion of ResistanceElement.MassRate
            if (!(LowFlowRateConstant > 0.0))
                throw new ArgumentOutOfRangeException(nameof(lowFlowRateConstant), "The pressure-loss constant below the threshold must be positive, so that the law is invertible at zero flow.");
        }

        /// <summary>C_low [Pa·s²/m⁶].</summary>
        public double LowFlowRateConstant { get; }

        /// <summary>C_high [Pa·s²/m⁶].</summary>
        public double HighFlowRateConstant { get; }

        /// <summary>Q_t [m³/s]; infinite when the tool has a single constant.</summary>
        public double ThresholdFlowRate { get; }

        /// <summary>Q_ε [m³/s].</summary>
        public double RegularizationFlowRate { get; }

        /// <inheritdoc/>
        public override double StorageVolume => storageVolume;

        /// <summary>Δp(Q) and dΔp/dQ for Q ≥ 0.</summary>
        private (double Loss, double Derivative) Law(double flowRate)
        {
            // Up to the threshold: the regularised quadratic law Δp = C_low·q(Q) [Pa], ≈ C_low·Q² for Q ≫ Q_ε and
            // linear near zero flow, with dΔp/dQ = C_low·q'(Q) [Pa·s/m³]
            (double square, double squareSlope) = RegularizedSquare(flowRate);
            if (flowRate <= ThresholdFlowRate)
                return (LowFlowRateConstant * square, LowFlowRateConstant * squareSlope);
            // Above the threshold: the loss reached at Q_t plus C_high times the further rise of the same regularised
            // square, Δp = C_low·q(Q_t) + C_high·(q(Q) − q(Q_t)) ≈ C_low·Q_t² + C_high·(Q² − Q_t²). The law is
            // continuous at Q_t; its slope C_high·q'(Q) ≥ C_high·Q_ε stays positive however small Q_t is, and jumps at
            // Q_t when the constants differ
            double atThreshold = RegularizedSquare(ThresholdFlowRate).Value;
            return (LowFlowRateConstant * atThreshold + HighFlowRateConstant * (square - atThreshold), HighFlowRateConstant * squareSlope);
        }

        /// <summary>
        /// The regularised square q(Q) = Q·√(Q² + Q_ε²) [m⁶/s²] and its slope q'(Q) = √(Q² + Q_ε²) + Q²/√(Q² + Q_ε²)
        /// [m³/s], which is at least Q_ε.
        /// </summary>
        private (double Value, double Derivative) RegularizedSquare(double flowRate)
        {
            double root = Math.Sqrt(flowRate * flowRate + RegularizationFlowRate * RegularizationFlowRate);
            return (flowRate * root, root + flowRate * flowRate / root);
        }

        /// <inheritdoc/>
        public override ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context)
        {
            if (!(context.Density > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "The density must be positive.");
            // Volumetric rate through the tool, Q = ṁ/ρ [m³/s]
            double flowRate = massRate / context.Density;
            // The law is odd: evaluate it at |Q| and give the loss the sign of Q. Chain rule for the slope,
            // dR/dṁ = (dΔp/dQ)·(dQ/dṁ) = (dΔp/dQ)/ρ, positive in both directions
            (double loss, double derivative) = Law(Math.Abs(flowRate));
            return new ResistanceLoss(Math.Sign(flowRate) * loss, derivative / context.Density);
        }
    }
}
