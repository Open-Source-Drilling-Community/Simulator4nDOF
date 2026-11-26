namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions
{
    /// <summary>Prescribed external mass rate, positive into the node, for example a pump.</summary>
    public sealed class MassRateBoundaryCondition : IHydraulicBoundaryCondition
    {
        private readonly Func<double, double> massRate;

        /// <param name="massRate">Mass rate into the node [kg/s] as a function of time [s].</param>
        public MassRateBoundaryCondition(Func<double, double> massRate)
        {
            this.massRate = massRate ?? throw new ArgumentNullException(nameof(massRate));
        }

        /// <param name="massRate">Constant mass rate into the node [kg/s].</param>
        public MassRateBoundaryCondition(double massRate) : this(_ => massRate)
        {
            if (!double.IsFinite(massRate))
                throw new ArgumentOutOfRangeException(nameof(massRate), "The mass rate must be finite.");
        }

        /// <summary>
        /// Linear ramp from zero at <paramref name="startTime"/> to <paramref name="finalMassRate"/> after
        /// <paramref name="rampDuration"/>, constant afterwards; a step when the duration is zero.
        /// </summary>
        /// <param name="finalMassRate">Mass rate into the node at the end of the ramp [kg/s].</param>
        /// <param name="rampDuration">Duration of the ramp [s], ≥ 0.</param>
        /// <param name="startTime">Start of the ramp [s]; the rate is zero before it.</param>
        public static MassRateBoundaryCondition Ramp(double finalMassRate, double rampDuration, double startTime = 0.0)
        {
            if (!double.IsFinite(finalMassRate))
                throw new ArgumentOutOfRangeException(nameof(finalMassRate), "The mass rate must be finite.");
            if (!(rampDuration >= 0.0) || double.IsInfinity(rampDuration))
                throw new ArgumentOutOfRangeException(nameof(rampDuration), "The ramp duration must be non-negative and finite.");
            return new MassRateBoundaryCondition(t =>
            {
                if (!(t > startTime))
                    return 0.0;
                if (!(t < startTime + rampDuration))
                    return finalMassRate;
                return finalMassRate * (t - startTime) / rampDuration;
            });
        }

        /// <summary>
        /// Valve closure: the rate keeps <paramref name="initialMassRate"/> until <paramref name="closureStart"/>,
        /// then follows (1 − (t − t₀)/T_c)^m down to zero at t₀ + T_c, and stays zero. An instantaneous
        /// closure has T_c = 0.
        /// </summary>
        /// <param name="initialMassRate">Mass rate into the node before the closure [kg/s].</param>
        /// <param name="closureStart">t₀ [s].</param>
        /// <param name="closureDuration">T_c [s], ≥ 0.</param>
        /// <param name="exponent">m &gt; 0: 1 for a linear closure.</param>
        public static MassRateBoundaryCondition Closure(double initialMassRate, double closureStart, double closureDuration, double exponent = 1.0)
        {
            if (!double.IsFinite(initialMassRate))
                throw new ArgumentOutOfRangeException(nameof(initialMassRate), "The mass rate must be finite.");
            if (!(closureDuration >= 0.0) || double.IsInfinity(closureDuration))
                throw new ArgumentOutOfRangeException(nameof(closureDuration), "The closure duration must be non-negative and finite.");
            if (!(exponent > 0.0) || double.IsInfinity(exponent))
                throw new ArgumentOutOfRangeException(nameof(exponent), "The closure exponent must be positive and finite.");
            return new MassRateBoundaryCondition(t =>
            {
                if (!(t > closureStart))
                    return initialMassRate;
                if (!(t < closureStart + closureDuration))
                    return 0.0;
                return initialMassRate * Math.Pow(1.0 - (t - closureStart) / closureDuration, exponent);
            });
        }

        /// <inheritdoc/>
        public HydraulicBoundaryKind Kind => HydraulicBoundaryKind.MassRate;

        /// <inheritdoc/>
        public double Evaluate(double time) => massRate(time);
    }
}
