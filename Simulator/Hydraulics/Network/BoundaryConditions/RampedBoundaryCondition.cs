namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions
{
    /// <summary>
    /// A mass rate or a pressure that follows set points: when a new target is set, the value moves to it
    /// linearly over the ramp duration, starting from the value it had at that time. A pump driven by flow-rate
    /// set points, or a choke driven by back-pressure set points (stage 5 of the integration plan).
    /// </summary>
    /// <remarks>
    /// The value is a function of time for the targets set so far; setting a target does not change the values
    /// before it was set, so the trapezoidal integration of the boundary flows stays consistent.
    /// </remarks>
    public sealed class RampedBoundaryCondition : IHydraulicBoundaryCondition
    {
        private double startValue;
        private double targetValue;
        private double startTime;

        /// <param name="kind">Mass rate or pressure.</param>
        /// <param name="initialValue">Value until the first target [kg/s or Pa].</param>
        /// <param name="rampDuration">Time to move from one target to the next [s], ≥ 0.</param>
        public RampedBoundaryCondition(HydraulicBoundaryKind kind, double initialValue, double rampDuration)
        {
            if (!double.IsFinite(initialValue))
                throw new ArgumentOutOfRangeException(nameof(initialValue), "The initial value must be finite.");
            if (kind == HydraulicBoundaryKind.Pressure && !(initialValue > 0.0))
                throw new ArgumentOutOfRangeException(nameof(initialValue), "A prescribed pressure must be a positive absolute pressure.");
            if (!(rampDuration >= 0.0) || double.IsInfinity(rampDuration))
                throw new ArgumentOutOfRangeException(nameof(rampDuration), "The ramp duration must be non-negative and finite.");
            Kind = kind;
            RampDuration = rampDuration;
            startValue = targetValue = initialValue;
            startTime = double.NegativeInfinity;
        }

        /// <inheritdoc/>
        public HydraulicBoundaryKind Kind { get; }

        /// <summary>Time to move from one target to the next [s].</summary>
        public double RampDuration { get; }

        /// <summary>Current target [kg/s or Pa].</summary>
        public double Target => targetValue;

        /// <summary>Moves towards a new target from <paramref name="time"/> on; nothing changes if the target is the same.</summary>
        /// <param name="target">New target [kg/s or Pa].</param>
        /// <param name="time">Time the ramp starts [s].</param>
        public void SetTarget(double target, double time)
        {
            if (!double.IsFinite(target))
                throw new ArgumentOutOfRangeException(nameof(target), "The target must be finite.");
            if (Kind == HydraulicBoundaryKind.Pressure && !(target > 0.0))
                throw new ArgumentOutOfRangeException(nameof(target), "A prescribed pressure must be a positive absolute pressure.");
            if (target == targetValue)
                return;
            startValue = Evaluate(time);
            targetValue = target;
            startTime = time;
        }

        /// <inheritdoc/>
        public double Evaluate(double time)
        {
            if (!(time > startTime))
                return startValue;
            if (RampDuration <= 0.0 || time >= startTime + RampDuration)
                return targetValue;
            return startValue + (targetValue - startValue) * (time - startTime) / RampDuration;
        }
    }
}
