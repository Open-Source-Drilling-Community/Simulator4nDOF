namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions
{
    /// <summary>
    /// A mass rate or a pressure that follows set points: when a new target is set, the value moves to it
    /// linearly over the ramp duration, starting from the value it had at that time. A pump driven by flow-rate
    /// set points, or a choke driven by back-pressure set points (stage 5 of the integration plan).
    /// </summary>
    /// <remarks>
    /// The value is continuous in time: a target set at time t starts its ramp from the value at t, so the
    /// trapezoidal integration of the boundary flows stays consistent. Times before the last target are not
    /// evaluated again (the network only moves forward); there the value is held at the ramp's starting value.
    /// </remarks>
    public sealed class RampedBoundaryCondition : IHydraulicBoundaryCondition
    {
        // The current ramp: from startValue at startTime to targetValue at startTime + RampDuration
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
            // A pressure condition must stay a positive absolute pressure
            if (kind == HydraulicBoundaryKind.Pressure && !(initialValue > 0.0))
                throw new ArgumentOutOfRangeException(nameof(initialValue), "A prescribed pressure must be a positive absolute pressure.");
            if (!(rampDuration >= 0.0) || double.IsInfinity(rampDuration))
                throw new ArgumentOutOfRangeException(nameof(rampDuration), "The ramp duration must be non-negative and finite.");
            Kind = kind;
            RampDuration = rampDuration;
            // No ramp yet: start and target are the initial value, and a start at −∞ puts every time after the
            // end of that ramp, so the value is the initial value until the first new target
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
            // The same set point repeated at every outer step must not restart the ramp under way
            if (target == targetValue)
                return;
            // New ramp from the value at this time, which may lie part-way along the previous ramp: the value
            // does not jump
            startValue = Evaluate(time);
            targetValue = target;
            startTime = time;
        }

        /// <summary>
        /// Scales the ramp under way, its start and its target, by a factor from now on: a mass rate that follows a volumetric
        /// set point when the density of what is pumped changes (stage 11). The value jumps by the factor.
        /// </summary>
        public void Scale(double factor)
        {
            if (!(factor > 0.0) || double.IsInfinity(factor))
                throw new ArgumentOutOfRangeException(nameof(factor), "The factor must be positive and finite.");
            startValue *= factor;
            targetValue *= factor;
        }

        /// <inheritdoc/>
        public double Evaluate(double time)
        {
            // At or before the start of the ramp: its starting value
            if (!(time > startTime))
                return startValue;
            // Ramp completed, or no ramp (a step change): the target
            if (RampDuration <= 0.0 || time >= startTime + RampDuration)
                return targetValue;
            // Under way: linear interpolation between the starting value and the target
            return startValue + (targetValue - startValue) * (time - startTime) / RampDuration;
        }
    }
}
