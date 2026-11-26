namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Time step and grid rules of section 3.5 of the integration plan.
    /// </summary>
    /// <remarks>
    /// The CFL condition uses the characteristic speeds: Δt ≤ Cr·Δs/(|u| + c), which corrects eq. (55) of
    /// the paper. Linear interpolation damps waves strongly below Courant 1, so the grid is derived from the
    /// time step rather than the other way round: Δs_b = (|u| + c_ref)·Δt_h/Cr_target with
    /// Cr_target ≈ 0.95, rounded down to a whole number of intervals so that the Courant number stays at or
    /// below the target.
    /// </remarks>
    public static class HydraulicTimeStepping
    {
        /// <summary>Default target Courant number.</summary>
        public const double DefaultTargetCourantNumber = 0.95;

        /// <summary>
        /// Number of intervals N of a branch, such that (|u| + c_ref)·Δt/Δs ≤ Cr_target with Δs = L/N: the
        /// largest N, at least one.
        /// </summary>
        /// <param name="length">L [m].</param>
        /// <param name="referenceCharacteristicSpeed">|u| + c_ref [m/s].</param>
        /// <param name="timeStep">Hydraulic time step Δt_h [s].</param>
        /// <param name="targetCourantNumber">Cr_target in (0, 1].</param>
        public static int IntervalCount(double length, double referenceCharacteristicSpeed, double timeStep, double targetCourantNumber = DefaultTargetCourantNumber)
        {
            if (!(length > 0.0) || double.IsInfinity(length))
                throw new ArgumentOutOfRangeException(nameof(length), "The length must be positive and finite.");
            if (!(referenceCharacteristicSpeed > 0.0) || double.IsInfinity(referenceCharacteristicSpeed))
                throw new ArgumentOutOfRangeException(nameof(referenceCharacteristicSpeed), "The characteristic speed must be positive and finite.");
            if (!(timeStep > 0.0) || double.IsInfinity(timeStep))
                throw new ArgumentOutOfRangeException(nameof(timeStep), "The time step must be positive and finite.");
            ValidateCourantNumber(targetCourantNumber);
            double minimumSpacing = referenceCharacteristicSpeed * timeStep / targetCourantNumber;
            return Math.Max(1, (int)Math.Floor(length / minimumSpacing * (1.0 + 1e-12)));
        }

        /// <summary>
        /// Number of equal sub-steps that cover <paramref name="duration"/> without exceeding
        /// <paramref name="maximumStep"/>.
        /// </summary>
        public static int SubStepCount(double duration, double maximumStep)
        {
            if (!(duration >= 0.0) || double.IsInfinity(duration))
                throw new ArgumentOutOfRangeException(nameof(duration), "The duration must be non-negative and finite.");
            if (!(maximumStep > 0.0))
                throw new ArgumentOutOfRangeException(nameof(maximumStep), "The maximum step must be positive.");
            return Math.Max(1, (int)Math.Ceiling(duration / maximumStep));
        }

        internal static void ValidateCourantNumber(double courantNumber)
        {
            if (!(courantNumber > 0.0) || !(courantNumber <= 1.0))
                throw new ArgumentOutOfRangeException(nameof(courantNumber), "The Courant number must lie in (0, 1].");
        }
    }
}
