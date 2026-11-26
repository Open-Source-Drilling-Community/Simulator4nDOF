namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Numerics
{
    /// <summary>
    /// Foot of a characteristic at the previous time level, and linear interpolation there
    /// (section 3.4 of the integration plan, eq. 53–54 of Cayeux, OMAE2026-176602).
    /// </summary>
    /// <remarks>
    /// The foot of the characteristic through grid point P lies in the interval between P and its
    /// neighbour on the upstream side of that characteristic: P − 1 for C⁺, P + 1 for C⁻. Its position is
    /// given as θ = |s_P − s_foot|/Δs ∈ [0, 1]. The characteristic speed is taken as linear over the
    /// interval, so θ solves θ·Δs = Δt·σ(θ) with σ(θ) = σ_P + θ·(σ_N − σ_P) exactly (inverse
    /// interpolation of Wylie and Streeter). σ is the speed towards P: u + c for C⁺, c − u for C⁻.
    /// <para>
    /// Linear interpolation is the choice of stage 1. With the grid derived from the time step at
    /// Courant 0.95 (section 3.5) it keeps more than 95 % of a 1 Hz wave over 5 km
    /// (<c>SingleConduitTests</c>), so cubic Hermite or time-line interpolation is not needed yet.
    /// </para>
    /// </remarks>
    public static class CharacteristicFoot
    {
        /// <summary>Round-off allowance on θ = 1, at Courant number 1.</summary>
        public const double Tolerance = 1e-9;

        /// <summary>
        /// θ ∈ [0, 1], the distance from P to the foot in units of Δs. Throws when the foot would leave the
        /// neighbouring interval, i.e. when the CFL condition (|u| + c)·Δt ≤ Δs is violated.
        /// </summary>
        /// <param name="speedAtPoint">σ_P ≥ 0, the characteristic speed towards P at P [m/s].</param>
        /// <param name="speedAtNeighbour">σ_N ≥ 0, the same at the neighbour [m/s].</param>
        /// <param name="gridSpacing">Δs [m].</param>
        /// <param name="timeStep">Δt [s].</param>
        public static double Locate(double speedAtPoint, double speedAtNeighbour, double gridSpacing, double timeStep)
        {
            if (!(speedAtPoint >= 0.0) || !(speedAtNeighbour >= 0.0))
                throw new InvalidOperationException($"Supersonic or undefined characteristic speed ({speedAtPoint} m/s, {speedAtNeighbour} m/s).");
            double denominator = gridSpacing - timeStep * (speedAtNeighbour - speedAtPoint);
            double theta = denominator > 0.0 ? timeStep * speedAtPoint / denominator : double.PositiveInfinity;
            if (!(theta <= 1.0))
            {
                if (theta <= 1.0 + Tolerance)
                    return 1.0;
                throw new InvalidOperationException(
                    $"The foot of a characteristic leaves its neighbouring interval (θ = {theta:G6}): the time step {timeStep:G6} s violates the CFL condition for Δs = {gridSpacing:G6} m.");
            }
            return theta;
        }

        /// <summary>Linear interpolation at θ from P towards its neighbour N.</summary>
        public static double Interpolate(double valueAtPoint, double valueAtNeighbour, double theta) =>
            valueAtPoint + theta * (valueAtNeighbour - valueAtPoint);
    }
}
