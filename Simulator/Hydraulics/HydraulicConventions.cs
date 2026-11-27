using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics
{
    /// <summary>
    /// Units, pressure and output conventions of the hydraulic model. Every class in
    /// <c>Simulator/Hydraulics</c> follows them.
    /// </summary>
    /// <remarks>
    /// <list type="bullet">
    ///   <item><b>Units.</b> SI everywhere; temperatures in kelvin.</item>
    ///   <item><b>Pressure</b> is absolute inside the solver, because the PVT laws need it, and in the
    ///   outputs. A client may display gauge pressure, relative to <see cref="AtmosphericPressure"/>.</item>
    ///   <item><b>Depth datum.</b> MD and TVD use the datum of the trajectory, as <c>SimulatorTrajectory</c>
    ///   does. The wellhead depth and the annulus outlet are given on the same datum. TVD is positive
    ///   downwards.</item>
    ///   <item><b>Abscissa.</b> Each conduit has an abscissa s from its inlet (s = 0) to its outlet (s = L);
    ///   velocities are positive towards increasing s. Gravity enters as ρ·g·dz/ds.</item>
    ///   <item><b>External mass rates</b> at nodes are positive into the node.</item>
    ///   <item><b>ECD</b> is (p − p_atm)/(g·TVD), see <see cref="EquivalentCirculatingDensity"/>. It is not
    ///   reported above <see cref="MinimumEcdVerticalDepth"/>, where it is ill-defined.</item>
    ///   <item><b>Flow rate.</b> Set points are volumetric rates at pump-suction conditions (atmospheric
    ///   pressure, mud inlet temperature), converted once to a mass rate, see
    ///   <see cref="MassRateFromSuctionFlowRate"/>.</item>
    ///   <item><b>SPP.</b> Until the surface lines are modelled, "SPP" is the pressure at the inlet node of
    ///   the string conduit, reported as <c>TopOfStringPressure</c>. Once they are, it is the pressure at
    ///   the standpipe sensor.</item>
    /// </list>
    /// </remarks>
    public static class HydraulicConventions
    {
        /// <summary>Atmospheric pressure, the reference of gauge pressures and of pump-suction conditions [Pa].</summary>
        public const double AtmosphericPressure = 101325.0;

        /// <summary>ECD is not reported above this TVD [m].</summary>
        public const double MinimumEcdVerticalDepth = 10.0;

        /// <summary>
        /// Default vapour pressure of the liquid [Pa]: water at 20 °C. A pressure floor more than a property:
        /// once the pressure reaches it, a column separates (for example when the mud in the string free-falls
        /// after the pumps stop) instead of the pressure turning negative.
        /// </summary>
        public const double DefaultVapourPressure = 2.3e3;

        /// <summary>
        /// Equivalent circulating density (p − p_atm)/(g·TVD) [kg/m³], or NaN above
        /// <paramref name="minimumVerticalDepth"/>.
        /// </summary>
        /// <param name="absolutePressure">Absolute pressure [Pa].</param>
        /// <param name="verticalDepth">TVD below the datum [m].</param>
        /// <param name="minimumVerticalDepth">Shallowest TVD at which ECD is reported [m].</param>
        public static double EquivalentCirculatingDensity(double absolutePressure, double verticalDepth, double minimumVerticalDepth = MinimumEcdVerticalDepth)
        {
            // Not reported near the datum, where a small TVD would magnify any pressure offset; a non-positive TVD
            // is rejected even when a caller lowers the minimum, and the negated tests also reject a NaN depth
            if (!(verticalDepth >= minimumVerticalDepth) || !(verticalDepth > 0.0))
                return double.NaN;
            // Gauge pressure over g·TVD: the density of a static column that would give this pressure
            return (absolutePressure - AtmosphericPressure) / (Constants.GravitationalAcceleration * verticalDepth);
        }

        /// <summary>
        /// Mass rate [kg/s] of a volumetric flow rate [m³/s] given at pump-suction conditions: atmospheric
        /// pressure and <paramref name="suctionTemperature"/> [K].
        /// </summary>
        public static double MassRateFromSuctionFlowRate(double volumetricFlowRate, ILiquidPvtModel pvt, double suctionTemperature)
        {
            ArgumentNullException.ThrowIfNull(pvt);
            // ṁ = ρ(p_atm, T_suction)·Q: the volumetric rate is that of the mud at the pump suction
            return pvt.Density(AtmosphericPressure, suctionTemperature) * volumetricFlowRate;
        }
    }
}
