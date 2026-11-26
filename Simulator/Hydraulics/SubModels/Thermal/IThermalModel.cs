namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>Local inputs of a thermal law.</summary>
    public readonly struct ThermalContext
    {
        /// <summary>True vertical depth z, positive downwards, on the datum of the trajectory [m].</summary>
        public double VerticalDepth { get; init; }

        /// <summary>dz/ds of the conduit at this point [–].</summary>
        public double VerticalDepthGradient { get; init; }

        /// <summary>Simulation time [s].</summary>
        public double Time { get; init; }
    }

    /// <summary>Temperature and its derivatives at one point.</summary>
    /// <param name="Temperature">T [K].</param>
    /// <param name="TimeDerivative">∂T/∂t [K/s].</param>
    /// <param name="AbscissaDerivative">∂T/∂s along the conduit [K/m].</param>
    public readonly record struct ThermalState(double Temperature, double TimeDerivative, double AbscissaDerivative);

    /// <summary>
    /// Temperature field seen by the hydraulic model (eq. 66 of Cayeux, OMAE2026-176602, once it is
    /// transient). Kelvin everywhere.
    /// </summary>
    /// <remarks>
    /// Contract: T is a plausible absolute temperature, and the derivatives agree with finite differences
    /// along a straight path and in time.
    /// </remarks>
    public interface IThermalModel
    {
        ThermalState Evaluate(in ThermalContext context);
    }
}
