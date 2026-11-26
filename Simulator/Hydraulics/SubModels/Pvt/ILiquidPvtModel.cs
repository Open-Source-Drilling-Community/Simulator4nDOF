namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt
{
    /// <summary>Density of a liquid and its partial derivatives at one pressure and temperature.</summary>
    /// <param name="Density">ρ [kg/m³].</param>
    /// <param name="DensityPressureDerivative">(∂ρ/∂p)_T [kg/(m³·Pa)] = 1/c² for the isothermal sound speed c.</param>
    /// <param name="DensityTemperatureDerivative">(∂ρ/∂T)_p [kg/(m³·K)].</param>
    public readonly record struct LiquidPvtState(double Density, double DensityPressureDerivative, double DensityTemperatureDerivative);

    /// <summary>
    /// Pressure and temperature range in which a PVT law is calibrated. Pressures are absolute [Pa],
    /// temperatures in kelvin [K].
    /// </summary>
    public readonly record struct PvtValidityRange(double MinimumPressure, double MaximumPressure, double MinimumTemperature, double MaximumTemperature)
    {
        /// <summary>True when (p, T) lies inside the range, bounds included.</summary>
        public bool Contains(double pressure, double temperature) =>
            pressure >= MinimumPressure && pressure <= MaximumPressure &&
            temperature >= MinimumTemperature && temperature <= MaximumTemperature;
    }

    /// <summary>
    /// Equation of state of a liquid, ρ = ρ(p, T) (eq. 16 of Cayeux, OMAE2026-176602, for the polynomial
    /// law). A local law: it allocates nothing, does no I/O and is thread-safe.
    /// </summary>
    /// <remarks>
    /// Contract (SimulatorTest/Hydraulics/Contracts): the derivatives agree with finite differences of
    /// <see cref="Density"/>, and ∂ρ/∂p &gt; 0 over <see cref="ValidityRange"/>. Outside that range an
    /// implementation still returns finite values with ∂ρ/∂p &gt; 0.
    /// </remarks>
    public interface ILiquidPvtModel
    {
        /// <summary>Range in which the law is calibrated.</summary>
        PvtValidityRange ValidityRange { get; }

        /// <summary>Density [kg/m³] at an absolute pressure [Pa] and a temperature [K].</summary>
        double Density(double pressure, double temperature);

        /// <summary>Density and its partial derivatives at an absolute pressure [Pa] and a temperature [K].</summary>
        LiquidPvtState Evaluate(double pressure, double temperature);
    }
}
