namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>Same temperature everywhere and at all times. Neutral implementation.</summary>
    public sealed class UniformTemperature : IThermalModel
    {
        /// <param name="temperature">Temperature [K].</param>
        public UniformTemperature(double temperature)
        {
            if (!(temperature > 0.0) || double.IsInfinity(temperature))
                throw new ArgumentOutOfRangeException(nameof(temperature), "The temperature must be a positive absolute temperature in kelvin.");
            Temperature = temperature;
        }

        /// <summary>Temperature [K].</summary>
        public double Temperature { get; }

        /// <inheritdoc/>
        public ThermalState Evaluate(in ThermalContext context) => new(Temperature, 0.0, 0.0);
    }
}
