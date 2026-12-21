using NORCE.Drilling.Simulator4nDOF.ModelShared;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>
    /// Thermal properties of a liquid (stage 12 of the integration plan): the specific heat capacity c_p and the thermal
    /// conductivity k, each linear in the temperature, c_p = c₀ + c₁·T and k = k₀ + k₁·T, the form of the
    /// <see cref="SpecificHeatCapacity"/> and <see cref="ThermalConductivity"/> records of a drilling-fluid description.
    /// </summary>
    public sealed class FluidThermalProperties
    {
        /// <summary>c_p of a water-based mud of about 1.7 s.g. when the fluid description gives none [J/(kg·K)].</summary>
        public const double DefaultSpecificHeatCapacity = 2000.0;

        /// <summary>k of a water-based mud when the fluid description gives none [W/(m·K)].</summary>
        public const double DefaultThermalConductivity = 0.8;

        /// <summary>Thermal properties without a temperature dependence.</summary>
        /// <param name="specificHeatCapacity">c_p [J/(kg·K)].</param>
        /// <param name="thermalConductivity">k [W/(m·K)].</param>
        public FluidThermalProperties(double specificHeatCapacity, double thermalConductivity)
            : this(specificHeatCapacity, 0.0, thermalConductivity, 0.0)
        {
        }

        /// <summary>Thermal properties linear in the temperature.</summary>
        /// <param name="heatCapacityAtZeroKelvin">c₀ [J/(kg·K)].</param>
        /// <param name="heatCapacitySlope">c₁ [J/(kg·K²)].</param>
        /// <param name="conductivityAtZeroKelvin">k₀ [W/(m·K)].</param>
        /// <param name="conductivitySlope">k₁ [W/(m·K²)].</param>
        public FluidThermalProperties(double heatCapacityAtZeroKelvin, double heatCapacitySlope, double conductivityAtZeroKelvin, double conductivitySlope)
        {
            if (!double.IsFinite(heatCapacityAtZeroKelvin) || !double.IsFinite(heatCapacitySlope) || !double.IsFinite(conductivityAtZeroKelvin) || !double.IsFinite(conductivitySlope))
                throw new ArgumentException("The thermal properties must be finite.");
            HeatCapacityAtZeroKelvin = heatCapacityAtZeroKelvin;
            HeatCapacitySlope = heatCapacitySlope;
            ConductivityAtZeroKelvin = conductivityAtZeroKelvin;
            ConductivitySlope = conductivitySlope;
            // Both laws must give positive values over the temperatures of a well
            foreach (double t in new[] { 250.0, 600.0 })
            {
                if (!(SpecificHeatCapacity(t) > 0.0) || !(ThermalConductivity(t) > 0.0))
                    throw new ArgumentException($"The thermal properties are not positive at {t} K.");
            }
        }

        /// <summary>The properties of a water-based mud, without temperature dependence.</summary>
        public static FluidThermalProperties Default { get; } = new(DefaultSpecificHeatCapacity, DefaultThermalConductivity);

        /// <summary>c₀ [J/(kg·K)].</summary>
        public double HeatCapacityAtZeroKelvin { get; }

        /// <summary>c₁ [J/(kg·K²)].</summary>
        public double HeatCapacitySlope { get; }

        /// <summary>k₀ [W/(m·K)].</summary>
        public double ConductivityAtZeroKelvin { get; }

        /// <summary>k₁ [W/(m·K²)].</summary>
        public double ConductivitySlope { get; }

        /// <summary>c_p at a temperature [J/(kg·K)].</summary>
        public double SpecificHeatCapacity(double temperature) => HeatCapacityAtZeroKelvin + HeatCapacitySlope * temperature;

        /// <summary>k at a temperature [W/(m·K)].</summary>
        public double ThermalConductivity(double temperature) => ConductivityAtZeroKelvin + ConductivitySlope * temperature;

        /// <summary>
        /// The properties of a drilling-fluid description: its specific heat capacity and thermal conductivity, each from the
        /// mean of its value at 0 K and of its slope (a missing slope is 0). A property that is missing, or that is not
        /// positive at 250 and 600 K, takes the default of a water-based mud.
        /// </summary>
        public static FluidThermalProperties FromDescription(DrillingFluidDescription? description)
        {
            static double? Mean(GaussianDrillingProperty? property) =>
                property?.GaussianValue?.Mean is double mean && double.IsFinite(mean) ? mean : null;
            static bool Positive(double a, double b) => a + b * 250.0 > 0.0 && a + b * 600.0 > 0.0;

            double c0 = DefaultSpecificHeatCapacity, c1 = 0.0;
            if (Mean(description?.SpecificHeatCapacity?.HeatCapacityAtZeroKelvin) is double heat)
            {
                double slope = Mean(description!.SpecificHeatCapacity.Slope) ?? 0.0;
                if (Positive(heat, slope))
                    (c0, c1) = (heat, slope);
            }
            double k0 = DefaultThermalConductivity, k1 = 0.0;
            if (Mean(description?.ThermalConductivity?.ThermalConductivityAtZeroKelvin) is double conductivity)
            {
                double slope = Mean(description!.ThermalConductivity.Slope) ?? 0.0;
                if (Positive(conductivity, slope))
                    (k0, k1) = (conductivity, slope);
            }
            return new FluidThermalProperties(c0, c1, k0, k1);
        }
    }
}
