namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt
{
    /// <summary>
    /// Liquid with a constant sound speed and no thermal expansion: ρ = ρ₀ + (p − p₀)/c².
    /// The simplest PVT law of the transient model, used to validate the solver.
    /// </summary>
    public sealed class ConstantCompressibilityPvt : ILiquidPvtModel
    {
        /// <summary>Default validity range: 0 to 2000 bar, 200 to 800 K.</summary>
        public static readonly PvtValidityRange DefaultValidityRange = new(0.0, 2.0e8, 200.0, 800.0);

        private readonly double inverseSquaredSoundSpeed;

        /// <param name="referenceDensity">ρ₀ [kg/m³] at <paramref name="referencePressure"/>.</param>
        /// <param name="referencePressure">p₀, absolute [Pa].</param>
        /// <param name="soundSpeed">c [m/s].</param>
        /// <param name="validityRange">Range of use; <see cref="DefaultValidityRange"/> when null.</param>
        public ConstantCompressibilityPvt(double referenceDensity, double referencePressure, double soundSpeed, PvtValidityRange? validityRange = null)
        {
            if (!(referenceDensity > 0.0) || double.IsInfinity(referenceDensity))
                throw new ArgumentOutOfRangeException(nameof(referenceDensity), "The reference density must be positive and finite.");
            if (!(soundSpeed > 0.0) || double.IsInfinity(soundSpeed))
                throw new ArgumentOutOfRangeException(nameof(soundSpeed), "The sound speed must be positive and finite.");
            ReferenceDensity = referenceDensity;
            ReferencePressure = referencePressure;
            SoundSpeed = soundSpeed;
            inverseSquaredSoundSpeed = 1.0 / (soundSpeed * soundSpeed);
            ValidityRange = validityRange ?? DefaultValidityRange;
            if (!(Density(ValidityRange.MinimumPressure, ValidityRange.MinimumTemperature) > 0.0))
                throw new ArgumentException("The density must stay positive over the validity range.", nameof(validityRange));
        }

        /// <summary>ρ₀ [kg/m³].</summary>
        public double ReferenceDensity { get; }

        /// <summary>p₀ [Pa].</summary>
        public double ReferencePressure { get; }

        /// <summary>c [m/s].</summary>
        public double SoundSpeed { get; }

        /// <inheritdoc/>
        public PvtValidityRange ValidityRange { get; }

        /// <inheritdoc/>
        public double Density(double pressure, double temperature) =>
            ReferenceDensity + (pressure - ReferencePressure) * inverseSquaredSoundSpeed;

        /// <inheritdoc/>
        public LiquidPvtState Evaluate(double pressure, double temperature) =>
            new(Density(pressure, temperature), inverseSquaredSoundSpeed, 0.0);
    }
}
