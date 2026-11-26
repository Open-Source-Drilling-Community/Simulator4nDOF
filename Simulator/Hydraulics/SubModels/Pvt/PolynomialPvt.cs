namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt
{
    /// <summary>
    /// Coefficients of the six-coefficient density polynomial (eq. 16 of Cayeux, OMAE2026-176602):
    /// ρ = A + B·T + (C + D·T)·p + (E + F·T)·p², with p absolute [Pa] and T in kelvin [K].
    /// </summary>
    /// <remarks>
    /// The coefficients are in kelvin. The default set gives (∂ρ/∂p)_T = C + D·T &gt; 0 at surface
    /// pressure only for T above about 247 K; read as degrees Celsius, 20 °C would give a negative
    /// compressibility.
    /// </remarks>
    public readonly record struct PolynomialPvtCoefficients(double A, double B, double C, double D, double E, double F)
    {
        /// <summary>
        /// Default drilling fluid, calibrated on Fig. 1.b of Cayeux, E., "Automatic Measurement of the
        /// Dependence on Pressure and Temperature of the Mass Density of Drilling Fluids",
        /// SPE/IADC 204084-MS, 2021.
        /// </summary>
        public static PolynomialPvtCoefficients Default { get; } = new(
            1981.9832345443956,
            -0.8671702042673033,
            -1.8110549001629749e-6,
            7.341326730109053e-9,
            2.3352470230170143e-14,
            -6.361566331825902e-17);
    }

    /// <summary>
    /// Polynomial liquid PVT law, eq. (16): ρ = A + B·T + (C + D·T)·p + (E + F·T)·p².
    /// </summary>
    /// <remarks>
    /// <para>
    /// The polynomial is a regression. Outside its calibration range, (∂ρ/∂p)_T = C + D·T + 2·(E + F·T)·p
    /// can fall to zero or below, which would mean an infinite or imaginary sound speed. The law is
    /// therefore guarded: wherever the polynomial gives (∂ρ/∂p)_T below 1/c_max², the density continues
    /// linearly in p with slope 1/c_max² from the pressure p*(T) at which the polynomial reaches that slope.
    /// The guarded law is continuous with continuous first derivatives, and its derivatives are exact:
    /// in the guarded region ∂ρ/∂T = B + D·p* + F·p*², because the terms in dp*/dT cancel.
    /// </para>
    /// <para>
    /// Where the guard is not active, the density and its derivatives are evaluated with exactly the
    /// arithmetic of the former <c>SimulatorFlow</c> code, so that its results are unchanged.
    /// </para>
    /// </remarks>
    public sealed class PolynomialPvt : ILiquidPvtModel
    {
        /// <summary>Default maximum sound speed of the guard [m/s]. Drilling fluids lie well below it.</summary>
        public const double DefaultMaximumSoundSpeed = 3000.0;

        /// <summary>
        /// Nominal range used when the calibration range of the fit is not known: 0 to 1500 bar,
        /// 263.15 to 473.15 K (−10 to 200 °C). The guard keeps the law usable outside it.
        /// </summary>
        public static readonly PvtValidityRange DefaultValidityRange = new(0.0, 1.5e8, 263.15, 473.15);

        /// <summary>Bound on the guard pressure p*, so that absurd coefficients cannot overflow [Pa].</summary>
        private const double GuardPressureLimit = 1.0e10;

        private readonly double a, b, c, d, e, f;

        /// <param name="coefficients">Coefficients of eq. (16), temperature in kelvin.</param>
        /// <param name="validityRange">Calibration range; <see cref="DefaultValidityRange"/> when null.</param>
        /// <param name="maximumSoundSpeed">c_max of the guard [m/s]: (∂ρ/∂p)_T never drops below 1/c_max².</param>
        public PolynomialPvt(PolynomialPvtCoefficients coefficients, PvtValidityRange? validityRange = null, double maximumSoundSpeed = DefaultMaximumSoundSpeed)
        {
            if (!(maximumSoundSpeed > 0.0) || double.IsInfinity(maximumSoundSpeed))
                throw new ArgumentOutOfRangeException(nameof(maximumSoundSpeed), "The maximum sound speed must be positive and finite.");
            Coefficients = coefficients;
            (a, b, c, d, e, f) = coefficients;
            ValidityRange = validityRange ?? DefaultValidityRange;
            MinimumDensityPressureDerivative = 1.0 / (maximumSoundSpeed * maximumSoundSpeed);
        }

        /// <summary>Coefficients of eq. (16).</summary>
        public PolynomialPvtCoefficients Coefficients { get; }

        /// <inheritdoc/>
        public PvtValidityRange ValidityRange { get; }

        /// <summary>Lower bound 1/c_max² of (∂ρ/∂p)_T [kg/(m³·Pa)].</summary>
        public double MinimumDensityPressureDerivative { get; }

        /// <inheritdoc/>
        public double Density(double pressure, double temperature)
        {
            if (PolynomialDensityPressureDerivative(pressure, temperature) >= MinimumDensityPressureDerivative)
                return PolynomialDensity(pressure, temperature);
            double guardPressure = GuardPressure(temperature);
            return PolynomialDensity(guardPressure, temperature) + MinimumDensityPressureDerivative * (pressure - guardPressure);
        }

        /// <inheritdoc/>
        public LiquidPvtState Evaluate(double pressure, double temperature)
        {
            double densityPressureDerivative = PolynomialDensityPressureDerivative(pressure, temperature);
            if (densityPressureDerivative >= MinimumDensityPressureDerivative)
            {
                return new LiquidPvtState(
                    PolynomialDensity(pressure, temperature),
                    densityPressureDerivative,
                    PolynomialDensityTemperatureDerivative(pressure));
            }
            double guardPressure = GuardPressure(temperature);
            return new LiquidPvtState(
                PolynomialDensity(guardPressure, temperature) + MinimumDensityPressureDerivative * (pressure - guardPressure),
                MinimumDensityPressureDerivative,
                PolynomialDensityTemperatureDerivative(guardPressure));
        }

        /// <summary>True when the guard replaces the polynomial at (p, T).</summary>
        public bool IsGuarded(double pressure, double temperature) =>
            !(PolynomialDensityPressureDerivative(pressure, temperature) >= MinimumDensityPressureDerivative);

        /// <summary>
        /// Temperature [K] at which the unguarded polynomial gives <paramref name="density"/> at
        /// <paramref name="pressure"/>: T = (ρ − E·p² − C·p − A)/(F·p² + D·p + B).
        /// </summary>
        public double TemperatureAtDensity(double density, double pressure) =>
            (density - e * pressure * pressure - c * pressure - a) / (f * pressure * pressure + d * pressure + b);

        // The three expressions below keep the operand order of the former SimulatorFlow code.
        private double PolynomialDensity(double p, double t) =>
            a + b * t + (c + d * t) * p + (e + f * t) * p * p;

        private double PolynomialDensityPressureDerivative(double p, double t) =>
            2 * p * (f * t + e) + d * t + c;

        private double PolynomialDensityTemperatureDerivative(double p) =>
            f * p * p + d * p + b;

        /// <summary>
        /// Pressure p*(T) at which the polynomial's (∂ρ/∂p)_T = (C + D·T) + 2·(E + F·T)·p equals the floor.
        /// The guarded region lies above p* when E + F·T &lt; 0 and below it when E + F·T &gt; 0.
        /// </summary>
        private double GuardPressure(double t)
        {
            double slope = e + f * t;
            double guardPressure = slope != 0.0
                ? (MinimumDensityPressureDerivative - (c + d * t)) / (2.0 * slope)
                : 0.0;
            return Math.Clamp(guardPressure, -GuardPressureLimit, GuardPressureLimit);
        }
    }
}
