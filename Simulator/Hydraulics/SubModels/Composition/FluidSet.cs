using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition
{
    /// <summary>A liquid that the well can hold (stage 11 of the integration plan): its equation of state and its rheology.</summary>
    /// <param name="Name">Name used in messages and outputs.</param>
    /// <param name="Pvt">Equation of state ρ(p, T).</param>
    /// <param name="Rheology">Rheology at the local pressure and temperature.</param>
    /// <param name="ThermalProperties">
    /// c_p and k of the fluid for the transient temperature of stage 12; null takes those of the drilling fluid
    /// (<see cref="HeatTransferSettings.Fluid"/>).
    /// </param>
    public sealed record HydraulicFluid(string Name, ILiquidPvtModel Pvt, IRheologyProvider Rheology, FluidThermalProperties? ThermalProperties = null);

    /// <summary>
    /// The liquids of a simulation and the laws of their mixtures (stage 11 of the integration plan). Fluid 0 is the
    /// drilling fluid the well holds at the start. A composition is the vector of the mass fractions w_k of the fluids,
    /// Σ w_k = 1: mass fractions are carried with the flow unchanged, whereas volume fractions shift when the fluids
    /// compress differently.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Mixture density.</b> The liquids mix without volume change (ideal mixing), so the specific volumes add:
    /// 1/ρ = Σ w_k/ρ_k(p, T). This is eq. (18) of Cayeux, OMAE2026-176602, ρ = Σ α_k·ρ_k, written with the mass
    /// fractions, since α_k = w_k·ρ/ρ_k. Its derivatives, ∂ρ/∂p = ρ²·Σ w_k·(∂ρ_k/∂p)/ρ_k² and the same in T, give through
    /// c = (∂ρ/∂p)^−½ Wood's sound speed of the mixture, 1/(ρc²) = Σ α_k/(ρ_k c_k²).
    /// </para>
    /// <para>
    /// <b>Pure compositions.</b> A composition whose largest fraction is within <see cref="PurityTolerance"/> of 1 is
    /// that fluid alone: its own laws are evaluated, with exactly their arithmetic, so that a run in which only fluid 0
    /// flows gives the results of a single-fluid run bit for bit.
    /// </para>
    /// </remarks>
    public sealed class FluidSet
    {
        /// <summary>A composition whose largest mass fraction is at least 1 minus this is a pure fluid.</summary>
        public const double PurityTolerance = 1e-9;

        private readonly HydraulicFluid[] fluids;
        private readonly ILiquidPvtModel[] pvt;
        private readonly IRheologyProvider[] rheology;

        /// <param name="fluids">The fluids, fluid 0 first; at least one.</param>
        public FluidSet(IReadOnlyList<HydraulicFluid> fluids)
        {
            ArgumentNullException.ThrowIfNull(fluids);
            if (fluids.Count == 0)
                throw new ArgumentException("At least one fluid is needed.", nameof(fluids));
            this.fluids = fluids.ToArray();
            for (int k = 0; k < this.fluids.Length; k++)
            {
                HydraulicFluid fluid = this.fluids[k] ?? throw new ArgumentException($"Fluid {k} is missing.", nameof(fluids));
                if (fluid.Pvt == null || fluid.Rheology == null)
                    throw new ArgumentException($"Fluid {k} ('{fluid.Name}') needs a PVT law and a rheology.", nameof(fluids));
            }
            pvt = this.fluids.Select(fluid => fluid.Pvt).ToArray();
            rheology = this.fluids.Select(fluid => fluid.Rheology).ToArray();
        }

        /// <summary>Number of fluids K.</summary>
        public int Count => fluids.Length;

        /// <summary>The fluids, fluid 0 first.</summary>
        public IReadOnlyList<HydraulicFluid> Fluids => fluids;

        /// <summary>Equation of state of fluid <paramref name="fluid"/>.</summary>
        public ILiquidPvtModel Pvt(int fluid) => pvt[fluid];

        /// <summary>Rheology of fluid <paramref name="fluid"/>.</summary>
        public IRheologyProvider Rheology(int fluid) => rheology[fluid];

        /// <summary>
        /// Specific heat capacity of a mixture, Σ w_k·c_p,k(T) [J/(kg·K)] (stage 12): mass fractions weight specific
        /// quantities. A fluid without thermal properties of its own takes <paramref name="fallback"/>.
        /// </summary>
        public double SpecificHeatCapacity(double temperature, ReadOnlySpan<double> composition, FluidThermalProperties fallback)
        {
            int pure = PureFluid(composition);
            if (pure >= 0)
                return (fluids[pure].ThermalProperties ?? fallback).SpecificHeatCapacity(temperature);
            double sum = 0.0;
            for (int k = 0; k < composition.Length; k++)
            {
                if (composition[k] > 0.0)
                    sum += composition[k] * (fluids[k].ThermalProperties ?? fallback).SpecificHeatCapacity(temperature);
            }
            return sum;
        }

        /// <summary>
        /// Thermal conductivity of a mixture [W/(m·K)] (stage 12), the mean of those of the fluids weighted by their volume
        /// fractions at (p, T). A fluid without thermal properties of its own takes <paramref name="fallback"/>.
        /// </summary>
        public double ThermalConductivity(double pressure, double temperature, ReadOnlySpan<double> composition, FluidThermalProperties fallback)
        {
            int pure = PureFluid(composition);
            if (pure >= 0)
                return (fluids[pure].ThermalProperties ?? fallback).ThermalConductivity(temperature);
            double sum = 0.0, volume = 0.0;
            for (int k = 0; k < composition.Length; k++)
            {
                if (!(composition[k] > 0.0))
                    continue;
                double share = composition[k] / pvt[k].Density(pressure, temperature);
                sum += share * (fluids[k].ThermalProperties ?? fallback).ThermalConductivity(temperature);
                volume += share;
            }
            return sum / volume;
        }

        /// <summary>The composition of fluid <paramref name="fluid"/> alone: 1 for it, 0 for the others.</summary>
        public double[] Pure(int fluid)
        {
            if (fluid < 0 || fluid >= Count)
                throw new ArgumentOutOfRangeException(nameof(fluid), $"There are {Count} fluids.");
            var composition = new double[Count];
            composition[fluid] = 1.0;
            return composition;
        }

        /// <summary>The fluid a composition is made of when it is pure (largest fraction within <see cref="PurityTolerance"/> of 1), otherwise −1.</summary>
        public static int PureFluid(ReadOnlySpan<double> composition)
        {
            for (int k = 0; k < composition.Length; k++)
            {
                if (composition[k] >= 1.0 - PurityTolerance)
                    return k;
            }
            return -1;
        }

        /// <summary>True when two compositions differ by no more than <see cref="PurityTolerance"/> in any fraction.</summary>
        public static bool Same(ReadOnlySpan<double> a, ReadOnlySpan<double> b)
        {
            for (int k = 0; k < a.Length; k++)
            {
                if (Math.Abs(a[k] - b[k]) > PurityTolerance)
                    return false;
            }
            return true;
        }

        /// <summary>Density of a mixture [kg/m³], 1/ρ = Σ w_k/ρ_k(p, T).</summary>
        public double Density(double pressure, double temperature, ReadOnlySpan<double> composition)
        {
            int fluid = PureFluid(composition);
            if (fluid >= 0)
                return pvt[fluid].Density(pressure, temperature);
            return 1.0 / SpecificVolume(pressure, temperature, composition);
        }

        /// <summary>Specific volume of a mixture, Σ w_k/ρ_k(p, T) [m³/kg].</summary>
        public double SpecificVolume(double pressure, double temperature, ReadOnlySpan<double> composition)
        {
            int fluid = PureFluid(composition);
            if (fluid >= 0)
                return 1.0 / pvt[fluid].Density(pressure, temperature);
            double volume = 0.0;
            for (int k = 0; k < composition.Length; k++)
            {
                // With the arithmetic of Evaluate, so that both give the same density
                if (composition[k] > 0.0)
                    volume += composition[k] * (1.0 / pvt[k].Density(pressure, temperature));
            }
            return volume;
        }

        /// <summary>Density of a mixture and its derivatives in p and T.</summary>
        public LiquidPvtState Evaluate(double pressure, double temperature, ReadOnlySpan<double> composition)
        {
            int fluid = PureFluid(composition);
            if (fluid >= 0)
                return pvt[fluid].Evaluate(pressure, temperature);
            // 1/ρ = Σ w_k/ρ_k, so ∂(1/ρ)/∂x = −Σ w_k·ρ_k,x/ρ_k² and ∂ρ/∂x = ρ²·Σ w_k·ρ_k,x/ρ_k²
            double volume = 0.0, pressureSum = 0.0, temperatureSum = 0.0;
            for (int k = 0; k < composition.Length; k++)
            {
                double w = composition[k];
                if (!(w > 0.0))
                    continue;
                LiquidPvtState state = pvt[k].Evaluate(pressure, temperature);
                double inverse = 1.0 / state.Density;
                volume += w * inverse;
                pressureSum += w * state.DensityPressureDerivative * inverse * inverse;
                temperatureSum += w * state.DensityTemperatureDerivative * inverse * inverse;
            }
            double density = 1.0 / volume;
            return new LiquidPvtState(density, density * density * pressureSum, density * density * temperatureSum);
        }

        /// <summary>Volume fraction α_k of fluid <paramref name="fluid"/> in a mixture at (p, T): (w_k/ρ_k)/Σ w_j/ρ_j.</summary>
        public double VolumeFraction(double pressure, double temperature, ReadOnlySpan<double> composition, int fluid)
        {
            if (!(composition[fluid] > 0.0))
                return 0.0;
            return composition[fluid] / pvt[fluid].Density(pressure, temperature) / SpecificVolume(pressure, temperature, composition);
        }

        /// <summary>Mass-weighted mean of two compositions, written into <paramref name="into"/>: (m_a·a + m_b·b)/(m_a + m_b).</summary>
        public static void Mix(double massA, ReadOnlySpan<double> a, double massB, ReadOnlySpan<double> b, Span<double> into)
        {
            double total = massA + massB;
            if (!(total > 0.0))
            {
                a.CopyTo(into);
                return;
            }
            for (int k = 0; k < into.Length; k++)
                into[k] = (massA * a[k] + massB * b[k]) / total;
        }
    }

    /// <summary>
    /// The equation of state of a mixture of fixed composition, as an <see cref="ILiquidPvtModel"/>: for the contract tests,
    /// and wherever a law of one fluid is expected.
    /// </summary>
    public sealed class MixturePvt : ILiquidPvtModel
    {
        private readonly FluidSet fluids;
        private readonly double[] composition;

        /// <param name="fluids">The fluids.</param>
        /// <param name="composition">Mass fractions, one per fluid, summing to 1.</param>
        public MixturePvt(FluidSet fluids, IReadOnlyList<double> composition)
        {
            this.fluids = fluids ?? throw new ArgumentNullException(nameof(fluids));
            ArgumentNullException.ThrowIfNull(composition);
            if (composition.Count != fluids.Count)
                throw new ArgumentException($"The composition needs {fluids.Count} mass fractions.", nameof(composition));
            if (composition.Any(w => !(w >= 0.0) || w > 1.0) || Math.Abs(composition.Sum() - 1.0) > 1e-9)
                throw new ArgumentException("The mass fractions must lie in [0, 1] and sum to 1.", nameof(composition));
            this.composition = composition.ToArray();
            // The range in which every fluid present is calibrated
            PvtValidityRange[] ranges = Enumerable.Range(0, fluids.Count).Where(k => this.composition[k] > 0.0).Select(k => fluids.Pvt(k).ValidityRange).ToArray();
            ValidityRange = new PvtValidityRange(ranges.Max(r => r.MinimumPressure), ranges.Min(r => r.MaximumPressure),
                ranges.Max(r => r.MinimumTemperature), ranges.Min(r => r.MaximumTemperature));
        }

        /// <inheritdoc/>
        public PvtValidityRange ValidityRange { get; }

        /// <inheritdoc/>
        public double Density(double pressure, double temperature) => fluids.Density(pressure, temperature, composition);

        /// <inheritdoc/>
        public LiquidPvtState Evaluate(double pressure, double temperature) => fluids.Evaluate(pressure, temperature, composition);
    }
}
