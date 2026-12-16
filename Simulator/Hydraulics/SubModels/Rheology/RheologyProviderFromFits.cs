using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using OSDC.DotnetLibraries.Drilling.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology
{
    /// <summary>One rheological fit, measured at a pressure [Pa] and a temperature [K].</summary>
    /// <param name="Pressure">Absolute pressure of the measurements [Pa].</param>
    /// <param name="Temperature">Temperature of the measurements [K].</param>
    /// <param name="Rheology">The fitted rheology.</param>
    public sealed record RheologyFit(double Pressure, double Temperature, LawRheology Rheology);

    /// <summary>
    /// Rheology from fits measured at several pressures and temperatures (decision D8 of the rheology migration plan).
    /// <para>
    /// The fits are not blended into one law. <see cref="At"/> returns a <see cref="FitInterpolatedRheology"/> that keeps the
    /// fits and the local conditions; <see cref="GeneralizedNewtonianWallFriction"/> then computes the wall stress with each
    /// neighbouring fit at the same velocity and interpolates those stresses: linearly in temperature along each measured
    /// pressure, then linearly in pressure. Outside the measured range the nearest fits' values are held
    /// (<see cref="FitExtrapolation.HoldEndValue"/>), so the friction never decreases with velocity; the
    /// package's default, a capped linear extension, can make it decrease there.
    /// </para>
    /// </summary>
    public sealed class RheologyProviderFromFits : IRheologyProvider
    {
        private readonly RheologyFit[] fits;

        /// <param name="fits">Fits at distinct (pressure, temperature) points; at least one.</param>
        /// <param name="extrapolation">Treatment outside the measured range.</param>
        public RheologyProviderFromFits(IEnumerable<RheologyFit> fits, FitExtrapolation extrapolation = FitExtrapolation.HoldEndValue)
        {
            ArgumentNullException.ThrowIfNull(fits);
            this.fits = fits.ToArray();
            if (this.fits.Length == 0)
                throw new ArgumentException("At least one rheological fit is needed.", nameof(fits));
            if (this.fits.Any(fit => fit == null || fit.Rheology == null))
                throw new ArgumentException("A rheological fit is missing.", nameof(fits));
            Interpolation = new FitConditionInterpolation(this.fits.Select(fit => (fit.Pressure, fit.Temperature)).ToList(), extrapolation);
        }

        /// <summary>The fits, in the order given.</summary>
        public IReadOnlyList<RheologyFit> Fits => fits;

        /// <summary>Interpolation over the fits' conditions.</summary>
        public FitConditionInterpolation Interpolation { get; }

        /// <summary>
        /// The rheology at an absolute pressure [Pa] and a temperature [K]: the fit itself when there is only one, otherwise a
        /// light object that carries the conditions to the friction model.
        /// </summary>
        public IRheologyModel At(double pressure, double temperature) =>
            fits.Length == 1 ? fits[0].Rheology : new FitInterpolatedRheology(this, pressure, temperature);

        /// <summary>
        /// Fits the flow curves of a fluid description, one per measured pressure and temperature, with the
        /// least-squares fits of the package (Newtonian-free level A fits: Bingham, power law, Herschel–Bulkley). The
        /// rheometer's iso-Newtonian shear rates and stresses are used, as the DrillingFluid microservice does.
        /// </summary>
        /// <exception cref="NotImplementedException">Quemada or Robertson–Stiff: their fits are level B, after release 1.0.</exception>
        /// <exception cref="InvalidOperationException">The description has no usable flow curve, or a fit fails.</exception>
        public static RheologyProviderFromFits FromFlowCurve(FlowCurve? flowCurve, HydraulicRheologyModel model)
        {
            Func<double[], double[], RheogramFit?> fitter = model switch
            {
                HydraulicRheologyModel.Bingham => (x, y) => RheogramFitting.FitBingham(x, y),
                HydraulicRheologyModel.PowerLaw => (x, y) => RheogramFitting.FitPowerLaw(x, y),
                HydraulicRheologyModel.HerschelBulkley => (x, y) => RheogramFitting.FitHerschelBulkley(x, y),
                HydraulicRheologyModel.Quemada or HydraulicRheologyModel.RobertsonStiff => throw new NotImplementedException(
                    $"Fitting a {model} law to the flow curves is planned after release 1.0 of OSDC.DotnetLibraries.Drilling.Rheology (level B fits). Select Bingham, PowerLaw or HerschelBulkley, or supply {model} fits."),
                _ => throw new ArgumentOutOfRangeException(nameof(model), model, "Only non-Newtonian models are fitted.")
            };
            List<FlowCurveTable> tables = flowCurve?.TableValues?.Where(table => table != null).ToList() ?? new List<FlowCurveTable>();
            if (tables.Count == 0)
                throw new InvalidOperationException($"The {model} rheology needs rheometer flow curves in DrillingFluidDescription.FlowCurve.TableValues.");
            var result = new List<RheologyFit>();
            foreach (FlowCurveTable table in tables)
            {
                var points = (table.RheometerMeasurements ?? Array.Empty<RheometerMeasurement>())
                    .Where(m => m != null && m.IsoNewtonianShearRate > 0.0 && double.IsFinite(m.IsoNewtonianShearRate) && double.IsFinite(m.IsoNewtonianShearStress))
                    .OrderBy(m => m.IsoNewtonianShearRate)
                    .ToList();
                double? pressure = table.Pressure?.GaussianValue?.Mean;
                double? temperature = table.Temperature?.GaussianValue?.Mean;
                string where = $"flow curve at {pressure?.ToString() ?? "unknown pressure"} Pa and {temperature?.ToString() ?? "unknown temperature"} K";
                if (tables.Count > 1 && (pressure == null || temperature == null))
                    throw new InvalidOperationException($"With several flow curves each needs its pressure and temperature: {where}.");
                RheogramFit? fit;
                try
                {
                    fit = fitter(points.Select(m => m.IsoNewtonianShearRate).ToArray(), points.Select(m => m.IsoNewtonianShearStress).ToArray());
                }
                catch (ArgumentException exception)
                {
                    throw new InvalidOperationException($"The {model} fit of the {where} failed: {exception.Message}", exception);
                }
                if (fit == null)
                    throw new InvalidOperationException($"The {model} fit of the {where} found no solution.");
                result.Add(new RheologyFit(pressure ?? 0.0, temperature ?? 0.0, LawRheology.From(fit.Law)));
            }
            return new RheologyProviderFromFits(result);
        }

        /// <summary>
        /// Uses the fits of the DrillingFluid microservice (<c>CompletedDrillingFluid.RheologicalModelProperties</c>), keeping
        /// those of the given model. The microservice's names are mapped by the package (<see cref="RheologicalFitParameters"/>).
        /// </summary>
        /// <exception cref="InvalidOperationException">No fit of that model, or invalid parameters (for example τ_y &lt; 0).</exception>
        public static RheologyProviderFromFits FromDrillingFluidFits(IEnumerable<GenericRheologicalModel>? models, HydraulicRheologyModel model)
        {
            var result = new List<RheologyFit>();
            foreach (GenericRheologicalModel generic in models ?? Enumerable.Empty<GenericRheologicalModel>())
            {
                if (generic == null || (int)generic.RheologicalModelUsed != (int)model)
                    continue;
                var parameters = new RheologicalFitParameters
                {
                    Model = (RheologicalModelKind)(int)generic.RheologicalModelUsed,
                    Pressure = generic.Pressure,
                    Temperature = generic.Temperature,
                    PowerLawViscosityInfty = generic.PowerLawViscosityInfty,
                    PowerLawConsistencyIndex = generic.PowerLawConsistencyIndex,
                    BinghamViscosityInfty = generic.BinghamViscosityInfty,
                    BinghamYieldStress = generic.BinghamYieldStress,
                    HerschelBulkleyViscosityInfty = generic.HerschelBulkleyViscosityInfty,
                    HerschelBulkleyYieldStress = generic.HerschelBulkleyYieldStress,
                    HerschelBulkleyConsistencyIndex = generic.HerschelBulkleyConsistencyIndex,
                    QuemadaViscosityInfty = generic.QuemadaViscosityInfty,
                    QuemadaCharacteristicShearRate = generic.QuemadaCharacteristicShearRate,
                    QuemadaConsistencyIndex = generic.QuemadaConsistencyIndex,
                    QuemadaXi = generic.QuemadaXi,
                    RobertsonStiffYieldStress = generic.RobertsonStiffYieldStress,
                    RobertsonStiffCharacteristicShearRate = generic.RobertsonStiffCharacteristicShearRate,
                    RobertsonStiffConsistencyIndex = generic.RobertsonStiffConsistencyIndex,
                };
                try
                {
                    result.Add(new RheologyFit(generic.Pressure, generic.Temperature, LawRheology.From(parameters.ToLaw())));
                }
                catch (ArgumentException exception)
                {
                    throw new InvalidOperationException(exception.Message, exception);
                }
            }
            if (result.Count == 0)
                throw new InvalidOperationException($"The drilling fluid has no {model} fit.");
            return new RheologyProviderFromFits(result);
        }
    }

    /// <summary>
    /// The rheology at one pressure and temperature, between fits. <see cref="GeneralizedNewtonianWallFriction"/> interpolates
    /// the friction of the fits; the members of <see cref="IRheologyModel"/> interpolate the shear stress at the same shear
    /// rate, for other uses.
    /// </summary>
    public sealed class FitInterpolatedRheology : IRheologyModel
    {
        internal FitInterpolatedRheology(RheologyProviderFromFits provider, double pressure, double temperature)
        {
            Provider = provider;
            Pressure = pressure;
            Temperature = temperature;
        }

        /// <summary>The fits.</summary>
        public RheologyProviderFromFits Provider { get; }

        /// <summary>Absolute pressure [Pa].</summary>
        public double Pressure { get; }

        /// <summary>Temperature [K].</summary>
        public double Temperature { get; }

        /// <summary>A quantity computed with each neighbouring fit, interpolated at this pressure and temperature.</summary>
        public double Interpolate<TState>(TState state, Func<TState, LawRheology, double> valueOfFit) =>
            Provider.Interpolation.Interpolate((state, valueOfFit, Provider.Fits),
                static (s, fit) => s.valueOfFit(s.state, s.Fits[fit].Rheology), Pressure, Temperature);

        /// <inheritdoc/>
        public double YieldStress => Interpolate(0, static (_, rheology) => rheology.YieldStress);

        /// <inheritdoc/>
        public double ShearStress(double shearRate) => Interpolate(shearRate, static (rate, rheology) => rheology.ShearStress(rate));

        /// <inheritdoc/>
        public double ApparentViscosity(double shearRate) => Interpolate(shearRate, static (rate, rheology) => rheology.ApparentViscosity(rate));
    }
}
