using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using OSDC.DotnetLibraries.Drilling.Rheology;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology
{
    /// <summary>
    /// The gel strength of the drilling fluid: the <see cref="GelModel"/> of the Rheology package and the temperatures it was
    /// measured at. Used by <c>ConduitBranch.Gel.cs</c>.
    /// </summary>
    /// <param name="Model">Build-up and break-down.</param>
    /// <param name="MinimumTemperature">Lowest temperature of the gel strengths [K]; colder mud takes the strength there.</param>
    /// <param name="MaximumTemperature">Highest temperature of the gel strengths [K]; hotter mud takes the strength there.</param>
    public sealed record GelSettings(GelModel Model, double MinimumTemperature = 0.0, double MaximumTemperature = double.MaxValue)
    {
        /// <summary>
        /// Shear rate up to which the mud counts as resting and its gel builds up [1/s]; above it the gel breaks down. An
        /// assumption, since the gel measurements start at 3 1/s: at this rate it takes 10 s to shear the mud by its own thickness.
        /// </summary>
        public const double RestingShearRate = 0.1;

        /// <summary>
        /// Shear rate of a gel reading, 3 rpm in a rheometer with the standard R1B1 bob [1/s]. The stress of the flowing mud at
        /// this rate is part of the reading.
        /// </summary>
        public const double ReadingShearRate = 5.11;

        /// <summary>Gel strength at a temperature, on top of the yield stress [Pa].</summary>
        public double Strength(GelState state, double temperature) =>
            Model.TemperatureExponent == 0.0 ? Model.Strength(state) : Model.Strength(state, Math.Clamp(temperature, MinimumTemperature, MaximumTemperature));

        /// <summary>
        /// Fits the build-up to the gel strengths of a fluid description. The stress of the flowing mud at 3 rpm is subtracted
        /// from each. With several temperatures the strength follows (T/T_ref)^b between them, with one exponent for all times.
        /// </summary>
        /// <param name="table">Gel strengths, <c>DrillingFluidDescription.GellingProperties.GelPropertiesTable</c>.</param>
        /// <param name="rheology">Rheology of the flowing mud.</param>
        /// <param name="defaultTemperature">Temperature of the entries that give none [K].</param>
        /// <param name="fastFraction">Share of the gel that breaks down fast [-].</param>
        /// <param name="fastBreakTime">Time constant of the fast break-down [s].</param>
        /// <param name="slowBreakTime">Time constant of the slow break-down [s].</param>
        /// <param name="ignoreTemperature">True for one build-up at all temperatures, fitted to all the gel strengths together.</param>
        /// <exception cref="InvalidOperationException">The table does not give a gel strength at two rest times.</exception>
        public static GelSettings FromDescription(IEnumerable<GelData>? table, IRheologyProvider rheology, double defaultTemperature,
            double fastFraction, double fastBreakTime, double slowBreakTime, bool ignoreTemperature = false)
        {
            ArgumentNullException.ThrowIfNull(rheology);
            var readings = (table ?? Enumerable.Empty<GelData>())
                .Select(entry => (Time: entry?.GelDuration?.GaussianValue?.Mean ?? 0.0, Stress: entry?.GelStrength?.GaussianValue?.Mean ?? 0.0,
                    Temperature: entry?.Temperature?.GaussianValue?.Mean ?? defaultTemperature))
                .Where(reading => reading.Time > 0.0 && reading.Stress > 0.0 && reading.Temperature > 0.0
                    && double.IsFinite(reading.Time) && double.IsFinite(reading.Stress) && double.IsFinite(reading.Temperature))
                .ToList();
            if (readings.Select(reading => reading.Time).Distinct().Count() < 2)
                throw new InvalidOperationException("A gelling mud needs gel strengths after at least two different times at rest in DrillingFluidDescription.GellingProperties.GelPropertiesTable.");

            // What the gel adds to the flowing mud, per temperature
            var gels = new List<(double Time, double Strength, double Temperature)>();
            foreach (var group in readings.GroupBy(reading => reading.Temperature))
            {
                double flowing = rheology.At(HydraulicConventions.AtmosphericPressure, group.Key).ShearStress(ReadingShearRate);
                var strongest = group.MaxBy(reading => reading.Stress);
                double largest = strongest.Stress - flowing;
                if (!(largest > 0.0))
                    throw new InvalidOperationException($"The gel strengths at {group.Key:G5} K are at most {strongest.Stress:G3} Pa, not above the {flowing:G3} Pa of the flowing mud at 3 rpm: the mud does not gel.");
                // A first reading at or below the stress of the flowing mud is common. The build-up is at least proportional to the
                // time, so that is the least it can be
                foreach (var reading in group)
                    gels.Add((reading.Time, Math.Max(reading.Stress - flowing, largest * Math.Min(reading.Time / strongest.Time, 1.0)), group.Key));
            }

            // One exponent for all times: the mean over the times with several temperatures, weighted with the spread of ln T
            double exponent = 0.0, weights = 0.0;
            foreach (var group in gels.GroupBy(gel => gel.Time).Where(group => !ignoreTemperature && group.Select(gel => gel.Temperature).Distinct().Count() > 1))
            {
                double[] temperatures = group.Select(gel => gel.Temperature).ToArray();
                double mean = temperatures.Average(Math.Log);
                double weight = temperatures.Sum(t => (Math.Log(t) - mean) * (Math.Log(t) - mean));
                exponent += weight * GelModel.FitTemperatureExponent(temperatures, group.Select(gel => gel.Strength).ToArray());
                weights += weight;
            }
            if (weights > 0.0)
                exponent /= weights;
            double reference = gels[0].Temperature;
            (double slope, double time) = GelModel.FitBuildUp(gels.Select(gel => gel.Time).ToArray(),
                gels.Select(gel => gel.Strength * Math.Pow(gel.Temperature / reference, -exponent)).ToArray());
            return new GelSettings(new GelModel(slope, time, fastFraction, fastBreakTime, slowBreakTime, reference, exponent),
                gels.Min(gel => gel.Temperature), gels.Max(gel => gel.Temperature));
        }
    }
}
