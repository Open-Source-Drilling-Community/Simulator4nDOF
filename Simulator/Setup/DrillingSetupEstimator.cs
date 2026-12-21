using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Setup
{
    /// <summary>
    /// Estimates how to start a drilling run in a well: where the bit and the top of the string are, the pump rate,
    /// rotary speed and rate of penetration, the surface pressures of steady circulation, and a schedule of set
    /// points (circulate, rotate, tag bottom, drill).
    /// </summary>
    /// <remarks>
    /// <para>
    /// The surface pressures are those of the transient hydraulic model itself: it is built for the initial
    /// configuration, in coupling mode Uncoupled, and starts in steady circulation at the pump rate of the first set
    /// point (<see cref="HydraulicModel"/>). A run whose Configuration.PumpPressure is the
    /// <see cref="SurfacePressureEstimate.TopOfStringPressure"/> estimated here therefore starts with the static flow
    /// model and the hydraulic model in agreement at the top of the string, without a pressure step.
    /// </para>
    /// <para>
    /// Simplifications: in coupling mode TwoWay a mud motor is a hydraulic element of the U-tube (stage 9), but the
    /// estimate, in mode Uncoupled, leaves out its pressure drop; and the bit, nozzles and string are taken as the
    /// drill string describes them, with the default total flow area for a bit without nozzle data.
    /// </para>
    /// </remarks>
    public static class DrillingSetupEstimator
    {
        /// <summary>
        /// Height of the top drive below which the top-drive controller starts a connection [m]
        /// (TopdriveController.StateStep).
        /// </summary>
        public const double ConnectionHeight = 1.0;

        /// <summary>Margin above <see cref="ConnectionHeight"/> left at the end of the schedule [m].</summary>
        private const double TravelMargin = 1.0;

        /// <summary>
        /// Exponent of the pump rate in the circulating pressure loss, Δp ∝ Q^n, used to lower the pump rate to the
        /// pressure limit. Turbulent friction and the bit nozzles give n between 1.75 and 2; the lower value lowers the
        /// rate a little more than needed, so that one or two corrections reach the limit.
        /// </summary>
        private const double FlowExponent = 1.75;

        /// <summary>Annular velocity below which the note warns that the hole may not be cleaned [m/s].</summary>
        private const double LowAnnularVelocity = 0.5;

        /// <summary>
        /// Length of a drill string [m]: every part of every section that is in the string (Count &gt; 0), each
        /// section repeated Count times, the bit included.
        /// </summary>
        public static double DrillStringLength(DrillString drillString)
        {
            ArgumentNullException.ThrowIfNull(drillString);
            return (drillString.DrillStringSectionList ?? Enumerable.Empty<DrillStringSection>())
                .Where(section => section.Count > 0)
                .Sum(section => section.Count * (section.SectionComponentList ?? Enumerable.Empty<DrillStringComponent>())
                    .SelectMany(component => component.PartList ?? Enumerable.Empty<DrillStringComponentPart>())
                    .Sum(part => part.TotalLength));
        }

        /// <summary>Deepest measured depth of the stations of a survey run, or else of a trajectory [m]; null without stations.</summary>
        public static double? DeepestMeasuredDepth(Trajectory? trajectory, SurveyRun? surveyRun)
        {
            IEnumerable<SurveyStation>? stations = surveyRun?.SurveyStationList ?? trajectory?.SurveyStationList;
            double? deepest = null;
            foreach (SurveyStation station in stations ?? Enumerable.Empty<SurveyStation>())
            {
                double? depth = station.Abscissa ?? station.MD;
                if (depth is double d && double.IsFinite(d) && (deepest == null || d > deepest))
                    deepest = d;
            }
            return deepest;
        }

        /// <summary>
        /// Surface pressures of steady circulation for a configuration as it is: its string, bit and hole depths,
        /// its pump rate (Configuration.FlowRate) and back pressure (Configuration.SurfaceBackPressure).
        /// </summary>
        /// <remarks>
        /// The configuration is not changed. A wellhead pressure that is not positive is taken as atmospheric, as
        /// the hydraulic model does.
        /// </remarks>
        public static SurfacePressureEstimate EstimateSurfacePressures(Configuration configuration)
        {
            ArgumentNullException.ThrowIfNull(configuration);
            Configuration steady = SteadyCopy(configuration);
            var parameters = new SimulationParameters(steady);
            return SteadyCirculation(steady, parameters);
        }

        /// <summary>
        /// Initial values, surface pressures and set points of a drilling run, for the well, string, fluid and
        /// options of <paramref name="configuration"/>; see <see cref="DrillingSetupOptions"/> for what is estimated.
        /// </summary>
        /// <remarks>
        /// Only the geometry of the configuration matters here (string, trajectory or survey run, casing and open hole,
        /// fluid and hydraulic options): its depths, rates and pressures are replaced by the estimates, in a copy. The
        /// configuration itself is not changed.
        /// </remarks>
        /// <exception cref="InvalidOperationException">
        /// The well has no stations, the hole is too shallow for the string to hang in it, or the string is too short to
        /// reach the bit depth from the top-of-string position.
        /// </exception>
        public static DrillingSetup Estimate(Configuration configuration, DrillingSetupOptions? options = null)
        {
            ArgumentNullException.ThrowIfNull(configuration);
            options ??= new DrillingSetupOptions();
            if (!(options.OffBottomDistance >= 0.0) || !(options.TagVelocity > 0.0) || !(options.MaximumStandpipePressure > 0.0))
                throw new ArgumentException("The off-bottom distance must be non-negative, the tag velocity and the pressure limit positive.", nameof(options));
            if (!(options.CirculationDuration >= 0.0) || !(options.RotationDuration >= 0.0) || !(options.DrillingDuration >= 0.0))
                throw new ArgumentException("The durations of the set points must be non-negative.", nameof(options));
            double bitDiameter = 2.0 * configuration.BitRadius;
            if (!(bitDiameter > 0.0))
                throw new InvalidOperationException("The bit diameter is not known: the drill string has no bit with an outer diameter.");
            var notes = new List<string>();

            // Where the bit and the top of the string are: the bit just off the bottom, the top of the string high
            // enough for the top drive to travel down the whole schedule without starting a connection
            double holeDepth = options.HoleDepth
                ?? DeepestMeasuredDepth(configuration.Trajectory, configuration.SurveyRun)
                ?? throw new InvalidOperationException("The trajectory has no survey stations, so the depth of the hole is not known.");
            double bitDepth = holeDepth - options.OffBottomDistance;
            double rotarySpeed = options.SurfaceRotarySpeed ?? DrillingPractice.SurfaceRotarySpeed(bitDiameter);
            double rateOfPenetration = options.RateOfPenetration ?? DrillingPractice.RateOfPenetration(bitDiameter);
            double tagDuration = options.OffBottomDistance / options.TagVelocity;
            double travel = options.OffBottomDistance + rateOfPenetration * options.DrillingDuration;
            double topOfString = Math.Max(options.MinimumTopOfStringPosition, ConnectionHeight + travel + TravelMargin);
            if (topOfString > options.MinimumTopOfStringPosition)
                notes.Add($"Top-of-string position raised to {topOfString:F1} m so that the top drive can travel {travel:F1} m before a connection.");
            if (!(bitDepth > topOfString))
                throw new InvalidOperationException($"The hole ({holeDepth:F1} m) is too shallow for a string from the top-of-string position {topOfString:F1} m to a bit {options.OffBottomDistance:F2} m off bottom.");
            double stringLength = DrillStringLength(configuration.DrillString);
            if (stringLength < bitDepth - topOfString)
                throw new InvalidOperationException($"The drill string ({stringLength:F0} m) is too short to reach the bit depth {bitDepth:F1} m from the top-of-string position {topOfString:F1} m.");

            // Steady circulation at the start: the first set point circulates off bottom without rotation
            Configuration steady = SteadyCopy(configuration);
            steady.BitDepth = bitDepth;
            steady.HoleDepth = holeDepth;
            steady.TopOfStringPosition = topOfString;
            steady.SurfaceRPM = 0.0;
            steady.TopOfStringVelocity = 0.0;
            steady.SurfaceBackPressure = options.SurfaceBackPressure;
            var parameters = new SimulationParameters(steady);

            double flowRate = options.FlowRate ?? DrillingPractice.FlowRate(bitDiameter);
            if (!(flowRate >= 0.0))
                throw new ArgumentException("The pump rate must be non-negative.", nameof(options));
            steady.FlowRate = flowRate;
            SurfacePressureEstimate pressures = SteadyCirculation(steady, parameters);
            double limit = options.MaximumStandpipePressure;
            if (options.FlowRate == null && pressures.StandpipeGaugePressure > limit)
            {
                double initialFlowRate = flowRate;
                // The part of the standpipe pressure that does not depend on the rate: the back pressure and the
                // hydrostatic difference between the columns
                double atRest = StandpipeGaugeAtRest(steady, parameters);
                for (int iteration = 0; iteration < 10 && pressures.StandpipeGaugePressure > limit; iteration++)
                {
                    // Lower the rate in proportion to the circulating loss above the part at rest; the back pressure
                    // alone may already exceed the limit, and the rate then goes to zero
                    double loss = pressures.StandpipeGaugePressure - atRest;
                    double allowed = limit - atRest;
                    flowRate = allowed > 0.0 && loss > 0.0 ? 0.99 * flowRate * Math.Pow(allowed / loss, 1.0 / FlowExponent) : 0.0;
                    steady.FlowRate = flowRate;
                    pressures = SteadyCirculation(steady, parameters);
                }
                notes.Add($"Pump rate lowered from {initialFlowRate * 60e3:F0} to {flowRate * 60e3:F0} L/min to keep the standpipe pressure below {limit / 1e5:F0} bar.");
            }
            if (pressures.StandpipeGaugePressure > limit)
                notes.Add($"The standpipe pressure of steady circulation, {pressures.StandpipeGaugePressure / 1e5:F0} bar, exceeds the limit of {limit / 1e5:F0} bar.");
            if (flowRate > 0.0 && pressures.SmallestAnnularVelocity < LowAnnularVelocity)
                notes.Add($"The mud rises at {pressures.SmallestAnnularVelocity:F2} m/s in the widest annulus: low for cleaning a deviated hole.");

            return new DrillingSetup
            {
                HoleDepth = holeDepth,
                BitDepth = bitDepth,
                TopOfStringPosition = topOfString,
                FlowRate = flowRate,
                SurfaceRotarySpeed = rotarySpeed,
                RateOfPenetration = rateOfPenetration,
                Pressures = pressures,
                SetPoints = Schedule(options, flowRate, rotarySpeed, rateOfPenetration, tagDuration),
                Notes = notes
            };
        }

        /// <summary>
        /// Set points: circulate off bottom, rotate off bottom, lower the bit to the bottom at the tag velocity, then
        /// drill at the rate of penetration. A set point of zero duration is left out. The pump rate and the back
        /// pressure stay the same throughout, so the hydraulic model starts in, and stays near, steady circulation.
        /// </summary>
        private static List<SetPoints> Schedule(DrillingSetupOptions options, double flowRate, double rotarySpeed, double rateOfPenetration, double tagDuration)
        {
            var schedule = new List<SetPoints>
            {
                new() { TimeDuration = options.CirculationDuration, FlowRate = flowRate, SurfaceBackPressure = options.SurfaceBackPressure, SurfaceRPM = 0.0, TopOfStringVelocity = 0.0 },
                new() { TimeDuration = options.RotationDuration, FlowRate = flowRate, SurfaceBackPressure = options.SurfaceBackPressure, SurfaceRPM = rotarySpeed, TopOfStringVelocity = 0.0 },
                new() { TimeDuration = tagDuration, FlowRate = flowRate, SurfaceBackPressure = options.SurfaceBackPressure, SurfaceRPM = rotarySpeed, TopOfStringVelocity = options.TagVelocity },
                new() { TimeDuration = options.DrillingDuration, FlowRate = flowRate, SurfaceBackPressure = options.SurfaceBackPressure, SurfaceRPM = rotarySpeed, TopOfStringVelocity = rateOfPenetration },
            };
            return schedule.Where(setPoint => setPoint.TimeDuration > 0.0).ToList();
        }

        /// <summary>
        /// Copy of the configuration for the hydraulics alone, at the geometry of the start: coupling mode Uncoupled,
        /// which needs no state of the mechanics, and a positive wellhead pressure.
        /// </summary>
        private static Configuration SteadyCopy(Configuration configuration)
        {
            Configuration copy = configuration.ShallowCopy();
            copy.HydraulicCouplingMode = HydraulicCouplingMode.Uncoupled;
            if (!(copy.WellheadPressure > 0.0))
                copy.WellheadPressure = HydraulicConventions.AtmosphericPressure;
            // The static flow model is built too (SimulationParameters), before the pressure it needs is known: the
            // string open to the wellhead pressure, as at rest
            if (!(copy.PumpPressure > 0.0))
                copy.PumpPressure = copy.WellheadPressure;
            return copy;
        }

        private static SurfacePressureEstimate SteadyCirculation(Configuration steady, SimulationParameters parameters)
        {
            var model = new HydraulicModel(steady, parameters.Trajectory, parameters.Wellbore);
            return new SurfacePressureEstimate(
                model.StandpipePressure,
                model.TopOfStringPressure,
                model.BottomholePressure,
                model.EquivalentCirculatingDensityAtBit,
                model.WellheadPressure,
                SmallestAnnularVelocity(model.Annulus, steady.FlowRate));
        }

        /// <summary>Standpipe gauge pressure with the pumps off and the same back pressure [Pa]: the part that does not depend on the rate.</summary>
        private static double StandpipeGaugeAtRest(Configuration steady, SimulationParameters parameters)
        {
            double flowRate = steady.FlowRate;
            steady.FlowRate = 0.0;
            try
            {
                return SteadyCirculation(steady, parameters).StandpipeGaugePressure;
            }
            finally
            {
                steady.FlowRate = flowRate;
            }
        }

        /// <summary>Smallest mean velocity in the annular sections around the string [m/s]; 0 without flow or string.</summary>
        private static double SmallestAnnularVelocity(IReadOnlyList<AnnularSection> annulus, double flowRate)
        {
            double smallest = double.PositiveInfinity;
            foreach (AnnularSection section in annulus)
            {
                if (!(section.StringOuterDiameter > 0.0) || !(section.HoleDiameter > section.StringOuterDiameter))
                    continue;
                double area = 0.25 * Math.PI * (section.HoleDiameter * section.HoleDiameter - section.StringOuterDiameter * section.StringOuterDiameter);
                smallest = Math.Min(smallest, Math.Abs(flowRate) / area);
            }
            return double.IsFinite(smallest) ? smallest : 0.0;
        }
    }
}
