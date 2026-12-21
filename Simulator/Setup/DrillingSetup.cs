using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Setup
{
    /// <summary>
    /// Choices for <see cref="DrillingSetupEstimator.Estimate"/>. A value left null is estimated; a value given is
    /// used as it is.
    /// </summary>
    public sealed class DrillingSetupOptions
    {
        /// <summary>MD of the bottom of the hole [m]; null - the deepest station of the trajectory (or survey run).</summary>
        public double? HoleDepth { get; init; }

        /// <summary>Distance of the bit above the bottom of the hole at the start [m]: the string hangs free.</summary>
        public double OffBottomDistance { get; init; } = 0.25;

        /// <summary>
        /// Smallest initial top-of-string position [m]. In the mechanics it is also the height of the top drive, and
        /// the top-drive controller starts a connection when that height falls below 1 m: the estimate raises it so
        /// that the string can travel down over the whole schedule first.
        /// </summary>
        public double MinimumTopOfStringPosition { get; init; } = 5.0;

        /// <summary>Pump rate [m³/s]; null - <see cref="DrillingPractice.FlowRate"/> for the bit size, lowered to the pressure limit.</summary>
        public double? FlowRate { get; init; }

        /// <summary>Surface rotary speed [rad/s]; null - <see cref="DrillingPractice.SurfaceRotarySpeed"/> for the bit size.</summary>
        public double? SurfaceRotarySpeed { get; init; }

        /// <summary>Rate of penetration, the top-of-string velocity while drilling [m/s]; null - <see cref="DrillingPractice.RateOfPenetration"/>.</summary>
        public double? RateOfPenetration { get; init; }

        /// <summary>Top-of-string velocity while the bit is lowered to the bottom [m/s].</summary>
        public double TagVelocity { get; init; } = 0.02;

        /// <summary>Back pressure at the annulus outlet over the whole schedule [Pa] (0 - an open well).</summary>
        public double SurfaceBackPressure { get; init; } = 0.0;

        /// <summary>
        /// Largest standpipe pressure the pumps may deliver, gauge [Pa]. An estimated pump rate is lowered until the
        /// standpipe pressure of steady circulation stays below it; a pump rate given in <see cref="FlowRate"/> is
        /// not, and only gets a note.
        /// </summary>
        public double MaximumStandpipePressure { get; init; } = 250e5;

        /// <summary>Duration of the first set point, pumps on and no rotation [s]: the mechanics settles under the static loads.</summary>
        public double CirculationDuration { get; init; } = 10.0;

        /// <summary>Duration of the second set point, rotating off bottom [s]: the top drive starts and the string winds up.</summary>
        public double RotationDuration { get; init; } = 10.0;

        /// <summary>Duration of the last set point, drilling at the rate of penetration [s].</summary>
        public double DrillingDuration { get; init; } = 60.0;
    }

    /// <summary>
    /// Steady circulation of the hydraulic model at the start of a run: the pressures a run starts from.
    /// </summary>
    /// <param name="StandpipePressure">Absolute pressure at the pump [Pa]: above the surface lines when the configuration has any.</param>
    /// <param name="TopOfStringPressure">Absolute pressure inside the top of the string [Pa]: Configuration.PumpPressure, the string boundary condition of the static flow model.</param>
    /// <param name="BottomholePressure">Absolute pressure in the annulus at the bit [Pa].</param>
    /// <param name="EquivalentCirculatingDensity">Equivalent circulating density at the bit [kg/m³].</param>
    /// <param name="WellheadPressure">Absolute pressure at the annulus outlet without back pressure [Pa].</param>
    /// <param name="SmallestAnnularVelocity">Smallest mean velocity of the mud in the annulus around the string [m/s], where the annulus is widest; 0 without circulation.</param>
    public sealed record SurfacePressureEstimate(
        double StandpipePressure,
        double TopOfStringPressure,
        double BottomholePressure,
        double EquivalentCirculatingDensity,
        double WellheadPressure,
        double SmallestAnnularVelocity)
    {
        /// <summary>Standpipe pressure relative to the atmosphere [Pa], as a gauge on the rig shows it.</summary>
        public double StandpipeGaugePressure => StandpipePressure - HydraulicConventions.AtmosphericPressure;
    }

    /// <summary>
    /// Initial values, surface pressures and set points of a drilling run, from <see cref="DrillingSetupEstimator.Estimate"/>.
    /// </summary>
    public sealed class DrillingSetup
    {
        /// <summary>MD of the bottom of the hole [m] (InitialValues.HoleDepth).</summary>
        public required double HoleDepth { get; init; }

        /// <summary>MD of the bit at the start [m] (InitialValues.BitDepth).</summary>
        public required double BitDepth { get; init; }

        /// <summary>Top-of-string position at the start [m] (InitialValues.TopOfStringPosition).</summary>
        public required double TopOfStringPosition { get; init; }

        /// <summary>Length of the string from the bit up to the top of the string at the start [m].</summary>
        public double StringLengthInHole => BitDepth - TopOfStringPosition;

        /// <summary>Pump rate of the schedule [m³/s].</summary>
        public required double FlowRate { get; init; }

        /// <summary>Surface rotary speed of the schedule [rad/s].</summary>
        public required double SurfaceRotarySpeed { get; init; }

        /// <summary>Rate of penetration of the drilling set point [m/s].</summary>
        public required double RateOfPenetration { get; init; }

        /// <summary>
        /// Absolute pressure at the top of the string [Pa], for ContextualData.SurfacePipePressure
        /// (Configuration.PumpPressure).
        /// </summary>
        public double SurfacePipePressure => Pressures.TopOfStringPressure;

        /// <summary>Absolute pressure at the annulus outlet without back pressure [Pa], for ContextualData.WellheadPressure.</summary>
        public double WellheadPressure => Pressures.WellheadPressure;

        /// <summary>Steady circulation at the start, at the pump rate of the first set point.</summary>
        public required SurfacePressureEstimate Pressures { get; init; }

        /// <summary>
        /// Set points, in this order: circulate off bottom, rotate off bottom, lower the bit to the bottom, drill.
        /// </summary>
        public required IReadOnlyList<SetPoints> SetPoints { get; init; }

        /// <summary>Total duration of the set points [s].</summary>
        public double Duration => SetPoints.Sum(setPoint => setPoint.TimeDuration);

        /// <summary>What was adjusted, and values outside the usual ranges.</summary>
        public required IReadOnlyList<string> Notes { get; init; }
    }
}
