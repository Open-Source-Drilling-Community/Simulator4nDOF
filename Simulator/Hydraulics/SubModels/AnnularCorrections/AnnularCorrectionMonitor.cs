using System.Globalization;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections
{
    /// <summary>The kinds of <see cref="AnnularCorrectionRange"/>, one bit each.</summary>
    public static class AnnularCorrectionRanges
    {
        /// <summary>Number of kinds.</summary>
        public const int KindCount = 6;

        /// <summary>Kind number <paramref name="index"/>, from 0 to <see cref="KindCount"/> − 1.</summary>
        public static AnnularCorrectionRange Kind(int index) => (AnnularCorrectionRange)(1 << index);

        /// <summary>What the correction did with an input of this kind outside its fitted range, for a message.</summary>
        public static string Describe(AnnularCorrectionRange kind, double minimum, double maximum) => kind switch
        {
            AnnularCorrectionRange.Eccentricity => string.Create(CultureInfo.InvariantCulture,
                $"the eccentricity factor was extrapolated beyond e = {EccentricityRotationCorrection.FittedEccentricityMaximum} (e up to {maximum:F3})"),
            AnnularCorrectionRange.DiameterRatio => string.Create(CultureInfo.InvariantCulture,
                $"the eccentricity factor was extrapolated outside the diameter ratios {EccentricityRotationCorrection.FittedDiameterRatioMinimum} to {EccentricityRotationCorrection.FittedDiameterRatioMaximum} (κ from {minimum:F3} to {maximum:F3})"),
            AnnularCorrectionRange.FlowBehaviourIndex => string.Create(CultureInfo.InvariantCulture,
                $"the eccentricity factor held n′ in [{EccentricityRotationCorrection.FittedFlowBehaviourIndexMinimum}, {EccentricityRotationCorrection.FittedFlowBehaviourIndexMaximum}] (n′ from {minimum:F3} to {maximum:F3})"),
            AnnularCorrectionRange.TurbulentReynoldsNumber => string.Create(CultureInfo.InvariantCulture,
                $"the turbulent eccentricity factor was extrapolated beyond Re′ = {EccentricityRotationCorrection.FittedTurbulentReynoldsNumberMaximum:F0} (Re′ up to {maximum:F0})"),
            AnnularCorrectionRange.RotationReynoldsNumber => string.Create(CultureInfo.InvariantCulture,
                $"the rotation factor was extrapolated outside Re′ = {EccentricityRotationCorrection.FittedRotationReynoldsNumberMinimum:F0} to {EccentricityRotationCorrection.FittedRotationReynoldsNumberMaximum:F0} (Re′ from {minimum:F0} to {maximum:F0})"),
            AnnularCorrectionRange.TaylorNumber => string.Create(CultureInfo.InvariantCulture,
                $"the rotation factor held the Taylor number at {EccentricityRotationCorrection.FittedTaylorNumberMaximum:F0} (Ta up to {maximum:G3})"),
            _ => kind.ToString()
        };
    }

    /// <summary>
    /// One input of an annular correction outside its fitted range, over the evaluations of a period in one branch:
    /// its smallest and largest values, and the first and last intervals of the branch where it was seen.
    /// </summary>
    public readonly record struct AnnularCorrectionRangeSample(AnnularCorrectionRange Kind, double MinimumValue, double MaximumValue, int FirstInterval, int LastInterval);

    /// <summary>
    /// One input of the annular correction outside its fitted range over a run (decision 2 of stage 7): when and where
    /// it happened, and its extreme values.
    /// </summary>
    /// <param name="Kind">The input.</param>
    /// <param name="FirstTime">End of the first sub-step where it was seen [s].</param>
    /// <param name="LastTime">End of the last sub-step where it was seen [s].</param>
    /// <param name="SubSteps">Number of sub-steps where it was seen.</param>
    /// <param name="MinimumValue">Smallest value seen.</param>
    /// <param name="MaximumValue">Largest value seen.</param>
    /// <param name="ShallowestDepth">Shallowest MD of the grid intervals where it was seen [m].</param>
    /// <param name="DeepestDepth">Deepest MD of the grid intervals where it was seen [m].</param>
    public sealed record AnnularCorrectionRangeSummary(AnnularCorrectionRange Kind, double FirstTime, double LastTime, int SubSteps,
        double MinimumValue, double MaximumValue, double ShallowestDepth, double DeepestDepth)
    {
        /// <summary>A warning for the log.</summary>
        public string Message => string.Create(CultureInfo.InvariantCulture,
            $"Annular friction correction: {AnnularCorrectionRanges.Describe(Kind, MinimumValue, MaximumValue)}, at MD {ShallowestDepth:F0} to {DeepestDepth:F0} m, between t = {FirstTime:F2} and {LastTime:F2} s ({SubSteps} hydraulic sub-steps).");
    }

    /// <summary>Gathers the inputs of the annular correction outside its fitted ranges over a run, one summary per kind.</summary>
    public sealed class AnnularCorrectionMonitor
    {
        private readonly AnnularCorrectionRangeSummary?[] summaries = new AnnularCorrectionRangeSummary?[AnnularCorrectionRanges.KindCount];
        // Last time recorded per kind, so that the branches of one sub-step count once
        private readonly double[] lastRecorded = Enumerable.Repeat(double.NaN, AnnularCorrectionRanges.KindCount).ToArray();

        /// <summary>True once any input has been outside its fitted range.</summary>
        public bool Any => summaries.Any(summary => summary != null);

        /// <summary>The summaries, in the order of the kinds.</summary>
        public IReadOnlyList<AnnularCorrectionRangeSummary> Summaries => summaries.Where(summary => summary != null).Select(summary => summary!).ToList();

        /// <summary>Records the values of one kind seen in a sub-step that ended at <paramref name="time"/>, between two MDs.</summary>
        public void Record(AnnularCorrectionRange kind, double time, double minimumValue, double maximumValue, double shallowestDepth, double deepestDepth)
        {
            int index = System.Numerics.BitOperations.Log2((uint)kind);
            if (index < 0 || index >= AnnularCorrectionRanges.KindCount || AnnularCorrectionRanges.Kind(index) != kind)
                throw new ArgumentOutOfRangeException(nameof(kind), "One kind at a time.");
            AnnularCorrectionRangeSummary? summary = summaries[index];
            bool newSubStep = lastRecorded[index] != time;
            lastRecorded[index] = time;
            summaries[index] = summary == null
                ? new AnnularCorrectionRangeSummary(kind, time, time, 1, minimumValue, maximumValue, shallowestDepth, deepestDepth)
                : summary with
                {
                    LastTime = Math.Max(summary.LastTime, time),
                    SubSteps = summary.SubSteps + (newSubStep ? 1 : 0),
                    MinimumValue = Math.Min(summary.MinimumValue, minimumValue),
                    MaximumValue = Math.Max(summary.MaximumValue, maximumValue),
                    ShallowestDepth = Math.Min(summary.ShallowestDepth, shallowestDepth),
                    DeepestDepth = Math.Max(summary.DeepestDepth, deepestDepth)
                };
        }
    }
}
