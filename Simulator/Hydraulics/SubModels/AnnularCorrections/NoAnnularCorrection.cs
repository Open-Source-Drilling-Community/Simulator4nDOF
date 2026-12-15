namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections
{
    /// <summary>The neutral correction: the annulus keeps the friction of a centred, non-rotating string.</summary>
    public sealed class NoAnnularCorrection : IAnnularFlowCorrection
    {
        /// <summary>The shared instance.</summary>
        public static NoAnnularCorrection Instance { get; } = new();

        /// <inheritdoc/>
        public AnnularCorrection Evaluate(in AnnularFlowContext context) => AnnularCorrection.Neutral;
    }
}
