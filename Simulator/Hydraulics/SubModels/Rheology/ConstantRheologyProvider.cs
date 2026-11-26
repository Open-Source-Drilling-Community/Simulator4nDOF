namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology
{
    /// <summary>Returns the same rheology whatever the pressure and temperature.</summary>
    public sealed class ConstantRheologyProvider : IRheologyProvider
    {
        private readonly IRheologyModel rheology;

        public ConstantRheologyProvider(IRheologyModel rheology)
        {
            this.rheology = rheology ?? throw new ArgumentNullException(nameof(rheology));
        }

        /// <inheritdoc/>
        public IRheologyModel At(double pressure, double temperature) => rheology;
    }
}
