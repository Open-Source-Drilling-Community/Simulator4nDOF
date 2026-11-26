namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed
{
    /// <summary>
    /// Sound speed of the liquid alone, c = (∂ρ/∂p)_T^−½, with rigid conduit walls.
    /// </summary>
    public sealed class PvtSoundSpeed : ISoundSpeedModel
    {
        /// <inheritdoc/>
        public double SoundSpeed(in SoundSpeedContext context)
        {
            if (!(context.DensityPressureDerivative > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "(∂ρ/∂p)_T must be positive to define a sound speed.");
            return 1.0 / Math.Sqrt(context.DensityPressureDerivative);
        }
    }
}
