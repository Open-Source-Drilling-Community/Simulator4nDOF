namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed
{
    /// <summary>Local inputs of a sound-speed law.</summary>
    public readonly struct SoundSpeedContext
    {
        /// <summary>Density of the liquid [kg/m³].</summary>
        public double Density { get; init; }

        /// <summary>(∂ρ/∂p)_T of the liquid [kg/(m³·Pa)], from the PVT law.</summary>
        public double DensityPressureDerivative { get; init; }
    }

    /// <summary>
    /// Frozen mixture sound speed c (c*ₘ in eq. 38–41 of Cayeux, OMAE2026-176602), which sets the
    /// characteristic speeds u ± c and the impedance Z = ρ_ref·c.
    /// </summary>
    /// <remarks>
    /// Contract: c is positive and finite, it decreases when the liquid becomes more compressible, and it
    /// never exceeds the liquid's (∂ρ/∂p)^−½. Wall elasticity (Korteweg) and gas both slow the waves down.
    /// </remarks>
    public interface ISoundSpeedModel
    {
        /// <summary>Sound speed [m/s].</summary>
        double SoundSpeed(in SoundSpeedContext context);
    }
}
