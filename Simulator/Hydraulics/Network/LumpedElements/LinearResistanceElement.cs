namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// Laminar resistance, p₁ − p₂ = R·Q, with Q the volumetric rate: ṁ = ρ·(p₁ − p₂)/R. Neutral
    /// implementation: symmetric, smooth, without inertance or storage.
    /// </summary>
    public sealed class LinearResistanceElement : ILumpedHydraulicElement
    {
        /// <param name="resistance">R [Pa·s/m³].</param>
        public LinearResistanceElement(double resistance)
        {
            if (!(resistance > 0.0) || double.IsInfinity(resistance))
                throw new ArgumentOutOfRangeException(nameof(resistance), "The resistance must be positive and finite.");
            Resistance = resistance;
        }

        /// <summary>R [Pa·s/m³].</summary>
        public double Resistance { get; }

        /// <inheritdoc/>
        public double Inertance => 0.0;

        /// <inheritdoc/>
        public double StorageVolume => 0.0;

        /// <inheritdoc/>
        public LumpedElementFlow Evaluate(in LumpedElementContext context)
        {
            double conductance = context.Density / Resistance;
            return new LumpedElementFlow(conductance * (context.Pressure1 - context.Pressure2), conductance, -conductance);
        }
    }
}
