namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// Lumped elements in parallel between the same two nodes, ṁ(p₁, p₂) = Σ ṁ_k(p₁, p₂): for example the bit nozzles and
    /// the bearing leak of a mud motor, which both lead from the string below the power section to the annulus (stage 10).
    /// </summary>
    public sealed class ParallelElement : ILumpedHydraulicElement
    {
        private readonly ILumpedHydraulicElement[] elements;

        /// <param name="elements">The elements; at least one.</param>
        public ParallelElement(IEnumerable<ILumpedHydraulicElement> elements)
        {
            ArgumentNullException.ThrowIfNull(elements);
            this.elements = elements.ToArray();
            if (this.elements.Length == 0)
                throw new ArgumentException("A parallel element needs at least one element.", nameof(elements));
            if (this.elements.Any(element => element == null))
                throw new ArgumentException("A parallel element cannot hold a null element.", nameof(elements));
            if (this.elements.Any(element => element.Inertance != 0.0))
                throw new NotSupportedException("Lumped inertance is not implemented.");
        }

        /// <summary>The elements.</summary>
        public IReadOnlyList<ILumpedHydraulicElement> Elements => elements;

        /// <inheritdoc/>
        public double Inertance => 0.0;

        /// <inheritdoc/>
        public double StorageVolume => elements.Sum(element => element.StorageVolume);

        /// <inheritdoc/>
        public LumpedElementFlow Evaluate(in LumpedElementContext context)
        {
            // The same two pressures drive every element: the mass rates and their derivatives add up
            double massRate = 0.0, derivative1 = 0.0, derivative2 = 0.0;
            foreach (ILumpedHydraulicElement element in elements)
            {
                LumpedElementFlow flow = element.Evaluate(context);
                massRate += flow.MassRate;
                derivative1 += flow.MassRateDerivativePressure1;
                derivative2 += flow.MassRateDerivativePressure2;
            }
            return new LumpedElementFlow(massRate, derivative1, derivative2);
        }
    }
}
