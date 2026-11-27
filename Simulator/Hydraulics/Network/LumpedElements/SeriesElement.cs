namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// Resistances in series, R(ṁ) = Σ R_k(ṁ): consecutive short components between two conduits become one
    /// lumped element, so the network needs no node between them.
    /// </summary>
    public sealed class SeriesElement : ResistanceElement
    {
        private readonly ResistanceElement[] elements;

        /// <param name="elements">The resistances, from node 1 to node 2; at least one.</param>
        public SeriesElement(IEnumerable<ResistanceElement> elements)
        {
            ArgumentNullException.ThrowIfNull(elements);
            this.elements = elements.ToArray();
            if (this.elements.Length == 0)
                throw new ArgumentException("A series element needs at least one resistance.", nameof(elements));
            if (this.elements.Any(element => element == null))
                throw new ArgumentException("A series element cannot hold a null resistance.", nameof(elements));
        }

        /// <summary>The resistances, from node 1 to node 2.</summary>
        public IReadOnlyList<ResistanceElement> Elements => elements;

        /// <inheritdoc/>
        public override double StorageVolume => elements.Sum(element => element.StorageVolume);

        /// <inheritdoc/>
        public override ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context)
        {
            double loss = 0.0, derivative = 0.0;
            foreach (ResistanceElement element in elements)
            {
                ResistanceLoss part = element.PressureLoss(massRate, context);
                loss += part.PressureLoss;
                derivative += part.Derivative;
            }
            return new ResistanceLoss(loss, derivative);
        }
    }
}
