namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// Resistances in series, R(ṁ) = Σ R_k(ṁ): consecutive short components between two conduits become one
    /// lumped element, so the network needs no node between them.
    /// </summary>
    public sealed class SeriesElement : ResistanceElement
    {
        // The resistances in flow order, from node 1 to node 2
        private readonly ResistanceElement[] elements;

        /// <param name="elements">The resistances, from node 1 to node 2; at least one.</param>
        public SeriesElement(IEnumerable<ResistanceElement> elements)
        {
            // Copy the sequence once (fixed order, no deferred enumeration), then reject an empty list and
            // null entries
            ArgumentNullException.ThrowIfNull(elements);
            this.elements = elements.ToArray();
            if (this.elements.Length == 0)
                throw new ArgumentException("A series element needs at least one resistance.", nameof(elements));
            if (this.elements.Any(element => element == null))
                throw new ArgumentException("A series element cannot hold a null resistance.", nameof(elements));
        }

        /// <summary>The resistances, from node 1 to node 2.</summary>
        public IReadOnlyList<ResistanceElement> Elements => elements;

        // The fluid volumes of all the parts together [m³], given as storage to the nodes at the two ends
        /// <inheritdoc/>
        public override double StorageVolume => elements.Sum(element => element.StorageVolume);

        /// <inheritdoc/>
        public override double YieldPressureLoss(in LumpedElementContext context)
        {
            // Nothing flows until every part yields
            double loss = 0.0;
            foreach (ResistanceElement element in elements)
                loss += element.YieldPressureLoss(context);
            return loss;
        }

        /// <inheritdoc/>
        public override ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context)
        {
            // The same mass rate crosses every part, so the losses and their slopes add up:
            // R(ṁ) = Σ R_k(ṁ) and R'(ṁ) = Σ R_k'(ṁ). Every part sees the same fluid and end pressures. The sum has
            // no closed-form inverse, so ṁ(Δp) comes from the iterative inverse of the base class, even when a
            // part has one (an orifice).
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
