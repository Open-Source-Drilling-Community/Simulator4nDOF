namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// A choke whose opening can change during a run, for example the MPD choke at the annulus outlet (stage 10 of the
    /// integration plan): the regularised orifice law of <see cref="Orifice"/> with a flow area that the operator sets.
    /// </summary>
    /// <remarks>
    /// A new area takes effect at the next hydraulic step, when the links freeze their laws. A closed choke is a small
    /// area, not zero, so that the law stays invertible.
    /// </remarks>
    public sealed class Choke : ResistanceElement
    {
        private Orifice orifice;

        /// <param name="area">Flow area of the opening [m²].</param>
        /// <param name="dischargeCoefficient">C_d in (0, 1].</param>
        public Choke(double area, double dischargeCoefficient = Orifice.DefaultDischargeCoefficient)
        {
            orifice = new Orifice(area, dischargeCoefficient);
        }

        /// <summary>Flow area of the opening [m²], positive.</summary>
        public double Area
        {
            get => orifice.Area;
            set => orifice = new Orifice(value, orifice.DischargeCoefficient, orifice.RegularizationVelocity);
        }

        /// <inheritdoc/>
        public override ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context) => orifice.PressureLoss(massRate, context);

        /// <inheritdoc/>
        public override LumpedElementFlow Evaluate(in LumpedElementContext context) => orifice.Evaluate(context);
    }
}
