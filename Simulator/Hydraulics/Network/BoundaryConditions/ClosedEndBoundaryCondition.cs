namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions
{
    /// <summary>Closed end: no external mass rate.</summary>
    public sealed class ClosedEndBoundaryCondition : IHydraulicBoundaryCondition
    {
        /// <inheritdoc/>
        public HydraulicBoundaryKind Kind => HydraulicBoundaryKind.MassRate;

        /// <inheritdoc/>
        public double Evaluate(double time) => 0.0;
    }
}
