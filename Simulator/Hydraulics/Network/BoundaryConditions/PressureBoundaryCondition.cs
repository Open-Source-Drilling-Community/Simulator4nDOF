namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions
{
    /// <summary>Prescribed absolute pressure, for example the wellhead.</summary>
    public sealed class PressureBoundaryCondition : IHydraulicBoundaryCondition
    {
        private readonly Func<double, double> pressure;

        /// <param name="pressure">Absolute pressure [Pa] as a function of time [s].</param>
        public PressureBoundaryCondition(Func<double, double> pressure)
        {
            this.pressure = pressure ?? throw new ArgumentNullException(nameof(pressure));
        }

        /// <param name="pressure">Constant absolute pressure [Pa].</param>
        public PressureBoundaryCondition(double pressure) : this(_ => pressure)
        {
            if (!(pressure > 0.0) || double.IsInfinity(pressure))
                throw new ArgumentOutOfRangeException(nameof(pressure), "The pressure must be a positive absolute pressure.");
        }

        /// <inheritdoc/>
        public HydraulicBoundaryKind Kind => HydraulicBoundaryKind.Pressure;

        /// <inheritdoc/>
        public double Evaluate(double time) => pressure(time);
    }
}
