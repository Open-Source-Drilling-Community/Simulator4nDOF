namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology
{
    /// <summary>Newtonian fluid, τ = μ·γ̇.</summary>
    public sealed class NewtonianRheology : IRheologyModel
    {
        /// <param name="viscosity">Dynamic viscosity μ [Pa·s].</param>
        public NewtonianRheology(double viscosity)
        {
            if (!(viscosity > 0.0) || double.IsInfinity(viscosity))
                throw new ArgumentOutOfRangeException(nameof(viscosity), "The viscosity must be positive and finite.");
            Viscosity = viscosity;
        }

        /// <summary>Dynamic viscosity μ [Pa·s].</summary>
        public double Viscosity { get; }

        /// <inheritdoc/>
        public double YieldStress => 0.0;

        /// <inheritdoc/>
        public double ShearStress(double shearRate) => Viscosity * shearRate;

        /// <inheritdoc/>
        public double ApparentViscosity(double shearRate) => Viscosity;
    }
}
