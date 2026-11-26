namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology
{
    /// <summary>
    /// Constitutive law of a generalised Newtonian fluid, τ = η(γ̇)·γ̇ (eq. 24 of Cayeux,
    /// OMAE2026-176602; eq. 98 for Quemada).
    /// </summary>
    /// <remarks>
    /// Shear rates are magnitudes, γ̇ ≥ 0. Contract: τ(γ̇) is continuous and non-decreasing, τ(0⁺) equals
    /// <see cref="YieldStress"/>, and η &gt; 0 for γ̇ &gt; 0.
    /// </remarks>
    public interface IRheologyModel
    {
        /// <summary>Shear stress [Pa] at a shear rate γ̇ ≥ 0 [1/s].</summary>
        double ShearStress(double shearRate);

        /// <summary>Apparent viscosity η = τ/γ̇ [Pa·s] at a shear rate γ̇ &gt; 0 [1/s].</summary>
        double ApparentViscosity(double shearRate);

        /// <summary>Yield stress [Pa]; zero for fluids without one.</summary>
        double YieldStress { get; }
    }

    /// <summary>Gives the rheology valid at the local conditions.</summary>
    public interface IRheologyProvider
    {
        /// <summary>Rheology at an absolute pressure [Pa] and a temperature [K].</summary>
        IRheologyModel At(double pressure, double temperature);
    }
}
