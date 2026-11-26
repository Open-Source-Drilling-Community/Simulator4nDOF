namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions
{
    /// <summary>What a boundary condition prescribes at its node.</summary>
    public enum HydraulicBoundaryKind
    {
        /// <summary>External mass rate [kg/s], positive into the node. A closed end prescribes zero.</summary>
        MassRate,
        /// <summary>Absolute pressure [Pa].</summary>
        Pressure
    }

    /// <summary>
    /// Boundary condition of a network node (eq. 82–85 of Cayeux, OMAE2026-176602): a prescribed mass
    /// rate or a prescribed pressure, possibly varying in time.
    /// </summary>
    /// <remarks>
    /// Contract: <see cref="Kind"/> never changes, values are finite, and prescribed pressures are
    /// positive absolute pressures.
    /// </remarks>
    public interface IHydraulicBoundaryCondition
    {
        HydraulicBoundaryKind Kind { get; }

        /// <summary>Prescribed value at a time [s]: mass rate into the node [kg/s] or absolute pressure [Pa].</summary>
        double Evaluate(double time);
    }
}
