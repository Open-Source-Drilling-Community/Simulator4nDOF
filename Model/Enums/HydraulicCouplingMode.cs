namespace NORCE.Drilling.Simulator4nDOF.Model
{
    /// <summary>
    /// Coupling between the transient hydraulic model and the mechanics. Adding a mode never changes the
    /// results of the modes before it.
    /// </summary>
    public enum HydraulicCouplingMode : int
    {
        /// <summary>No transient hydraulic model; the static flow model feeds the mechanics, as before.</summary>
        Off = 0,
        /// <summary>Hydraulics runs next to the mechanics, with the geometry of the initial configuration; no exchange.</summary>
        Uncoupled = 1,
        /// <summary>The drill string drives the hydraulics; the mechanics still uses the static flow model.</summary>
        OneWay = 2,
        /// <summary>The hydraulics also drives the mechanics: pressures, densities, temperatures and the mud motor.</summary>
        TwoWay = 3
    }
}
