using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction
{
    /// <summary>Cross-section of a conduit.</summary>
    public enum FlowGeometry
    {
        /// <summary>Circular pipe: string interior, surface line.</summary>
        Pipe,
        /// <summary>Annulus between the string and the hole or casing.</summary>
        Annulus
    }

    /// <summary>Flow regime reported by a wall-friction law.</summary>
    public enum FlowRegime
    {
        Laminar,
        Transitional,
        Turbulent
    }

    /// <summary>Local inputs of a wall-friction law. Velocities are positive towards increasing s.</summary>
    public readonly struct WallFrictionContext
    {
        public FlowGeometry Geometry { get; init; }

        /// <summary>Mean fluid velocity in the wellbore frame [m/s].</summary>
        public double BulkVelocity { get; init; }

        /// <summary>Axial velocity of the outer wall [m/s]: 0 for hole or casing, the pipe velocity for a string interior.</summary>
        public double OuterWallVelocity { get; init; }

        /// <summary>Axial velocity of the string outer surface in an annulus [m/s]; unused for a pipe.</summary>
        public double InnerWallVelocity { get; init; }

        /// <summary>Fluid density [kg/m³].</summary>
        public double Density { get; init; }

        /// <summary>Pipe inner diameter, or hole or casing inner diameter [m].</summary>
        public double OuterDiameter { get; init; }

        /// <summary>0 for a pipe; string outer diameter for an annulus [m].</summary>
        public double InnerDiameter { get; init; }

        /// <summary>Wall roughness [m].</summary>
        public double Roughness { get; init; }

        public IRheologyModel Rheology { get; init; }

        /// <summary>
        /// The caller needs the flow parameters of <see cref="WallShearStresses"/> (Re′, n′, turbulence weight, apparent
        /// viscosity), for an annular correction. A law whose parameters cost extra work may skip them when this is false.
        /// </summary>
        public bool FlowParametersRequested { get; init; }
    }

    /// <summary>
    /// Wall shear stresses of a cross-section. Positive stresses drag the fluid towards negative s. The
    /// inner-wall stress is also the fluid drag on the string.
    /// </summary>
    /// <param name="InnerWall">Stress on the inner wall (string outer surface) of an annulus [Pa]; 0 for a pipe.</param>
    /// <param name="OuterWall">Stress on the outer wall: pipe wall, hole or casing [Pa].</param>
    /// <param name="Regime">Flow regime.</param>
    /// <remarks>
    /// The flow parameters below are what the law computed the stresses with, for the corrections of an annulus
    /// (stage 7 of the integration plan): the eccentricity factor blends its laminar and turbulent forms with
    /// <see cref="TurbulenceWeight"/>, and the rotation factor uses <see cref="ReynoldsNumber"/> and
    /// <see cref="ApparentViscosity"/>. A law that does not report them, or skips them because the context did not request
    /// them (<see cref="WallFrictionContext.FlowParametersRequested"/>), leaves a Reynolds number of 0, which turns the
    /// rotation factor off, and a Newtonian n′ = 1.
    /// </remarks>
    public readonly record struct WallShearStresses(double InnerWall, double OuterWall, FlowRegime Regime)
    {
        /// <summary>Generalised Reynolds number Re′ of Reed and Pilehvari, 8ρv²/τ_w, of the flow relative to the walls; 0 at rest [-].</summary>
        public double ReynoldsNumber { get; init; }

        /// <summary>Generalised flow-behaviour index n′ at the wall shear rate [-]; 1 for a Newtonian fluid.</summary>
        public double FlowBehaviourIndex { get; init; } = 1.0;

        /// <summary>
        /// Share of the turbulent law in the stresses, 1 − (f_L/f)¹² of the Churchill blend: 0 at low Re′, at most 0.072 while the
        /// flow is laminar, and 1 in turbulent flow [-].
        /// </summary>
        public double TurbulenceWeight { get; init; }

        /// <summary>
        /// Apparent viscosity at the wall behind Re′, τ_w/(8·|u − V|/D_eff) = ρ·|u − V|·D_eff/Re′ with V the wall velocity the law
        /// uses and D_eff the effective diameter of Reed and Pilehvari [Pa·s]; a law may leave it at 0 at rest.
        /// </summary>
        public double ApparentViscosity { get; init; }

        /// <summary>
        /// Yield part of both wall stresses, τ_y ≥ 0 [Pa]: the stresses jump from −τ_y to +τ_y where the bulk velocity passes
        /// <see cref="YieldVelocity"/>, and are 0 at it. The conduits replace the jump by the stress that holds the fluid there, up
        /// to ±τ_y. 0 for a law without a jump.
        /// </summary>
        public double YieldStress { get; init; }

        /// <summary>Bulk velocity at which a fluid with a yield stress sticks to the walls [m/s]: 0 between walls at rest.</summary>
        public double YieldVelocity { get; init; }
    }

    /// <summary>
    /// Wall shear stress of a pipe or annulus section whose walls may move axially (eq. 21–23 and
    /// section 3.4 of Cayeux, OMAE2026-176602). The core turns the stresses into the friction force per
    /// unit volume F_w = (τ_i·P_i + τ_o·P_o)/A.
    /// </summary>
    /// <remarks>
    /// Contract: the stresses change sign when the bulk and wall velocities all change sign; they vanish
    /// when the walls move with the bulk velocity; with stationary walls their magnitude does not
    /// decrease with |u|; they are continuous across regime changes. The only jump allowed is that of a yield stress, reported
    /// in <see cref="WallShearStresses.YieldStress"/>.
    /// </remarks>
    public interface IWallFrictionModel
    {
        WallShearStresses Evaluate(in WallFrictionContext context);
    }
}
