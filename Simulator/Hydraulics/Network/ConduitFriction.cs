using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Friction force per unit volume of a conduit cross-section, shared by the transient branch, the
    /// steady-state march and the lumped elements that use geometric friction, so that all three see the same
    /// law.
    /// </summary>
    public static class ConduitFriction
    {
        /// <summary>
        /// F_w = (τ_i·P_i + τ_o·P_o)/A + K_d·ρ·u|u|/2 [N/m³], positive when it drags the fluid towards −s
        /// (eq. 23 of Cayeux, OMAE2026-176602, with the distributed minor loss of <see cref="ConduitGeometry"/>).
        /// The walls are stationary until stage 6.
        /// </summary>
        /// <param name="friction">Wall-friction law of the cross-section.</param>
        /// <param name="geometry">Cross-section.</param>
        /// <param name="velocity">Mean fluid velocity, positive towards +s [m/s].</param>
        /// <param name="density">Fluid density [kg/m³].</param>
        /// <param name="rheology">Rheology at the local pressure and temperature.</param>
        public static double Force(IWallFrictionModel friction, ConduitGeometry geometry, double velocity, double density, IRheologyModel rheology)
        {
            // Wall shear stresses τ_i (string outer surface of an annulus, zero in a pipe) and τ_o (pipe wall,
            // casing or hole), positive when they drag the fluid towards −s. Both walls are at rest: the string
            // velocity only enters once the hydraulics are coupled to the mechanics (stage 6)
            WallShearStresses stresses = friction.Evaluate(new WallFrictionContext
            {
                Geometry = geometry.CrossSection,
                BulkVelocity = velocity,
                OuterWallVelocity = 0.0,
                InnerWallVelocity = 0.0,
                Density = density,
                OuterDiameter = geometry.OuterDiameter,
                InnerDiameter = geometry.InnerDiameter,
                Roughness = geometry.Roughness,
                Rheology = rheology
            });
            // Shear force per unit length on the wetted perimeters, divided by the flow area: a force per unit
            // volume of fluid [N/m³]
            double wall = (stresses.InnerWall * geometry.InnerPerimeter + stresses.OuterWall * geometry.OuterPerimeter) / geometry.Area;
            // Plus the minor losses spread along the conduit (tool joints), K_d·ρ·u|u|/2, which opposes the flow
            return wall + 0.5 * geometry.DistributedLossCoefficient * density * velocity * Math.Abs(velocity);
        }
    }
}
