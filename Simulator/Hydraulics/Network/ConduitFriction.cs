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

        /// <summary>
        /// F_w of one piece of an interval (stage 6, note D2 section 2.9): the same law for a cross-section given
        /// by its diameters, with the string (the inner wall of an annulus) moving axially, which is the clinging
        /// of the annular flow to the pipe. The outer wall (casing or hole) is at rest.
        /// </summary>
        /// <param name="segment">Cross-section, loss coefficient and inner-wall velocity of the piece.</param>
        /// <param name="friction">Wall-friction law of that cross-section.</param>
        /// <param name="velocity">Mean fluid velocity in the piece, positive towards +s [m/s].</param>
        /// <param name="density">Fluid density [kg/m³].</param>
        /// <param name="rheology">Rheology at the local pressure and temperature.</param>
        public static double Force(in FrictionSegment segment, IWallFrictionModel friction, double velocity, double density, IRheologyModel rheology)
        {
            // An annulus needs an inner wall; a piece without string is a pipe of the hole diameter
            bool annulus = segment.CrossSection == FlowGeometry.Annulus && segment.InnerDiameter > 0.0;
            double inner = annulus ? segment.InnerDiameter : 0.0;
            // Wall shear stresses with the string surface moving at its axial velocity and the hole at rest
            WallShearStresses stresses = friction.Evaluate(new WallFrictionContext
            {
                Geometry = annulus ? FlowGeometry.Annulus : FlowGeometry.Pipe,
                BulkVelocity = velocity,
                OuterWallVelocity = 0.0,
                InnerWallVelocity = annulus ? segment.InnerWallVelocity : 0.0,
                Density = density,
                OuterDiameter = segment.OuterDiameter,
                InnerDiameter = inner,
                Roughness = segment.Roughness,
                Rheology = rheology
            });
            // Shear force on the two wetted perimeters per unit flow area, plus the distributed minor losses
            double area = 0.25 * Math.PI * (segment.OuterDiameter * segment.OuterDiameter - inner * inner);
            double wall = (stresses.InnerWall * Math.PI * inner + stresses.OuterWall * Math.PI * segment.OuterDiameter) / area;
            return wall + 0.5 * segment.LossCoefficient * density * velocity * Math.Abs(velocity);
        }
    }

    /// <summary>
    /// A piece of a grid interval with its own cross-section (stage 6, note D2 section 2.9): a length of the
    /// wellbore where neither the hole diameter nor the string component changes. An interval of the wellbore
    /// grid is the series of its pieces; its friction is the length-weighted mean of their pressure gradients.
    /// </summary>
    public struct FrictionSegment
    {
        /// <summary>Length of the piece [m].</summary>
        public double Length;

        /// <summary>Annulus around the string, or pipe of the hole diameter where there is no string.</summary>
        public FlowGeometry CrossSection;

        /// <summary>Casing or hole inner diameter [m].</summary>
        public double OuterDiameter;

        /// <summary>String outer diameter seen by the flow, the minimum gap applied; zero for a pipe [m].</summary>
        public double InnerDiameter;

        /// <summary>Wall roughness [m].</summary>
        public double Roughness;

        /// <summary>Distributed minor losses of the tool joints, K_d [1/m].</summary>
        public double LossCoefficient;

        /// <summary>Axial velocity of the string surface, positive towards +s of the branch [m/s].</summary>
        public double InnerWallVelocity;

        /// <summary>Flow area of the cross-section, π(D_o² − D_i²)/4 [m²].</summary>
        public double FlowArea;
    }
}
