using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// The jump of a friction force where a fluid with a yield stress sticks: the force goes from −<see cref="Magnitude"/>
    /// to +<see cref="Magnitude"/> as the mean velocity passes <see cref="Velocity"/>.
    /// </summary>
    /// <param name="Magnitude">Yield force per unit volume, τ_y·P/A = 4τ_y/D_h without a correction, ≥ 0 [N/m³].</param>
    /// <param name="Velocity">Mean velocity at which the fluid sticks [m/s].</param>
    public readonly record struct YieldForce(double Magnitude, double Velocity)
    {
        /// <summary>Yield force per unit yield stress, P/A with the correction of the piece [1/m]: a gel of τ_g adds τ_g times this.</summary>
        public double PerStress { get; init; }

        /// <summary>The part of the friction force that is the yield force, when the fluid slips at a velocity [N/m³].</summary>
        public double At(double velocity) => Magnitude * Math.Sign(velocity - Velocity);
    }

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
        public static double Force(IWallFrictionModel friction, ConduitGeometry geometry, double velocity, double density, IRheologyModel rheology) =>
            Force(friction, geometry, velocity, density, rheology, out _);

        /// <summary>
        /// F_w as <see cref="Force(IWallFrictionModel, ConduitGeometry, double, double, IRheologyModel)"/>, and the jump that a
        /// yield stress gives it at rest.
        /// </summary>
        /// <param name="friction">Wall-friction law of the cross-section.</param>
        /// <param name="geometry">Cross-section.</param>
        /// <param name="velocity">Mean fluid velocity, positive towards +s [m/s].</param>
        /// <param name="density">Fluid density [kg/m³].</param>
        /// <param name="rheology">Rheology at the local pressure and temperature.</param>
        /// <param name="yield">The jump of F_w; its magnitude is 0 without a yield stress.</param>
        public static double Force(IWallFrictionModel friction, ConduitGeometry geometry, double velocity, double density, IRheologyModel rheology, out YieldForce yield)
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
            yield = new YieldForce(stresses.YieldStress * (geometry.InnerPerimeter + geometry.OuterPerimeter) / geometry.Area, stresses.YieldVelocity)
            {
                PerStress = (geometry.InnerPerimeter + geometry.OuterPerimeter) / geometry.Area
            };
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
        public static double Force(in FrictionSegment segment, IWallFrictionModel friction, double velocity, double density, IRheologyModel rheology) =>
            Force(segment, friction, NoAnnularCorrection.Instance, velocity, density, rheology, out _);

        /// <summary>
        /// F_w of one piece of an interval, as <see cref="Force(in FrictionSegment, IWallFrictionModel, double, double, IRheologyModel)"/>,
        /// with the annular wall stresses multiplied by the factor of <paramref name="correction"/> for the eccentricity and
        /// the rotation of the string in the piece (stage 7, thesis eq. 24 and 29). The distributed minor losses are not
        /// corrected. A centred, non-rotating piece, a pipe piece and a piece without flow keep the uncorrected force.
        /// </summary>
        /// <param name="segment">Cross-section, loss coefficient, and velocity, eccentricity and rotation of the string in the piece.</param>
        /// <param name="friction">Wall-friction law of that cross-section.</param>
        /// <param name="correction">Correction of the annular friction.</param>
        /// <param name="velocity">Mean fluid velocity in the piece, positive towards +s [m/s].</param>
        /// <param name="density">Fluid density [kg/m³].</param>
        /// <param name="rheology">Rheology at the local pressure and temperature.</param>
        /// <param name="applied">The correction applied, <see cref="AnnularCorrection.Neutral"/> where none was.</param>
        public static double Force(in FrictionSegment segment, IWallFrictionModel friction, IAnnularFlowCorrection correction, double velocity, double density,
            IRheologyModel rheology, out AnnularCorrection applied) =>
            Force(segment, friction, correction, velocity, density, rheology, out applied, out _);

        /// <summary>
        /// F_w as the overload without <paramref name="yield"/>, and the jump that a yield stress gives it, with the same
        /// correction as the rest of the wall stress.
        /// </summary>
        /// <param name="segment">Cross-section, loss coefficient, and velocity, eccentricity and rotation of the string in the piece.</param>
        /// <param name="friction">Wall-friction law of that cross-section.</param>
        /// <param name="correction">Correction of the annular friction.</param>
        /// <param name="velocity">Mean fluid velocity in the piece, positive towards +s [m/s].</param>
        /// <param name="density">Fluid density [kg/m³].</param>
        /// <param name="rheology">Rheology at the local pressure and temperature.</param>
        /// <param name="applied">The correction applied, <see cref="AnnularCorrection.Neutral"/> where none was.</param>
        /// <param name="yield">The jump of F_w; its magnitude is 0 without a yield stress.</param>
        public static double Force(in FrictionSegment segment, IWallFrictionModel friction, IAnnularFlowCorrection correction, double velocity, double density,
            IRheologyModel rheology, out AnnularCorrection applied, out YieldForce yield)
        {
            WallShearStresses stresses = Stresses(segment, friction, correction, velocity, density, rheology, out double inner, out applied);
            // Shear force on the two wetted perimeters per unit flow area, plus the distributed minor losses
            double area = 0.25 * Math.PI * (segment.OuterDiameter * segment.OuterDiameter - inner * inner);
            double wall = (stresses.InnerWall * Math.PI * inner + stresses.OuterWall * Math.PI * segment.OuterDiameter) / area;
            wall *= applied.Factor;
            yield = new YieldForce(applied.Factor * stresses.YieldStress * Math.PI * (inner + segment.OuterDiameter) / area, stresses.YieldVelocity)
            {
                PerStress = applied.Factor * Math.PI * (inner + segment.OuterDiameter) / area
            };
            return wall + 0.5 * segment.LossCoefficient * density * velocity * Math.Abs(velocity);
        }

        /// <summary>
        /// Wall shear stresses of one piece of an interval, as <see cref="Force(in FrictionSegment, IWallFrictionModel, IAnnularFlowCorrection, double, double, IRheologyModel, out AnnularCorrection)"/>
        /// uses them, with the factor of the correction applied to both: τ_i on the string surface (zero in a pipe piece)
        /// and τ_o on the casing or hole, positive when they drag the fluid towards −s [Pa]. The string feels −τ_i
        /// (stage 8, note D3 section 3.1). The distributed minor losses are not in them.
        /// </summary>
        /// <param name="segment">Cross-section and velocity, eccentricity and rotation of the string in the piece.</param>
        /// <param name="friction">Wall-friction law of that cross-section.</param>
        /// <param name="correction">Correction of the annular friction.</param>
        /// <param name="velocity">Mean fluid velocity in the piece, positive towards +s [m/s].</param>
        /// <param name="density">Fluid density [kg/m³].</param>
        /// <param name="rheology">Rheology at the local pressure and temperature.</param>
        /// <param name="yieldShare">
        /// Share of the yield stress that acts, in [−1, 1], where the fluid may stick (<see cref="ConduitBranch.YieldShareAt"/>);
        /// null for a fluid that slips, whose share is the sign of its velocity relative to the walls.
        /// </param>
        /// <param name="gelStrength">Gel strength, which acts with the same share where the fluid has a yield stress [Pa].</param>
        public static (double InnerWall, double OuterWall) WallStresses(in FrictionSegment segment, IWallFrictionModel friction, IAnnularFlowCorrection correction,
            double velocity, double density, IRheologyModel rheology, double? yieldShare = null, double gelStrength = 0.0)
        {
            WallShearStresses stresses = Stresses(segment, friction, correction, velocity, density, rheology, out double diameter, out AnnularCorrection applied);
            if ((yieldShare != null || gelStrength > 0.0) && stresses.YieldStress > 0.0)
            {
                int slipping = Math.Sign(velocity - stresses.YieldVelocity);
                double share = yieldShare ?? slipping;
                double change = (share - slipping) * stresses.YieldStress + share * gelStrength;
                return ((diameter > 0.0 ? stresses.InnerWall + change : 0.0) * applied.Factor, (stresses.OuterWall + change) * applied.Factor);
            }
            return (stresses.InnerWall * applied.Factor, stresses.OuterWall * applied.Factor);
        }

        /// <summary>
        /// The uncorrected wall stresses of a piece and the correction that applies to them (stage 7): neutral for a
        /// centred, non-rotating piece, a pipe piece or without a correction.
        /// </summary>
        private static WallShearStresses Stresses(in FrictionSegment segment, IWallFrictionModel friction, IAnnularFlowCorrection correction, double velocity,
            double density, IRheologyModel rheology, out double inner, out AnnularCorrection applied)
        {
            // An annulus needs an inner wall; a piece without string is a pipe of the hole diameter
            bool annulus = segment.CrossSection == FlowGeometry.Annulus && segment.InnerDiameter > 0.0;
            inner = annulus ? segment.InnerDiameter : 0.0;
            // The correction acts on an annulus with an off-centre or rotating string
            bool corrected = annulus && (segment.Eccentricity > 0.0 || segment.AngularVelocity != 0.0) && correction is not NoAnnularCorrection;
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
                Rheology = rheology,
                FlowParametersRequested = corrected
            });
            applied = AnnularCorrection.Neutral;
            if (corrected)
            {
                // C_rot·C_ecc on both wall stresses, from the flow parameters the friction law computed them with. The
                // stresses keep their concentric split between the two walls
                applied = correction.Evaluate(new AnnularFlowContext
                {
                    Eccentricity = segment.Eccentricity,
                    AngularVelocity = segment.AngularVelocity,
                    InnerDiameter = inner,
                    OuterDiameter = segment.OuterDiameter,
                    Density = density,
                    ReynoldsNumber = stresses.ReynoldsNumber,
                    FlowBehaviourIndex = stresses.FlowBehaviourIndex,
                    TurbulenceWeight = stresses.TurbulenceWeight,
                    ApparentViscosity = stresses.ApparentViscosity
                });
            }
            return stresses;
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

        /// <summary>
        /// Eccentricity of the string, r/((D_o − D_i)/2) with r the offset of its axis from the hole axis, in [0, 1]
        /// (stage 7); 0 for a centred string or a pipe piece.
        /// </summary>
        public double Eccentricity;

        /// <summary>Angular velocity of the string surface [rad/s] (stage 7); 0 for a pipe piece.</summary>
        public double AngularVelocity;

        /// <summary>Flow area of the cross-section, π(D_o² − D_i²)/4 [m²].</summary>
        public double FlowArea;
    }
}
