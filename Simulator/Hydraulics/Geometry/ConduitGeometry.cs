using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry
{
    /// <summary>
    /// Geometry of one conduit branch: a constant cross-section (pipe or concentric annulus) along a flow path
    /// whose true vertical depth z(s) may vary. Area changes are not part of a conduit; they happen at the
    /// series nodes between conduits, so the area term of s₁ (eq. 31) vanishes inside a conduit.
    /// </summary>
    /// <remarks>
    /// Short, regularly spaced restrictions such as tool joints are not resolved by the grid. They enter as a
    /// distributed minor loss K_d·ρ·u|u|/2 per unit volume, with K_d the sum of the loss coefficients of the
    /// restrictions per metre (stage 2 of the integration plan), referred to the velocity of this cross-section.
    /// </remarks>
    public sealed class ConduitGeometry
    {
        /// <summary>Conduit of constant cross-section along a flow path.</summary>
        /// <param name="path">Abscissa from the inlet (s = 0) to the outlet (s = L) and z(s).</param>
        /// <param name="crossSection">Pipe or annulus.</param>
        /// <param name="outerDiameter">Pipe inner diameter, or hole or casing inner diameter [m].</param>
        /// <param name="innerDiameter">0 for a pipe; string outer diameter for an annulus [m].</param>
        /// <param name="roughness">Wall roughness [m].</param>
        /// <param name="distributedLossCoefficient">K_d ≥ 0, minor-loss coefficients per metre, for example tool joints [1/m].</param>
        public ConduitGeometry(FlowPath path, FlowGeometry crossSection, double outerDiameter, double innerDiameter, double roughness, double distributedLossCoefficient = 0.0)
        {
            // Validate the data: a path of positive length, a positive and finite outer diameter, no inner
            // diameter for a pipe, 0 < D_i < D_o for an annulus, and a non-negative, finite roughness and K_d
            Path = path ?? throw new ArgumentNullException(nameof(path));
            if (!(path.Length > 0.0))
                throw new ArgumentOutOfRangeException(nameof(path), "A conduit must have a positive length.");
            if (!(outerDiameter > 0.0) || double.IsInfinity(outerDiameter))
                throw new ArgumentOutOfRangeException(nameof(outerDiameter), "The outer diameter must be positive and finite.");
            if (crossSection == FlowGeometry.Pipe && innerDiameter != 0.0)
                throw new ArgumentOutOfRangeException(nameof(innerDiameter), "A pipe has no inner diameter.");
            if (crossSection == FlowGeometry.Annulus && (!(innerDiameter > 0.0) || !(innerDiameter < outerDiameter)))
                throw new ArgumentOutOfRangeException(nameof(innerDiameter), "The inner diameter of an annulus must lie strictly between 0 and the outer diameter.");
            if (!(roughness >= 0.0) || double.IsInfinity(roughness))
                throw new ArgumentOutOfRangeException(nameof(roughness), "The roughness must be non-negative and finite.");
            if (!(distributedLossCoefficient >= 0.0) || double.IsInfinity(distributedLossCoefficient))
                throw new ArgumentOutOfRangeException(nameof(distributedLossCoefficient), "The distributed loss coefficient must be non-negative and finite.");

            CrossSection = crossSection;
            OuterDiameter = outerDiameter;
            InnerDiameter = innerDiameter;
            Roughness = roughness;
            DistributedLossCoefficient = distributedLossCoefficient;
            // Derived cross-section: A = π(D_o² − D_i²)/4, the wetted perimeters πD_o and πD_i of the two walls,
            // and D_h = 4A/(P_o + P_i), which simplifies to D_o − D_i (D_o for a pipe)
            Area = 0.25 * Math.PI * (outerDiameter * outerDiameter - innerDiameter * innerDiameter);
            OuterPerimeter = Math.PI * outerDiameter;
            InnerPerimeter = Math.PI * innerDiameter;
            HydraulicDiameter = outerDiameter - innerDiameter;
        }

        /// <summary>Circular pipe of inner diameter <paramref name="diameter"/> [m].</summary>
        public static ConduitGeometry Pipe(FlowPath path, double diameter, double roughness, double distributedLossCoefficient = 0.0) =>
            new(path, FlowGeometry.Pipe, diameter, 0.0, roughness, distributedLossCoefficient);

        /// <summary>Concentric annulus between diameters <paramref name="innerDiameter"/> and <paramref name="outerDiameter"/> [m].</summary>
        public static ConduitGeometry Annulus(FlowPath path, double outerDiameter, double innerDiameter, double roughness, double distributedLossCoefficient = 0.0) =>
            new(path, FlowGeometry.Annulus, outerDiameter, innerDiameter, roughness, distributedLossCoefficient);

        // Lets one code path build the conduits of both flow paths: the string interior, and the casing above the
        // top of the string, have no inner wall and become pipes
        /// <summary>A pipe when <paramref name="innerDiameter"/> is zero, otherwise an annulus.</summary>
        public static ConduitGeometry PipeOrAnnulus(FlowPath path, double outerDiameter, double innerDiameter, double roughness, double distributedLossCoefficient = 0.0) =>
            innerDiameter > 0.0
                ? Annulus(path, outerDiameter, innerDiameter, roughness, distributedLossCoefficient)
                : Pipe(path, outerDiameter, roughness, distributedLossCoefficient);

        /// <summary>Abscissa and true vertical depth along the conduit.</summary>
        public FlowPath Path { get; }

        /// <summary>L [m].</summary>
        public double Length => Path.Length;

        /// <summary>Pipe or concentric annulus; selects the wall-friction law.</summary>
        public FlowGeometry CrossSection { get; }

        /// <summary>Pipe inner diameter, or hole or casing inner diameter [m].</summary>
        public double OuterDiameter { get; }

        /// <summary>0 for a pipe; string outer diameter for an annulus [m].</summary>
        public double InnerDiameter { get; }

        /// <summary>Wall roughness [m].</summary>
        public double Roughness { get; }

        /// <summary>K_d, minor-loss coefficients per metre [1/m]; the loss per unit volume is K_d·ρ·u|u|/2.</summary>
        public double DistributedLossCoefficient { get; }

        /// <summary>Flow area A [m²].</summary>
        public double Area { get; }

        /// <summary>Wetted perimeter of the outer wall P_o [m].</summary>
        public double OuterPerimeter { get; }

        /// <summary>Wetted perimeter of the inner wall P_i [m]; 0 for a pipe.</summary>
        public double InnerPerimeter { get; }

        /// <summary>D_h = 4A/(P_o + P_i) = D_o − D_i [m].</summary>
        public double HydraulicDiameter { get; }
    }
}
