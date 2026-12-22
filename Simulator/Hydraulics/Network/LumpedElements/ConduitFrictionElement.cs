using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// A short passage lumped into a resistance: the steady wall friction of its cross-section over its
    /// length, R(ṁ) = L·F_w(ṁ/(ρA)), through the same wall-friction law and rheology as the conduits. Used
    /// for drill-string components and annular sections too short to be conduits (section 3.5 of the plan),
    /// when no pressure-loss constants are given.
    /// </summary>
    /// <remarks>
    /// Only the resistance is kept. The storage of the passage, its volume A·L, is given to the nodes at its
    /// ends; its inertance (∫ds/A)·dṁ/dt is neglected, which the compact criterion of section 3.5 allows.
    /// </remarks>
    public sealed class ConduitFrictionElement : ResistanceElement
    {
        // Wall-friction law and rheology provider, the same as those of the conduits with this cross-section
        private readonly IWallFrictionModel friction;
        private readonly IRheologyProvider rheology;

        /// <param name="crossSection">Pipe or annulus.</param>
        /// <param name="outerDiameter">Pipe inner diameter, or hole or casing inner diameter [m].</param>
        /// <param name="innerDiameter">0 for a pipe; string outer diameter for an annulus [m].</param>
        /// <param name="length">L &gt; 0 [m].</param>
        /// <param name="roughness">Wall roughness [m].</param>
        /// <param name="friction">Wall-friction law of the cross-section.</param>
        /// <param name="rheology">Rheology provider.</param>
        /// <param name="distributedLossCoefficient">K_d, minor-loss coefficients per metre [1/m].</param>
        public ConduitFrictionElement(FlowGeometry crossSection, double outerDiameter, double innerDiameter, double length, double roughness,
            IWallFrictionModel friction, IRheologyProvider rheology, double distributedLossCoefficient = 0.0)
        {
            if (!(length > 0.0) || double.IsInfinity(length))
                throw new ArgumentOutOfRangeException(nameof(length), "The length must be positive and finite.");
            // Cross-section on a path of length L. The path only provides the length: its depth profile (z = 0
            // everywhere) never enters the friction, and the link adds the hydrostatic head of the element
            Geometry = new ConduitGeometry(new FlowPath(length, _ => 0.0), crossSection, outerDiameter, innerDiameter, roughness, distributedLossCoefficient);
            this.friction = friction ?? throw new ArgumentNullException(nameof(friction));
            this.rheology = rheology ?? throw new ArgumentNullException(nameof(rheology));
        }

        /// <summary>Cross-section and length of the passage.</summary>
        public ConduitGeometry Geometry { get; }

        /// <summary>L [m].</summary>
        public double Length => Geometry.Length;

        // The fluid volume of the passage, A·L [m³], which the network gives as storage to its end nodes
        /// <inheritdoc/>
        public override double StorageVolume => Geometry.Area * Geometry.Length;

        /// <inheritdoc/>
        public override ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context)
        {
            if (!(context.Density > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "The density must be positive.");
            // Rheology at the mean of the two end pressures and at the temperature of the fluid in the element
            IRheologyModel local = rheology.At(0.5 * (context.Pressure1 + context.Pressure2), context.Temperature);
            double loss = Loss(massRate, context.Density, local, out _, out _);
            // Central difference, as for the semi-implicit friction of the conduits
            // The step is 10⁻⁶ of |ṁ| plus 10⁻⁶ of the mass rate at 1 mm/s (ρ·A·10⁻³ kg/s), so that it stays
            // non-zero at zero flow
            double delta = 1e-6 * (Math.Abs(massRate) + context.Density * Geometry.Area * 1e-3);
            // Without the jump of a yield stress, which the inverse of the base class treats as a dead band
            double above = Loss(massRate + delta, context.Density, local, out double yieldAbove, out _);
            double below = Loss(massRate - delta, context.Density, local, out double yieldBelow, out _);
            double derivative = ((above - yieldAbove) - (below - yieldBelow)) / (2.0 * delta);
            return new ResistanceLoss(loss, derivative);
        }

        /// <inheritdoc/>
        public override double YieldPressureLoss(in LumpedElementContext context)
        {
            IRheologyModel local = rheology.At(0.5 * (context.Pressure1 + context.Pressure2), context.Temperature);
            if (!(local.YieldStress > 0.0))
                return 0.0;
            Loss(0.0, context.Density, local, out _, out double held);
            return held;
        }

        /// <summary>
        /// R(ṁ) = L·F_w(u) [Pa] at the mean velocity u = ṁ/(ρA), with F_w [N/m³] the friction force per unit
        /// volume of <see cref="ConduitFriction.Force"/> (wall shear stresses plus distributed minor losses).
        /// </summary>
        /// <param name="massRate">ṁ [kg/s].</param>
        /// <param name="density">Fluid density [kg/m³].</param>
        /// <param name="local">Rheology in the passage.</param>
        /// <param name="yield">The part of R(ṁ) that is the yield stress, with the sign of ṁ [Pa].</param>
        /// <param name="held">The largest pressure difference held without flow [Pa].</param>
        private double Loss(double massRate, double density, IRheologyModel local, out double yield, out double held)
        {
            double velocity = massRate / (density * Geometry.Area);
            double force = ConduitFriction.Force(friction, Geometry, velocity, density, local, out YieldForce jump);
            yield = Geometry.Length * jump.At(velocity);
            held = Geometry.Length * jump.Magnitude;
            return Geometry.Length * force;
        }
    }
}
