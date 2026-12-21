using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>Local inputs of a convective heat-transfer law (stage 12).</summary>
    public readonly struct ConvectionContext
    {
        /// <summary>Pipe or annulus.</summary>
        public FlowGeometry Geometry { get; init; }

        /// <summary>Mean velocity of the fluid relative to the walls [m/s]; its sign does not matter.</summary>
        public double BulkVelocity { get; init; }

        /// <summary>Density [kg/m³].</summary>
        public double Density { get; init; }

        /// <summary>Pipe inner diameter, or hole (casing) diameter of an annulus [m].</summary>
        public double OuterDiameter { get; init; }

        /// <summary>Outer diameter of the string in an annulus; 0 for a pipe [m].</summary>
        public double InnerDiameter { get; init; }

        /// <summary>Rheology at the local pressure and temperature, for the apparent viscosity.</summary>
        public IRheologyModel Rheology { get; init; }

        /// <summary>Specific heat capacity c_p [J/(kg·K)].</summary>
        public double SpecificHeatCapacity { get; init; }

        /// <summary>Thermal conductivity k [W/(m·K)].</summary>
        public double ThermalConductivity { get; init; }
    }

    /// <summary>
    /// Film coefficients of forced convection between a flowing liquid and the walls of a pipe or annulus (stage 12 of the
    /// integration plan, derivation note D5 section 3): the heat flux into the fluid through a wall at T_w is
    /// q = h·(T_w − T) per unit wall area.
    /// </summary>
    /// <remarks>
    /// Contract: both coefficients are positive and finite, even for a fluid at rest; they are even in the velocity and
    /// continuous in it. For a pipe the inner-wall coefficient is not used.
    /// </remarks>
    public interface IConvectiveHeatTransferModel
    {
        /// <summary>h on the inner wall (the string surface in an annulus) and on the outer wall (the pipe bore, or the hole) [W/(m²·K)].</summary>
        (double InnerWall, double OuterWall) FilmCoefficients(in ConvectionContext context);
    }
}
