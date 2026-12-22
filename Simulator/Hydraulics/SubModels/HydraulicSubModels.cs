using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels
{
    /// <summary>
    /// The closure laws selected for a hydraulic branch (section 4.4 of the integration plan). The solver
    /// sees these interfaces only. Tests build the container by hand; <see cref="HydraulicSubModelFactory"/>
    /// builds it from the simulation configuration (stage 5).
    /// </summary>
    public sealed class HydraulicSubModels
    {
        /// <summary>Liquid equation of state ρ(p, T).</summary>
        public required ILiquidPvtModel LiquidPvt { get; init; }

        /// <summary>Sound speed from the PVT state.</summary>
        public required ISoundSpeedModel SoundSpeed { get; init; }

        /// <summary>Rheology at the local pressure and temperature.</summary>
        public required IRheologyProvider Rheology { get; init; }

        /// <summary>Wall friction of pipe sections.</summary>
        public required IWallFrictionModel PipeFriction { get; init; }

        /// <summary>Wall friction of annular sections.</summary>
        public required IWallFrictionModel AnnulusFriction { get; init; }

        /// <summary>
        /// Temperature field: the temperature of the fluid while <see cref="HeatTransfer"/> is null (a prescribed field, stages
        /// 2 to 11); with a transient temperature, the undisturbed temperature of the rock, which is also the initial
        /// temperature of the fluid.
        /// </summary>
        public required IThermalModel Thermal { get; init; }

        /// <summary>
        /// The transient temperature of stage 12 (derivation note D5): the temperature becomes a state of the conduits,
        /// carried with the flow and exchanging heat with the pipe, the annulus and the rock. Null (the default) keeps the
        /// prescribed field of <see cref="Thermal"/>, and the solver then runs no thermal code at all.
        /// </summary>
        public HeatTransferSettings? HeatTransfer { get; init; }

        /// <summary>
        /// Correction of the annular friction for the eccentricity and the rotation of the string (stage 7). It acts on
        /// the wellbore annulus of a moving string, whose position and rotation come from the mechanics (OneWay coupling).
        /// Defaults to <see cref="NoAnnularCorrection"/>.
        /// </summary>
        public IAnnularFlowCorrection AnnularCorrection { get; init; } = NoAnnularCorrection.Instance;

        /// <summary>
        /// Gel strength of the drilling fluid, which adds to its yield stress. Null (the default): the mud does not gel. It acts
        /// only where the friction laws hold a yield stress (<see cref="GeneralizedNewtonianWallFriction.HoldsYieldStress"/>).
        /// </summary>
        public GelSettings? Gel { get; init; }

        /// <summary>
        /// Vapour pressure of the liquid [Pa], the floor of the pressure: below it the liquid column separates
        /// and a vapour cavity forms (discrete vapour cavity model, see <c>ConduitBranch</c>).
        /// Defaults to <see cref="HydraulicConventions.DefaultVapourPressure"/>, water at 20 °C.
        /// </summary>
        public double VapourPressure { get; init; } = HydraulicConventions.DefaultVapourPressure;

        /// <summary>
        /// Fluids other than the drilling fluid that the well can hold (stage 11): pills, spacers, a new mud. Empty by
        /// default, and the solver then carries no composition at all.
        /// </summary>
        public IReadOnlyList<HydraulicFluid> AdditionalFluids { get; init; } = Array.Empty<HydraulicFluid>();

        private FluidSet? fluids;

        /// <summary>
        /// The fluids of the simulation (stage 11): fluid 0 is the drilling fluid of <see cref="LiquidPvt"/> and
        /// <see cref="Rheology"/>, then <see cref="AdditionalFluids"/>. Built once, so that every branch shares it.
        /// </summary>
        public FluidSet Fluids => fluids ??= new FluidSet(new[] { new HydraulicFluid("drilling fluid", LiquidPvt, Rheology) }.Concat(AdditionalFluids).ToList());

        /// <summary>The friction law that applies to a cross-section.</summary>
        public IWallFrictionModel FrictionFor(FlowGeometry geometry) =>
            // Annular sections take the annulus law; pipes take the pipe law
            geometry == FlowGeometry.Annulus ? AnnulusFriction : PipeFriction;
    }
}
