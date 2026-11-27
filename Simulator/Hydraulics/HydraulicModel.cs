using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics
{
    /// <summary>
    /// The transient hydraulic model as <see cref="Solver"/> uses it (stage 5 of the integration plan): the
    /// U-tube of the well, built from the initial configuration, driven by flow-rate and back-pressure set
    /// points, and advanced over each outer step of the simulator. In coupling mode
    /// <see cref="HydraulicCouplingMode.Uncoupled"/> nothing is exchanged with the mechanics.
    /// </summary>
    /// <remarks>
    /// Conventions (section 3.3 of the plan, <see cref="HydraulicConventions"/>): pressures are absolute; flow
    /// rates are volumetric at pump-suction conditions (atmospheric pressure, mud inlet temperature); SPP is the
    /// pressure at the top of the string until surface lines are modelled; the annulus outlet is at MD 0 on the
    /// trajectory datum, at the wellhead pressure plus the back pressure; BHP is the annulus pressure at the
    /// bit; ECD = (p − p_atm)/(g·TVD).
    /// </remarks>
    public sealed class HydraulicModel
    {
        private readonly RampedBoundaryCondition pump;
        private readonly RampedBoundaryCondition outlet;
        private readonly double wellheadPressure;
        private readonly double suctionDensity;
        private readonly Func<double, double> verticalDepthAt;

        /// <param name="configuration">Simulation configuration: drill string, fluid, depths, hydraulic options and the first set point.</param>
        /// <param name="trajectory">Trajectory, for the TVD at any MD.</param>
        /// <param name="wellbore">Casing and hole sizes.</param>
        public HydraulicModel(Configuration configuration, SimulatorTrajectory trajectory, SimulatorWellbore wellbore)
        {
            ArgumentNullException.ThrowIfNull(configuration);
            ArgumentNullException.ThrowIfNull(trajectory);
            ArgumentNullException.ThrowIfNull(wellbore);
            if (configuration.HydraulicCouplingMode is HydraulicCouplingMode.OneWay or HydraulicCouplingMode.TwoWay)
                throw new NotSupportedException($"Hydraulic coupling mode {configuration.HydraulicCouplingMode} comes with stages 6 to 9 of the integration plan; use Off or Uncoupled.");
            if (!(configuration.TimeStep > 0.0))
                throw new ArgumentException("The outer time step must be positive.", nameof(configuration));
            if (!(configuration.HydraulicPumpRampTime >= 0.0))
                throw new ArgumentException("The pump ramp time must be non-negative.", nameof(configuration));
            if (!(configuration.HydraulicGridLength >= 0.0))
                throw new ArgumentException("The hydraulic grid length must be non-negative (0 derives it from the time step).", nameof(configuration));

            SubModels = HydraulicSubModelFactory.Create(configuration);
            verticalDepthAt = trajectory.VerticalDepthAt;
            suctionDensity = SubModels.LiquidPvt.Density(HydraulicConventions.AtmosphericPressure, configuration.FluidTemperature);
            wellheadPressure = configuration.WellheadPressure > 0.0 ? configuration.WellheadPressure : HydraulicConventions.AtmosphericPressure;
            double initialMassRate = suctionDensity * configuration.FlowRate;
            pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, initialMassRate, configuration.HydraulicPumpRampTime);
            outlet = new RampedBoundaryCondition(HydraulicBoundaryKind.Pressure, OutletPressure(configuration.SurfaceBackPressure), configuration.HydraulicPumpRampTime);

            StringGeometry = DrillStringHydraulicGeometry.FromDrillString(configuration.DrillString, configuration.BitDepth, configuration.TopOfStringPosition);
            // The mud in the annulus reaches the wellhead at MD 0 on the trajectory datum (section 3.3 of the plan).
            // When the top of the modelled string lies deeper, the annulus above it holds no string.
            Annulus = AnnulusHydraulicGeometry.Build(StringGeometry, wellbore.HoleDiameterAt, wellbore.SectionBottomDepths, 0.0);

            // Grid from the outer step; finer, with sub-steps, when a largest grid length is configured
            Circulation = Build(configuration, wellbore, configuration.TimeStep);
            double spacing = Circulation.Network.Branches.Max(branch => branch.IntervalLength);
            if (configuration.HydraulicGridLength > 0.0 && spacing > configuration.HydraulicGridLength)
            {
                int subSteps = (int)Math.Ceiling(spacing / configuration.HydraulicGridLength);
                Circulation = Build(configuration, wellbore, configuration.TimeStep / subSteps);
            }
            Circulation.InitializeSteadyState(initialMassRate, 0.0);
        }

        /// <summary>Closure laws.</summary>
        public HydraulicSubModels SubModels { get; }

        /// <summary>Hydraulic geometry of the string.</summary>
        public DrillStringHydraulicGeometry StringGeometry { get; }

        /// <summary>Annular sections from the bit to the wellhead.</summary>
        public IReadOnlyList<AnnularSection> Annulus { get; }

        /// <summary>The network of the well.</summary>
        public CirculationSystem Circulation { get; }

        /// <summary>Time of the hydraulic state [s].</summary>
        public double Time => Circulation.Network.Time;

        /// <summary>Density of the mud at pump-suction conditions, which converts volumetric set points [kg/m³].</summary>
        public double SuctionDensity => suctionDensity;

        /// <summary>Pressure at the top of the string, the SPP until surface lines are modelled [Pa, absolute].</summary>
        public double TopOfStringPressure => Circulation.PumpNode.Pressure;

        /// <summary>Annulus pressure at the bit [Pa, absolute].</summary>
        public double BottomholePressure => Circulation.BitOutletNode.Pressure;

        /// <summary>Equivalent circulating density at the bit [kg/m³]; NaN above 10 m TVD.</summary>
        public double EquivalentCirculatingDensityAtBit => HydraulicConventions.EquivalentCirculatingDensity(BottomholePressure, verticalDepthAt(Circulation.BitDepth));

        /// <summary>Pump rate at pump-suction conditions [m³/s].</summary>
        public double FlowRateIn => Circulation.PumpNode.ExternalMassRate / suctionDensity;

        /// <summary>Returns at the annulus outlet, at pump-suction conditions [m³/s].</summary>
        public double FlowRateOut => -Circulation.OutletNode.ExternalMassRate / suctionDensity;

        /// <summary>Pressure drop across the bit nozzles [Pa].</summary>
        public double BitPressureDrop => Circulation.BitInletNode.Pressure - Circulation.BitOutletNode.Pressure;

        /// <summary>Returned minus pumped volume since the start, at pump-suction conditions [m³]: the pit gain.</summary>
        public double PitVolumeChange => (-Circulation.OutletNode.CumulativeExternalMass - Circulation.PumpNode.CumulativeExternalMass) / suctionDensity;

        /// <summary>Total volume of the vapour cavities, where the liquid column has separated [m³].</summary>
        public double SeparatedVolume => Circulation.Network.Branches.Sum(b => b.CavityVolume) + Circulation.Network.Nodes.Sum(n => n.CavityVolume);

        /// <summary>Message of the failure that stopped the model, null while it runs.</summary>
        public string? FailureMessage { get; private set; }

        /// <summary>True when the model has stopped after a failure; its outputs keep their last values.</summary>
        public bool HasFailed => FailureMessage != null;

        /// <summary>Applies the set points from now on, through the ramps.</summary>
        /// <param name="flowRate">Pump rate at pump-suction conditions [m³/s].</param>
        /// <param name="surfaceBackPressure">Back pressure at the annulus outlet, above the wellhead pressure [Pa].</param>
        public void SetBoundaryConditions(double flowRate, double surfaceBackPressure)
        {
            if (!double.IsFinite(flowRate) || !double.IsFinite(surfaceBackPressure))
                throw new ArgumentOutOfRangeException(nameof(flowRate), "The set points must be finite.");
            pump.SetTarget(suctionDensity * flowRate, Time);
            outlet.SetTarget(OutletPressure(surfaceBackPressure), Time);
        }

        /// <summary>
        /// Advances the hydraulics by one outer step, in sub-steps that respect the CFL condition. A failure of
        /// the hydraulic solver stops the hydraulics only: in coupling mode Uncoupled the mechanics carries on,
        /// and the failure is reported by <see cref="FailureMessage"/>.
        /// </summary>
        /// <param name="duration">Outer step [s].</param>
        public void Advance(double duration)
        {
            if (HasFailed)
                return;
            try
            {
                Circulation.Network.Advance(duration);
            }
            catch (InvalidOperationException exception)
            {
                FailureMessage = $"The hydraulic model stopped at t = {Time:F3} s: {exception.Message}";
            }
        }

        /// <summary>Pressure inside the string at an MD [Pa, absolute].</summary>
        public double StringPressureAt(double measuredDepth) => Circulation.StringPressureAt(measuredDepth);

        /// <summary>Pressure in the annulus at an MD [Pa, absolute].</summary>
        public double AnnulusPressureAt(double measuredDepth) => Circulation.AnnulusPressureAt(measuredDepth);

        /// <summary>Equivalent circulating density in the annulus at an MD [kg/m³]; NaN above 10 m TVD.</summary>
        public double AnnulusEquivalentCirculatingDensityAt(double measuredDepth) =>
            HydraulicConventions.EquivalentCirculatingDensity(AnnulusPressureAt(measuredDepth), verticalDepthAt(Math.Max(measuredDepth, 0.0)));

        /// <summary>Velocity inside the string at an MD, positive downwards [m/s].</summary>
        public double StringVelocityAt(double measuredDepth) => Circulation.StringVelocityAt(measuredDepth);

        /// <summary>Velocity in the annulus at an MD, positive upwards [m/s].</summary>
        public double AnnulusVelocityAt(double measuredDepth) => Circulation.AnnulusVelocityAt(measuredDepth);

        /// <summary>Density inside the string at an MD [kg/m³].</summary>
        public double StringDensityAt(double measuredDepth) => Circulation.StringDensityAt(measuredDepth);

        /// <summary>Density in the annulus at an MD [kg/m³].</summary>
        public double AnnulusDensityAt(double measuredDepth) => Circulation.AnnulusDensityAt(measuredDepth);

        private double OutletPressure(double surfaceBackPressure) => Math.Max(wellheadPressure + surfaceBackPressure, HydraulicConventions.DefaultVapourPressure);

        private CirculationSystem Build(Configuration configuration, SimulatorWellbore wellbore, double timeStep) =>
            CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = StringGeometry,
                Annulus = Annulus,
                HoleDepth = Math.Max(configuration.HoleDepth, configuration.BitDepth),
                HoleDiameterAt = wellbore.HoleDiameterAt,
                VerticalDepthAt = verticalDepthAt,
                SubModels = SubModels,
                Grid = new HydraulicGridSettings { TimeStep = timeStep },
                Pump = pump,
                Outlet = outlet,
                BitDischargeCoefficient = configuration.BitNozzleDischargeCoefficient
            });
    }
}
