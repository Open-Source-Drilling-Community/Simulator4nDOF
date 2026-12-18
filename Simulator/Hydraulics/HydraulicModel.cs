using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling;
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
    /// <see cref="HydraulicCouplingMode.Uncoupled"/> nothing is exchanged with the mechanics; in mode
    /// <see cref="HydraulicCouplingMode.OneWay"/> (stage 6) the hydraulics follows the motion of the string that
    /// the mechanics computes, and gives nothing back; in mode <see cref="HydraulicCouplingMode.TwoWay"/> (stage 8)
    /// it follows the string in the same way, and its pressures, densities and wall stresses load the string
    /// (<see cref="Coupling.HydraulicToMechanical"/>).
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
        // The two boundary conditions of the U-tube: the pump at the top of the string (a mass rate) and the
        // annulus outlet (an absolute pressure). Both follow the set points through linear ramps; the network
        // holds the same instances and evaluates them at every sub-step.
        private readonly RampedBoundaryCondition pump;
        private readonly RampedBoundaryCondition outlet;
        // Absolute pressure at the wellhead without back pressure [Pa]
        private readonly double wellheadPressure;
        // Density of the mud at pump-suction conditions [kg/m³]: converts the volumetric set points into mass
        // rates, and the mass rates and masses of the network back into volumes for the outputs
        private readonly double suctionDensity;
        // TVD [m] at an MD [m], from the trajectory: hydrostatic heads of the network and ECD of the outputs
        private readonly Func<double, double> verticalDepthAt;
        // Mass in the network at the start [kg], the reference of the inventory balance
        private readonly double initialMass;

        /// <param name="configuration">Simulation configuration: drill string, fluid, depths, hydraulic options and the first set point.</param>
        /// <param name="trajectory">Trajectory, for the TVD at any MD.</param>
        /// <param name="wellbore">Casing and hole sizes.</param>
        /// <param name="kinematics">
        /// State of the mechanics at the start, required in coupling modes OneWay and TwoWay: the string then moves
        /// (stage 6). Ignored in the other modes.
        /// </param>
        public HydraulicModel(Configuration configuration, SimulatorTrajectory trajectory, SimulatorWellbore wellbore, MechanicalToHydraulic? kinematics = null)
        {
            // Check the inputs before building anything: the coupling mode must be a known one, and the time step,
            // the ramp time and the grid length must be usable values
            ArgumentNullException.ThrowIfNull(configuration);
            ArgumentNullException.ThrowIfNull(trajectory);
            ArgumentNullException.ThrowIfNull(wellbore);
            if (!Enum.IsDefined(configuration.HydraulicCouplingMode))
                throw new NotSupportedException($"Unknown hydraulic coupling mode {configuration.HydraulicCouplingMode}.");
            CouplingMode = configuration.HydraulicCouplingMode;
            if (FollowsString && kinematics == null)
                throw new ArgumentException($"Coupling mode {CouplingMode} needs the state of the mechanics at the start.", nameof(kinematics));
            Kinematics = FollowsString ? kinematics : null;
            if (!(configuration.TimeStep > 0.0))
                throw new ArgumentException("The outer time step must be positive.", nameof(configuration));
            if (!(configuration.HydraulicPumpRampTime >= 0.0))
                throw new ArgumentException("The pump ramp time must be non-negative.", nameof(configuration));
            if (!(configuration.HydraulicGridLength >= 0.0))
                throw new ArgumentException("The hydraulic grid length must be non-negative (0 derives it from the time step).", nameof(configuration));

            // Closure laws (liquid PVT, sound speed, rheology, wall friction, temperature field), selected and
            // parameterised from the configuration once, here
            SubModels = HydraulicSubModelFactory.Create(configuration);
            verticalDepthAt = trajectory.VerticalDepthAt;
            // ρ at atmospheric pressure and the mud inlet temperature, the reference of the volumetric rates
            suctionDensity = SubModels.LiquidPvt.Density(HydraulicConventions.AtmosphericPressure, configuration.FluidTemperature);
            // The configured wellhead pressure when one is given, otherwise atmospheric
            wellheadPressure = configuration.WellheadPressure > 0.0 ? configuration.WellheadPressure : HydraulicConventions.AtmosphericPressure;
            // Both boundary conditions start at the first set point: the pump at the mass rate ρ_suction·Q, the
            // outlet at the wellhead pressure plus the back pressure. Later set points are reached over the ramp time.
            double initialMassRate = suctionDensity * configuration.FlowRate;
            pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, initialMassRate, configuration.HydraulicPumpRampTime);
            outlet = new RampedBoundaryCondition(HydraulicBoundaryKind.Pressure, OutletPressure(configuration.SurfaceBackPressure), configuration.HydraulicPumpRampTime);

            // Flow passages inside the string (pipe bodies, tool joints, BHA components, bit nozzles) from the top
            // of the string to the bit, at the initial configuration. In mode OneWay these MDs are the reference
            // positions of the material points of the string, which then move with the mechanics
            StringGeometry = DrillStringHydraulicGeometry.FromDrillString(configuration.DrillString, configuration.BitDepth, configuration.TopOfStringPosition);
            // The mud in the annulus reaches the wellhead at MD 0 on the trajectory datum (section 3.3 of the plan).
            // When the top of the modelled string lies deeper, the annulus above it holds no string.
            Annulus = AnnulusHydraulicGeometry.Build(StringGeometry, wellbore.HoleDiameterAt, wellbore.SectionBottomDepths, 0.0);

            // Grid from the outer step; finer, with sub-steps, when a largest grid length is configured
            // The grid spacing is proportional to the time step, Δs = (c + margin)·Δt/Cr (CFL rule of section 3.5):
            // build once with the outer step and look at the longest grid interval of all branches.
            Circulation = Build(configuration, wellbore, configuration.TimeStep);
            double spacing = Circulation.Network.Branches.Max(branch => branch.IntervalLength);
            if (configuration.HydraulicGridLength > 0.0 && spacing > configuration.HydraulicGridLength)
            {
                // Too coarse: rebuild with the step divided by n = ⌈spacing/length⌉, which makes the grid about n
                // times finer; the network then covers each outer step in about n CFL-limited sub-steps
                int subSteps = (int)Math.Ceiling(spacing / configuration.HydraulicGridLength);
                Circulation = Build(configuration, wellbore, configuration.TimeStep / subSteps);
            }
            // Start at t = 0 in steady circulation at the first pump rate (in hydrostatic balance when it is zero),
            // marched from the outlet pressure down the annulus, across the bit and up the string, so that the
            // simulation does not begin with a start-up transient
            Circulation.InitializeSteadyState(initialMassRate, StartTime);
            initialMass = Circulation.Network.Mass;
        }

        /// <summary>Coupling mode with the mechanics.</summary>
        public HydraulicCouplingMode CouplingMode { get; }

        /// <summary>True when the hydraulics follows the motion of the string: coupling modes OneWay and TwoWay.</summary>
        public bool FollowsString => CouplingMode is HydraulicCouplingMode.OneWay or HydraulicCouplingMode.TwoWay;

        /// <summary>Absolute pressure at the wellhead without back pressure [Pa]: the configured one, atmospheric when none is given.</summary>
        public double WellheadPressure => wellheadPressure;

        /// <summary>State of the mechanics at the start in coupling modes OneWay and TwoWay; null otherwise.</summary>
        private MechanicalToHydraulic? Kinematics { get; }

        /// <summary>Time of the initial state [s]: that of the mechanics in modes OneWay and TwoWay, 0 otherwise.</summary>
        private double StartTime => Kinematics?.Time ?? 0.0;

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
        /// <remarks>The pressure of the pump node, which is the top of the string interior.</remarks>
        public double TopOfStringPressure => Circulation.PumpNode.Pressure;

        /// <summary>Annulus pressure at the bit [Pa, absolute].</summary>
        /// <remarks>The pressure of the bit-outlet node, on the annulus side of the bit nozzles.</remarks>
        public double BottomholePressure => Circulation.BitOutletNode.Pressure;

        /// <summary>Equivalent circulating density at the bit [kg/m³]; NaN above 10 m TVD.</summary>
        /// <remarks>(BHP − p_atm)/(g·TVD), with the TVD of the bit from the trajectory.</remarks>
        public double EquivalentCirculatingDensityAtBit => HydraulicConventions.EquivalentCirculatingDensity(BottomholePressure, verticalDepthAt(Circulation.BottomholeNodeDepth));

        /// <summary>Pump rate at pump-suction conditions [m³/s].</summary>
        /// <remarks>
        /// The external mass rate of the pump node, what the pump injects (positive into the well), divided by
        /// the suction density: the volume the pump displaces per second.
        /// </remarks>
        public double FlowRateIn => Circulation.PumpNode.ExternalMassRate / suctionDensity;

        /// <summary>Returns at the annulus outlet, at pump-suction conditions [m³/s].</summary>
        /// <remarks>
        /// The outlet node holds a prescribed pressure; its external mass rate is what that condition lets into
        /// the well, negative when mud leaves it, so the returns are its opposite.
        /// </remarks>
        public double FlowRateOut => -Circulation.OutletNode.ExternalMassRate / suctionDensity;

        /// <summary>Pressure drop across the bit nozzles [Pa].</summary>
        /// <remarks>Pressure of the string side minus pressure of the annulus side of the bit orifice.</remarks>
        public double BitPressureDrop => Circulation.BitInletNode.Pressure - Circulation.BitOutletNode.Pressure;

        /// <summary>Mass rate through the bit nozzles, positive from the string into the annulus [kg/s].</summary>
        public double BitMassRate => Circulation.BitLink.MassRate;

        /// <summary>Total flow area of the bit nozzles [m²].</summary>
        public double BitNozzleArea => Circulation.BitOrifice.Area;

        /// <summary>Density of the mud above the bit nozzles, at node N1 [kg/m³].</summary>
        public double BitInletDensity => Circulation.BitInletNode.Density;

        /// <summary>Returned minus pumped volume since the start, at pump-suction conditions [m³]: the pit gain.</summary>
        /// <remarks>
        /// The cumulative external masses are the time integrals of the external rates: negative at the outlet
        /// for the returned mass, positive at the pump for the pumped mass. −M_out − M_in is the returned minus
        /// the pumped mass, converted to a volume at the suction density. It rises, for example, with the
        /// flow-back after the pumps stop, and falls while the well takes mud. In coupling mode OneWay, the mud that
        /// fills each new stand at the top of the string is also taken from the pit, with the mud its closed
        /// volume displaces when the stand lies below the outlet (stage 6 step 4).
        /// </remarks>
        public double PitVolumeChange => (-Circulation.OutletNode.CumulativeExternalMass - Circulation.PumpNode.CumulativeExternalMass - Circulation.StringElementMass) / suctionDensity;

        /// <summary>
        /// Residual of the mass balance of the well since the start [kg]: M(t) − M⁰ − ∫(ṁ_pump + ṁ_outlet)dt − Σ ΔM_e
        /// (note D2 section 5). Round-off and the trapezoidal integration in time keep it small; a growing value
        /// points to a mass error of the scheme.
        /// </summary>
        public double InventoryResidual =>
            Circulation.Network.Mass - initialMass - Circulation.PumpNode.CumulativeExternalMass - Circulation.OutletNode.CumulativeExternalMass - Circulation.EventMass;

        /// <summary>Mass in the well [kg].</summary>
        public double Mass => Circulation.Network.Mass;

        /// <summary>Total volume of the vapour cavities, where the liquid column has separated [m³].</summary>
        /// <remarks>Cavities at the interior points of the branches (discrete vapour cavity model) plus those at the nodes.</remarks>
        public double SeparatedVolume => Circulation.Network.Branches.Sum(b => b.CavityVolume) + Circulation.Network.Nodes.Sum(n => n.CavityVolume);

        /// <summary>Message of the failure that stopped the model, null while it runs.</summary>
        public string? FailureMessage { get; private set; }

        /// <summary>True when the model has stopped after a failure; its outputs keep their last values.</summary>
        public bool HasFailed => FailureMessage != null;

        /// <summary>
        /// Warnings of the run so far, one per kind: the inputs of the annular friction correction that lay outside
        /// the ranges its correlations were fitted on (stage 7, decision 2), with the MDs and times where they did.
        /// Empty without a correction.
        /// </summary>
        public IReadOnlyList<string> Warnings => Circulation.CorrectionMonitor.Summaries.Select(summary => summary.Message).ToList();

        /// <summary>Applies the set points from now on, through the ramps.</summary>
        /// <param name="flowRate">Pump rate at pump-suction conditions [m³/s].</param>
        /// <param name="surfaceBackPressure">Back pressure at the annulus outlet, above the wellhead pressure [Pa].</param>
        public void SetBoundaryConditions(double flowRate, double surfaceBackPressure)
        {
            // A NaN or infinite set point would poison the boundary conditions and then the whole state
            if (!double.IsFinite(flowRate) || !double.IsFinite(surfaceBackPressure))
                throw new ArgumentOutOfRangeException(nameof(flowRate), "The set points must be finite.");
            // New targets from the current hydraulic time on: the pump moves to the mass rate ρ_suction·Q, the
            // outlet to the wellhead pressure plus the back pressure. Each ramp starts from the value it has now;
            // a target equal to the current one leaves a ramp in progress untouched, so calling this at every
            // outer step with the same set points changes nothing.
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
            // After a failure the hydraulic state stays frozen at its last values
            if (HasFailed)
                return;
            try
            {
                // The network splits the outer step into sub-steps within the CFL limit and advances the U-tube
                // (branches, nodes, clusters, links) over each of them
                Circulation.Network.Advance(duration);
            }
            catch (InvalidOperationException exception)
            {
                // The solvers report what stops them (no convergence, divergence, a non-positive pressure, a CFL
                // violation) as InvalidOperationException: record it with the time, and stop the hydraulics
                // instead of the whole simulation
                FailureMessage = $"The hydraulic model stopped at t = {Time:F3} s: {exception.Message}";
            }
        }

        /// <summary>
        /// Advances the hydraulics to the state <paramref name="end"/> of the mechanics, following the motion of the
        /// string from the previous state (coupling modes OneWay and TwoWay, note D2 section 6). A failure stops the
        /// hydraulics only, as in <see cref="Advance(double)"/>.
        /// </summary>
        public void Advance(MechanicalToHydraulic end)
        {
            ArgumentNullException.ThrowIfNull(end);
            if (!FollowsString)
                throw new InvalidOperationException("The hydraulics follows the string only in coupling modes OneWay and TwoWay.");
            if (HasFailed)
                return;
            try
            {
                Circulation.Advance(end);
            }
            catch (InvalidOperationException exception)
            {
                FailureMessage = $"The hydraulic model stopped at t = {Time:F3} s: {exception.Message}";
            }
        }

        /// <summary>
        /// The mechanics added <paramref name="addedLength"/> of string at the top (coupling modes OneWay and TwoWay,
        /// stage 6 step 4); <paramref name="state"/> is its state right after the change.
        /// </summary>
        public void AddStringElement(MechanicalToHydraulic state, double addedLength)
        {
            ArgumentNullException.ThrowIfNull(state);
            if (!FollowsString)
                throw new InvalidOperationException("The hydraulics follows the string only in coupling modes OneWay and TwoWay.");
            if (HasFailed)
                return;
            try
            {
                Circulation.AddStringElement(state, addedLength);
            }
            catch (InvalidOperationException exception)
            {
                FailureMessage = $"The hydraulic model stopped at t = {Time:F3} s: {exception.Message}";
            }
        }

        // Profiles along the string and the annulus: each value is interpolated in the branch or lumped element
        // that contains the MD; an MD beyond either end of the path takes the segment at that end.

        /// <summary>Pressure inside the string at an MD [Pa, absolute].</summary>
        public double StringPressureAt(double measuredDepth) => Circulation.StringPressureAt(measuredDepth);

        /// <summary>Pressure in the annulus at an MD [Pa, absolute].</summary>
        public double AnnulusPressureAt(double measuredDepth) => Circulation.AnnulusPressureAt(measuredDepth);

        /// <summary>
        /// Pressure in the annulus around the string at an MD [Pa, absolute], for the loads on the string (stage 8): the
        /// annulus profile down to the grid point of the bottomhole node N2, and below it, down to the bit, the hydrostatic
        /// column of the mud there, where the annulus path, which ends at N2, would hold its last value.
        /// </summary>
        public double AnnulusPressureAlongStringAt(double measuredDepth)
        {
            double bottom = Circulation.BottomholeNodeDepth;
            if (measuredDepth <= bottom)
                return AnnulusPressureAt(measuredDepth);
            return AnnulusPressureAt(bottom) + AnnulusDensityAt(bottom) * Constants.GravitationalAcceleration * (verticalDepthAt(measuredDepth) - verticalDepthAt(bottom));
        }

        /// <summary>Equivalent circulating density in the annulus at an MD [kg/m³]; NaN above 10 m TVD.</summary>
        /// <remarks>
        /// The annulus pressure at the MD over the TVD there. An MD above the datum is looked up at MD 0, where
        /// the trajectory starts; the ECD is NaN there anyway, above 10 m TVD.
        /// </remarks>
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

        /// <summary>
        /// Absolute outlet pressure for a back pressure [Pa]: the wellhead pressure plus the back pressure, never
        /// below the vapour pressure, so that a negative back-pressure set point cannot ask for a non-positive
        /// absolute pressure (which the ramped pressure condition rejects).
        /// </summary>
        private double OutletPressure(double surfaceBackPressure) => Math.Max(wellheadPressure + surfaceBackPressure, HydraulicConventions.DefaultVapourPressure);

        /// <summary>
        /// Builds the U-tube for a time step. The step sets the grid spacing of every conduit, and so also which
        /// short passages are too short for a grid and become lumped elements.
        /// </summary>
        private CirculationSystem Build(Configuration configuration, SimulatorWellbore wellbore, double timeStep) =>
            CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = StringGeometry,
                Annulus = Annulus,
                // Bottom of the open hole below the bit (none when the bit is on bottom); never above the bit
                HoleDepth = Math.Max(configuration.HoleDepth, configuration.BitDepth),
                HoleDiameterAt = wellbore.HoleDiameterAt,
                VerticalDepthAt = verticalDepthAt,
                SubModels = SubModels,
                Grid = new HydraulicGridSettings { TimeStep = timeStep },
                // The same ramped instances that SetBoundaryConditions moves
                Pump = pump,
                Outlet = outlet,
                BitDischargeCoefficient = configuration.BitNozzleDischargeCoefficient,
                // Modes OneWay and TwoWay: the string moves from the state of the mechanics at the start, over a wellbore grid
                // that knows where the hole diameter changes
                Kinematics = Kinematics,
                HoleSectionBottomDepths = wellbore.SectionBottomDepths,
                BitCheckValve = configuration.HydraulicBitFloatValve
            });
    }
}
