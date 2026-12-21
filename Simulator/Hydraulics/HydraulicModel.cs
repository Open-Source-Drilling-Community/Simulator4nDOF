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
        // Stage 10: the back-pressure pump into the top of the annulus, upstream of the MPD choke; null without a choke
        private readonly RampedBoundaryCondition? backPressurePump;
        // Absolute pressure at the wellhead without back pressure [Pa]
        private readonly double wellheadPressure;
        // Density of the mud at pump-suction conditions [kg/m³]: converts the volumetric set points into mass
        // rates, and the mass rates and masses of the network back into volumes for the outputs
        private readonly double suctionDensity;
        // TVD [m] at an MD [m], from the trajectory: hydrostatic heads of the network and ECD of the outputs
        private readonly Func<double, double> verticalDepthAt;
        // Mass in the network at the start [kg], the reference of the inventory balance
        private readonly double initialMass;
        // Stage 11: the density of each fluid at pump-suction conditions [kg/m³] and the mass of each in the network at the start
        // [kg]
        private readonly double[] fluidSuctionDensity;
        private readonly double[] initialFluidMass;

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
            fluidSuctionDensity = Enumerable.Range(0, SubModels.Fluids.Count)
                .Select(k => k == 0 ? suctionDensity : SubModels.Fluids.Pvt(k).Density(HydraulicConventions.AtmosphericPressure, configuration.FluidTemperature))
                .ToArray();
            // The configured wellhead pressure when one is given, otherwise atmospheric
            wellheadPressure = configuration.WellheadPressure > 0.0 ? configuration.WellheadPressure : HydraulicConventions.AtmosphericPressure;
            // Both boundary conditions start at the first set point: the pump at the mass rate ρ_suction·Q, the
            // outlet at the wellhead pressure plus the back pressure. Later set points are reached over the ramp time.
            double initialMassRate = suctionDensity * configuration.FlowRate;
            pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, initialMassRate, configuration.HydraulicPumpRampTime);
            outlet = new RampedBoundaryCondition(HydraulicBoundaryKind.Pressure, OutletPressure(configuration.SurfaceBackPressure), configuration.HydraulicPumpRampTime);
            if (!(configuration.HydraulicChokeArea >= 0.0) || !(configuration.HydraulicBackPressurePumpRate >= 0.0))
                throw new ArgumentException("The choke area and the back-pressure pump rate must be non-negative.", nameof(configuration));
            if (configuration.HydraulicChokeArea > 0.0)
                backPressurePump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, suctionDensity * configuration.HydraulicBackPressurePumpRate, configuration.HydraulicPumpRampTime);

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
            // Mode TwoWay with a mud motor: the rotor turns at its speed in the start state of the mechanics
            if (Circulation.Motor != null)
                Circulation.Motor.RelativeSpeed = Kinematics?.MotorRelativeSpeed ?? 0.0;
            // Start at t = 0 in steady circulation at the first pump rate (in hydrostatic balance when it is zero),
            // marched from the outlet pressure down the annulus, across the bit and up the string, so that the
            // simulation does not begin with a start-up transient
            Circulation.InitializeSteadyState(initialMassRate, StartTime);
            initialMass = Circulation.Network.Mass;
            initialFluidMass = Enumerable.Range(0, FluidCount).Select(k => Circulation.Network.FluidMass(k)).ToArray();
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

        /// <summary>Pressure at the top of the string [Pa, absolute]; also the SPP when no surface lines are modelled.</summary>
        /// <remarks>The pressure of node N0, the top of the string interior.</remarks>
        public double TopOfStringPressure => Circulation.StringTopNode.Pressure;

        /// <summary>Pressure at the pump node [Pa, absolute]: the standpipe pressure upstream of the surface lines when they are modelled (stage 10), otherwise the top of the string.</summary>
        public double StandpipePressure => Circulation.PumpNode.Pressure;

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
        /// <remarks>Stage 11: at the suction density of the fluid pumped.</remarks>
        public double FlowRateIn => Circulation.PumpNode.ExternalMassRate / fluidSuctionDensity[PumpedFluid];

        /// <summary>Returns at the annulus outlet, at pump-suction conditions [m³/s].</summary>
        /// <remarks>
        /// The outlet node holds a prescribed pressure; its external mass rate is what that condition lets into
        /// the well, negative when mud leaves it, so the returns are its opposite. With an MPD choke the outlet node is
        /// downstream of it and also takes what the back-pressure pump injects at the top of the annulus, which is taken
        /// out here: the returns are what leaves the annulus.
        /// </remarks>
        /// <remarks>Stage 11: at the suction density of what leaves the outlet node.</remarks>
        public double FlowRateOut => -(Circulation.OutletNode.ExternalMassRate + (Circulation.BackPressurePumpNode?.ExternalMassRate ?? 0.0)) / SuctionDensityOf(Circulation.OutletNode);

        /// <summary>Pressure at the top of the annulus [Pa, absolute]: upstream of the MPD choke when there is one (stage 10).</summary>
        public double AnnulusOutletPressure => Circulation.AnnulusOutletNode.Pressure;

        /// <summary>Rate of the back-pressure pump at pump-suction conditions [m³/s]; 0 without an MPD choke (stage 10).</summary>
        public double BackPressurePumpRate => (Circulation.BackPressurePumpNode?.ExternalMassRate ?? 0.0) / fluidSuctionDensity[PumpedFluid];

        /// <summary>The MPD choke (stage 10); null without one.</summary>
        public Network.LumpedElements.Choke? Choke => Circulation.ChokeLink?.Element as Network.LumpedElements.Choke;

        /// <summary>
        /// Sets the back-pressure pump rate at pump-suction conditions [m³/s], reached through the ramp from now on (stage
        /// 10); needs an MPD choke.
        /// </summary>
        public void SetBackPressurePumpRate(double flowRate)
        {
            if (backPressurePump == null)
                throw new InvalidOperationException("A back-pressure pump needs an MPD choke.");
            if (!(flowRate >= 0.0) || double.IsInfinity(flowRate))
                throw new ArgumentOutOfRangeException(nameof(flowRate), "The back-pressure pump rate must be non-negative and finite.");
            backPressurePump.SetTarget(fluidSuctionDensity[PumpedFluid] * flowRate, Time);
        }

        /// <summary>Pressure drop across the bit nozzles [Pa].</summary>
        /// <remarks>
        /// Pressure of the string side minus pressure of the annulus side of the bit link, less the pressure drop of the
        /// power section of a mud motor (stage 9), which the link also holds.
        /// </remarks>
        public double BitPressureDrop => Circulation.BitInletNode.Pressure - Circulation.BitOutletNode.Pressure - Circulation.MotorPressureDrop;

        /// <summary>Mass rate through the bit nozzles, positive from the string into the annulus [kg/s]; without the bearing leak of a motor.</summary>
        public double BitMassRate => Circulation.BitNozzleMassRate;

        /// <summary>Mass rate through the mud motor, or through the bit link without one, positive downwards [kg/s].</summary>
        public double MotorMassRate => Circulation.BitLink.MassRate;

        /// <summary>Density of the mud in the motor, as its element sees it over a step [kg/m³]: the mean of N1 and N2.</summary>
        public double MotorDensity => Circulation.BitLink.Density > 0.0 ? Circulation.BitLink.Density : BitInletDensity;

        /// <summary>True when the bit link holds a mud motor (stage 9).</summary>
        public bool HasMotor => Circulation.Motor != null;

        /// <summary>Pressure drop of the power section of the mud motor [Pa]; 0 without one (stage 9).</summary>
        public double MotorPressureDrop => Circulation.MotorPressureDrop;

        /// <summary>
        /// The power section over the next hydraulic steps (stage 9), as the mechanics saw it over its outer step: a linear law
        /// around the mean pressure drop of its torque and the mean flow it took (note D4). Null solves the motor law at
        /// <see cref="MotorRelativeSpeed"/>, as the initial state does.
        /// </summary>
        public Network.LumpedElements.MotorInterfaceLaw? MotorInterface
        {
            get => Circulation.Motor?.Interface;
            set
            {
                if (value is Network.LumpedElements.MotorInterfaceLaw law && !(double.IsFinite(law.MeanPressureDrop) && double.IsFinite(law.FlowRate) && law.Impedance > 0.0 && double.IsFinite(law.Impedance)))
                    throw new ArgumentOutOfRangeException(nameof(value), "The motor interface needs a finite pressure drop and flow and a positive, finite impedance.");
                if (Circulation.Motor != null)
                    Circulation.Motor.Interface = value;
            }
        }

        /// <summary>
        /// Speed of the rotor relative to the stator over the next hydraulic step [rad/s] (stage 9): the coupling sets the mean
        /// speed over the outer step of the mechanics before <see cref="Advance(MechanicalToHydraulic)"/>.
        /// </summary>
        public double MotorRelativeSpeed
        {
            get => Circulation.Motor?.RelativeSpeed ?? 0.0;
            set
            {
                if (!double.IsFinite(value))
                    throw new ArgumentOutOfRangeException(nameof(value), "The rotor speed must be finite.");
                if (Circulation.Motor != null)
                    Circulation.Motor.RelativeSpeed = value;
            }
        }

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
        /// <remarks>The back-pressure pump of an MPD choke also takes its mud from the pit.</remarks>
        /// <remarks>Stage 11: each fluid at its own suction density.</remarks>
        public double PitVolumeChange
        {
            get
            {
                if (FluidCount == 1)
                    return (-Circulation.OutletNode.CumulativeExternalMass - Circulation.PumpNode.CumulativeExternalMass - (Circulation.BackPressurePumpNode?.CumulativeExternalMass ?? 0.0)
                            - Circulation.StringElementMass) / suctionDensity;
                double volume = 0.0;
                for (int k = 0; k < FluidCount; k++)
                    volume += (-Circulation.OutletNode.CumulativeExternalFluidMass(k) - Circulation.PumpNode.CumulativeExternalFluidMass(k)
                               - (Circulation.BackPressurePumpNode?.CumulativeExternalFluidMass(k) ?? 0.0) - Circulation.StringElementFluidMass(k)) / fluidSuctionDensity[k];
                return volume;
            }
        }

        /// <summary>
        /// Residual of the mass balance of the well since the start [kg]: M(t) − M⁰ − ∫(ṁ_pump + ṁ_outlet)dt − Σ ΔM_e
        /// (note D2 section 5). Round-off and the trapezoidal integration in time keep it small; a growing value
        /// points to a mass error of the scheme.
        /// </summary>
        public double InventoryResidual =>
            Circulation.Network.Mass - initialMass - Circulation.PumpNode.CumulativeExternalMass - Circulation.OutletNode.CumulativeExternalMass
            - (Circulation.BackPressurePumpNode?.CumulativeExternalMass ?? 0.0) - Circulation.EventMass;

        /// <summary>Mass in the well [kg].</summary>
        public double Mass => Circulation.Network.Mass;

        // ------------------------------------------------------------------------------------------------
        // Stage 11: several fluids
        // ------------------------------------------------------------------------------------------------

        /// <summary>Number of fluids: the drilling fluid and the additional fluids of the configuration.</summary>
        public int FluidCount => SubModels.Fluids.Count;

        /// <summary>The fluid the pumps take from the pits, 0 for the drilling fluid.</summary>
        public int PumpedFluid { get; private set; }

        /// <summary>Density of fluid <paramref name="fluid"/> at pump-suction conditions [kg/m³].</summary>
        public double FluidSuctionDensity(int fluid) => fluidSuctionDensity[fluid];

        /// <summary>
        /// The pumps take fluid <paramref name="fluid"/> from now on, at the same volumetric set points: the pumped mass rate
        /// changes at once with the suction density. The back-pressure pump of an MPD choke takes the same fluid.
        /// </summary>
        public void SetPumpedFluid(int fluid)
        {
            if (fluid < 0 || fluid >= FluidCount)
                throw new ArgumentOutOfRangeException(nameof(fluid), $"There are {FluidCount} fluids.");
            if (fluid == PumpedFluid)
                return;
            double factor = fluidSuctionDensity[fluid] / fluidSuctionDensity[PumpedFluid];
            PumpedFluid = fluid;
            double[] composition = SubModels.Fluids.Pure(fluid);
            Circulation.PumpNode.SetExternalComposition(composition);
            Circulation.BackPressurePumpNode?.SetExternalComposition(composition);
            pump.Scale(factor);
            backPressurePump?.Scale(factor);
        }

        /// <summary>Mass of fluid <paramref name="fluid"/> in the well [kg].</summary>
        public double FluidMassInWell(int fluid) => Circulation.Network.FluidMass(fluid);

        /// <summary>Mass of fluid <paramref name="fluid"/> pumped into the well since the start, by the pump and the back-pressure pump [kg].</summary>
        public double PumpedFluidMass(int fluid) => Circulation.PumpNode.CumulativeExternalFluidMass(fluid) + (Circulation.BackPressurePumpNode?.CumulativeExternalFluidMass(fluid) ?? 0.0);

        /// <summary>Mass of fluid <paramref name="fluid"/> returned at the annulus outlet since the start [kg]: what left the annulus.</summary>
        public double ReturnedFluidMass(int fluid) => -(Circulation.OutletNode.CumulativeExternalFluidMass(fluid) + (Circulation.BackPressurePumpNode?.CumulativeExternalFluidMass(fluid) ?? 0.0));

        /// <summary>
        /// Residual of the balance of fluid <paramref name="fluid"/> since the start [kg]: its mass in the well now, less the
        /// mass at the start, what was pumped, what returned and what the events of a moving string booked. The transport
        /// keeps it at round-off.
        /// </summary>
        public double FluidInventoryResidual(int fluid) =>
            FluidMassInWell(fluid) - initialFluidMass[fluid] - PumpedFluidMass(fluid) + ReturnedFluidMass(fluid) - Circulation.EventFluidMass(fluid);

        /// <summary>Mass fraction of fluid <paramref name="fluid"/> inside the string at an MD.</summary>
        public double StringMassFractionAt(double measuredDepth, int fluid) => Circulation.StringMassFractionAt(measuredDepth, fluid);

        /// <summary>Mass fraction of fluid <paramref name="fluid"/> in the annulus at an MD.</summary>
        public double AnnulusMassFractionAt(double measuredDepth, int fluid) => Circulation.AnnulusMassFractionAt(measuredDepth, fluid);

        /// <summary>Suction density of what flows through a node: that of its composition at pump-suction conditions [kg/m³].</summary>
        private double SuctionDensityOf(Network.HydraulicNode node)
        {
            if (FluidCount == 1)
                return suctionDensity;
            double volume = 0.0;
            for (int k = 0; k < FluidCount; k++)
                volume += node.MassFraction(k) / fluidSuctionDensity[k];
            return 1.0 / volume;
        }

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
            pump.SetTarget(fluidSuctionDensity[PumpedFluid] * flowRate, Time);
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
                BitCheckValve = configuration.HydraulicBitFloatValve,
                BitCheckValveCrackingPressure = configuration.HydraulicFloatValveCrackingPressure,
                // Stage 9: in mode TwoWay a mud motor is a hydraulic machine above the bit, with its bearing leak
                Motor = MotorCharacteristicsOf(configuration),
                MotorBearingLeakArea = MotorCharacteristicsOf(configuration) != null ? configuration.MudMotorBearingLeakArea : 0.0,
                // Stage 10: the surface lines between the pump and the top of the string, Δp = C·Q²
                SurfaceLine = configuration.HydraulicSurfaceLineConstant > 0.0
                    ? new Network.LumpedElements.ToolPressureLoss(configuration.HydraulicSurfaceLineConstant, storageVolume: configuration.HydraulicSurfaceLineVolume)
                    : null,
                // Stage 10: an MPD choke at the annulus outlet, with a back-pressure pump upstream of it
                OutletChoke = configuration.HydraulicChokeArea > 0.0 ? new Network.LumpedElements.Choke(configuration.HydraulicChokeArea) : null,
                BackPressurePump = backPressurePump,
                // Stage 12: with a transient temperature, the pumps inject the mud at its inlet temperature
                InletTemperature = configuration.FluidTemperature
            });

        // ------------------------------------------------------------------------------------------------
        // Transient temperature (stage 12)
        // ------------------------------------------------------------------------------------------------

        /// <summary>True when the temperature is a state of the model (Configuration.HydraulicTransientTemperature).</summary>
        public bool HasTransientTemperature => Circulation.Network.HasTransientTemperature;

        /// <summary>Temperature of the mud the pumps inject [K]; NaN with a prescribed temperature.</summary>
        public double InletTemperature => Circulation.InletTemperature;

        /// <summary>Sets the temperature of the mud the pumps inject from now on [K].</summary>
        public void SetInletTemperature(double temperature) => Circulation.SetInletTemperature(temperature);

        /// <summary>Temperature inside the string at an MD [K].</summary>
        public double StringTemperatureAt(double measuredDepth) => Circulation.StringTemperatureAt(measuredDepth);

        /// <summary>Temperature in the annulus at an MD [K].</summary>
        public double AnnulusTemperatureAt(double measuredDepth) => Circulation.AnnulusTemperatureAt(measuredDepth);

        /// <summary>Temperature of the mud at the bottom of the hole, at N2 outside the bit [K].</summary>
        public double BottomholeTemperature => Circulation.BitOutletNode.FlowTemperature;

        /// <summary>Temperature of the returns at the annulus outlet [K].</summary>
        public double FlowOutTemperature => Circulation.AnnulusOutletNode.FlowTemperature;

        /// <summary>The heat balance since the start (stage 12); null with a prescribed temperature.</summary>
        public Network.NetworkHeatBalance? HeatBalance => Circulation.Network.HeatBalance;

        /// <summary>
        /// The mud motor of mode TwoWay (stage 9), calibrated on the speed-torque curve of the mechanics at its nominal
        /// flow; null in the other modes or without a motor, where the mechanics keeps its curve and the hydraulics has no
        /// motor.
        /// </summary>
        public static Network.LumpedElements.MotorCharacteristics? MotorCharacteristicsOf(Configuration configuration)
        {
            if (!configuration.UseMudMotor || configuration.HydraulicCouplingMode != HydraulicCouplingMode.TwoWay)
                return null;
            var motor = new MudMotor();
            return Network.LumpedElements.MotorCharacteristics.FromTorqueCurve(motor.V_motor, motor.omega0_motor, motor.T_max_motor, motor.alpha_motor,
                configuration.MudMotorMechanicalEfficiency, configuration.MudMotorLinearLeakageFraction);
        }
    }
}
