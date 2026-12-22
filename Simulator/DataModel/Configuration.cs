using MathNet.Numerics.LinearAlgebra;
using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.BitRockModels;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.DataModel
{
    public class Configuration
    {
        /// <summary>
        /// Copy of every field; the referenced objects (drill string, trajectory, fluid, vectors…) are shared, not
        /// copied. For a variant of a configuration whose scalar fields change, as in Setup.DrillingSetupEstimator.
        /// </summary>
        public Configuration ShallowCopy() => (Configuration)MemberwiseClone();

        public double TimeStep = 0.01;                      // TimeStep, [s] sampling frequency of outer loop
        public bool UseMudMotor = false;                    // true - simulate with PDM downhole motor, false - no downhole motor
        public bool UsePipeMovementReconstruction = true;   // true - compute accelerations and bending moments at a specified sensor location along the string using pipe movement reconstruction, false - no acceleration and bending moment calculations
        public bool MovingDrillstring = true;               // true - drillstring can move along wellbore, false - drillstring is fixed with the wellbore
        public int TopDriveController = 1;                  // 1 - stiff PI controller, 2 - tuned PI controller(SoftTorque/SoftSpeed), 3 - ZTorque
        public bool UseHeave = true;                       // true - simulate rig heave, false - no rig heave
        public bool UseBuoyancyFactor = true;               // true - use buoyancy factor in calcuation of buoyancy forces, false - use pressure integral method
        public double HeaveAmplitude = 0.07;                // [m] heave amplitude(assumed constant over time)
        public double HeavePeriod = 11;                     // [s] heave period(assumed constant over time)
        public double ConnectionTime = 60;                  // [s] time needed for making a connection
        public double TopdriveStartupTime = 5;              // [s] time for starting top drive after connection                                    
        public int SSIWindowSize = 20;                      // [s] downhole RPM window size for SSI calculation

        public double RockStrengthEpsilon = 100e6;          // [Pa] Rock strength parameter(used in both Detournay model), br.epsilon
        public double BitWearLength = 5e-3;                 // [m] Wear flat length(Detournay model), br.l
        public double BitRockFrictionCoeff = 0.9;           // [-] Bit - rock friction coefficient(used in both Detournay and MSE model), br.mu
        public double PdcBladeNo = 5;                       // [-] Number of blades of the PDC bit(Detournay model), br.N

        public double ElementLength = 5;      // [m] Length between two lumped elements, lc.dxL. 5 originally, may becompe unstable if increased to 30
        public int LateralElementsPerAxialElement = 5; // [-] Number of lateral elements per axial-torsional element (1 - same discretization for all DoF)
        public double MinimumAxialElementLength = 10; // [m] Shorter axial-torsional elements are merged with their neighbours (0 - no merging)
        public double MinimumElementLength = 1.0; // [m] Shorter components (e.g. the bit) are merged with their neighbour into a lateral element with equivalent properties (0 - no merging)
        public double BitOnBottomTolerance = 1e-3; // [m] The bit is on bottom while it is less than this above the deepest point reached

        public required double SensorDistanceFromBit = 63;  // [m] axial distance(relative to bit depth) of an IMU measuring downhole RPM and accelerations
        public required Vector<double> SleeveDistancesFromBit; // [m] Sleeve distances from bit
        public double SleeveDamping = 2.0e2;                // [N.s/rad] Sleeve torsional damping coefficient, ds.k_ec

        // Rayleigh damping C = a·M + b·K, with a the mass-proportional and b the stiffness-proportional coefficient
        public double MassProportionalTorsional = 0.35;         // [1/s] Torsional mass-proportional damping coefficient
        public double StiffnessProportionalTorsional = 0.006;   // [s] Torsional stiffness-proportional damping coefficient
        public double MassProportionalAxial = 0.35;             // [1/s] Axial mass-proportional damping coefficient
        public double StiffnessProportionalAxial = 0.006;       // [s] Axial stiffness-proportional damping coefficient
        public double MassProportionalLateral = 0.0;            // [1/s] Lateral mass-proportional damping coefficient
        public double StiffnessProportionalLateral = 0.0;       // [s] Lateral stiffness-proportional damping coefficient

        public double TopDriveMomentOfInertia = 2900;       // [kg.m^2] Top drive mass moment of inertia
        public double FluidDamping = 3000.0;                // [N.s/m] Fluid damping coefficient for lateral dynamics
        public double FluidTemperature {get; set;} = 323;       // [K] mud inlet temperature, from ContextualData.Temperature: the suction density, and the inlet of the transient temperature (stage 12)
        public double CoulombStaticFriction = 0.3;          // [-] Coulomb static friction coefficient, f.mu_s_factor
        public double CoulombKineticFriction = 0.2;         // [-] coulomb kinetic friction coefficient, f.mu_k_factor
        public double Stribeck = 5;                         // [s/rad] Parameter controlling smoothness of transition from static to kinetic friction (Stribeck model)


        public required double FluidDensity;        // [kg/m3] Density of drilling mud, f.rhoMud
        public double PumpPressure;
        public double WellheadPressure;

        // Top drive ZTorque controller parameters
        public double VFDFilterTimeconstantZTorque = 0.005;         // [s] VFD filter time constant
        public double EncoderTimeConstantZTorque = 0.002;           // [s] encoder time constant
        public double AccelerationFilterTimeConstantZTorque = 0.005; // [s] acceleration filter time constant
        public double TorqueHighPassFilterTimeConstantZTorque = 20;  // [s] torque high pass filter time constant
        public double TorqueLowPassFilterTimeConstantZTorque = 0.005;// [s] torque low pass filter time constant
        public double AdditionalTuningFactorZTorque = 0.25;          // additional ZTorque tuning factor between 0 - 1
        public double InertiaCorrectionFactorZTorque = 1.00;        // correction factor for estimated inertia

        // Top drive controller gains
        public double KpSoftTorqueSpeed = 4;                       // Soft torqee/speed
        public double KiSoftTorqueSpeed = 0; 
        public double TuningFrequenceySoftTorqueSpeed = 0.2;       // [Hz] tuning frequency
        public double KpStiffAndZTorque = 50;                               
        public double KiStiffAndZTorque = 5;

        public required double BitDepth;
        public required double HoleDepth;
        public required double TopOfStringPosition;
        public required double SurfaceRPM;
        public required double TopOfStringVelocity;
        public ModelShared.Trajectory? Trajectory;
        public ModelShared.SurveyRun? SurveyRun;
        public required ModelShared.DrillString DrillString;
        public required ModelShared.DrillingFluidDescription DrillingFluidDescription;        
        public ModelShared.CasingSection CasingSection;
        public ModelShared.OpenHoleSection? OpenHoleSection;
        public ModelShared.GeothermalProperties? GeothermalProperties;
        public required double BitRadius;
        public BitRockModelEnum BitRockModelEnum { get; set; } = BitRockModelEnum.Detournay;
        public SolverType SolverType { get; set; }

        // Transient hydraulic model (Simulator/Hydraulics): Off; Uncoupled with the geometry of the initial
        // configuration and no exchange with the mechanics; OneWay, where the hydraulics follows the motion of the
        // string (stage 6 of the integration plan); TwoWay, where the pressures, densities and wall stresses of the
        // hydraulics also load the string (stage 8, note D3).
        public HydraulicCouplingMode HydraulicCouplingMode { get; set; } = HydraulicCouplingMode.Off;
        // A float valve (check valve) above the bit nozzles, which stops mud from flowing back into the string,
        // for example while the string is run in. Not in the service API yet.
        public bool HydraulicBitFloatValve = false;
        // Stage 10: the pressure difference that opens the float valve in the normal direction; 0 - a basic check valve.
        // Not in the service API yet.
        public double HydraulicFloatValveCrackingPressure = 0;      // [Pa]
        // Stage 10: surface lines (standpipe, hose, swivel) between the pump and the top of the string, Δp = C·Q² with Q
        // the flow rate through them; 0 - none, the pump is at the top of the string. Not in the service API yet.
        public double HydraulicSurfaceLineConstant = 0;              // [Pa.s2/m6]
        public double HydraulicSurfaceLineVolume = 0;                // [m3] mud volume of the surface lines
        // Stage 10: an MPD choke of this flow area at the annulus outlet, downstream of which the outlet pressure (wellhead
        // pressure plus back-pressure set point) holds, and a back-pressure pump into the annulus upstream of it at this
        // rate; 0 - no choke, the annulus outlet holds the outlet pressure. HydraulicModel.Choke and
        // SetBackPressurePumpRate change them during a run. Not in the service API yet.
        public double HydraulicChokeArea = 0;                        // [m2]
        public double HydraulicBackPressurePumpRate = 0;             // [m3/s] at pump-suction conditions
        // Stage 9: in mode TwoWay with UseMudMotor, the motor is a hydraulic machine above the bit (note D4), calibrated on
        // the speed-torque curve of MudMotor at its nominal flow: η takes the friction of the power section out of V·Δp, and
        // the linear leakage, as a fraction of the nominal flow at the stall pressure drop, keeps the law invertible and
        // bounds the stiffness ηV²/Q_L' with which the motor holds its speed: the string takes the reaction explicitly, and
        // 0.01 already makes the motor torque scatter by kilonewton-metres in the test well (0.05 by 75 N·m). Stage 10: the
        // bearing leak is an orifice from below the power section to the annulus. Not in the service API yet.
        public double MudMotorMechanicalEfficiency = 1.0;            // [-] in (0, 1]
        public double MudMotorLinearLeakageFraction = 0.05;          // [-] > 0
        public double MudMotorBearingLeakArea = 0;                   // [m2] 0 - no bearing leak
        // The grid spacing follows from the CFL condition at the outer time step, Δs = (c + margin)·Δt/Cr; a
        // positive length below that spacing makes the grid finer, and the hydraulics then take sub-steps.
        public double HydraulicGridLength = 0;                       // [m] largest grid spacing (0 - derived from the time step)
        // Ramp time of both boundary conditions: the pump rate and the back pressure move linearly to each new
        // set point over this time (0 - they jump to it at once).
        public double HydraulicPumpRampTime = 5;                     // [s] time for the pump rate to move between set points
        // C_d of the orifice law of the bit nozzles, ṁ = C_d·A·√(2ρ·Δp) with A the total flow area.
        public double BitNozzleDischargeCoefficient = 0.95;          // [-]
        // Mode TwoWay: on bottom, the jets raise the pressure under the bit face, which pushes the bit off bottom with
        // Δp_bit·A_po (note D3 section 2.3). A_po comes from the bit manufacturer; 0 leaves the force out. Not in the
        // service API yet.
        public double BitPumpOffArea = 0;                            // [m2] pump-off area of the bit
        // Mode TwoWay: start in the axial equilibrium under the hydraulic loads of the initial state, when the bit is
        // off bottom (note D3 section 4.7). Not in the service API yet.
        public bool HydraulicInitialEquilibrium = true;
        // Newtonian with HydraulicViscosity; every other law is fitted to DrillingFluidDescription.FlowCurve.
        public HydraulicRheologyModel HydraulicRheologyModel = HydraulicRheologyModel.Newtonian;
        public double HydraulicViscosity = 0.02;                     // [Pa.s] viscosity of the Newtonian model
        // What a mud with a yield stress does at rest: Creeps, Sticks or SticksAndGels. One setting, since gelling needs sticking:
        // the gel adds to the yield stress that holds the mud. SticksAndGels takes the build-up of the gel from the gel strengths of
        // DrillingFluidDescription.GellingProperties; the break-down in flow is below. The hydraulic model does not start when the
        // mud has no yield stress or no gel strengths.
        public HydraulicMudAtRest HydraulicMudAtRest = HydraulicMudAtRest.Creeps;
        // Break-down of the gel in flow, a fast and a slow exponential; used with SticksAndGels only. They differ between muds and
        // are not in the fluid description. The defaults are rounded from a Laponite fluid in SPE/IADC 79843, not from a drilling mud.
        public double HydraulicGelFastFraction = 0.75;               // [-] share of the gel that breaks down fast, 0 to 1
        public double HydraulicGelFastBreakTime = 10.0;              // [s] time constant of the fast part
        public double HydraulicGelSlowBreakTime = 100.0;             // [s] time constant of the slow part, not below the fast one
        // False: with gel strengths at several temperatures, the gel follows the temperature along the well. True: one gel strength
        // at all temperatures, fitted to all the readings together. No difference with readings at one temperature.
        public bool HydraulicGelIgnoreTemperature = false;
        // Stage 11: fluids other than DrillingFluidDescription that the well can hold (pills, spacers, a new mud), fluid 1, 2…
        // in this order; HydraulicModel.SetPumpedFluid switches the pump to one of them. Each needs its PVT parameters (its own
        // FluidPVTParameters, or its brine and base oil); its rheology is fitted with HydraulicRheologyModel to its flow curve,
        // or, with the Newtonian model, takes HydraulicViscosity. Not in the service API yet.
        public List<ModelShared.DrillingFluidDescription>? HydraulicAdditionalFluids;
        // Eccentricity and rotation factors on the annular friction (stage 7). They need the position and rotation
        // of the string, so they act in modes OneWay and TwoWay only; the factory selects no correction in the other modes.
        public HydraulicAnnularCorrection HydraulicAnnularCorrection = HydraulicAnnularCorrection.None;
        // Stage 12, transient temperature. Off keeps the prescribed field of stages 2 to 11 (the mud at the geothermal
        // temperature of its depth), bit for bit. On, the temperature is a state of the hydraulic model: carried with the
        // flow, heated by friction and compression, exchanging heat across the pipe wall and with the rock, which conducts it
        // radially; the pumps inject mud at FluidTemperature, c_p and k of the mud come from DrillingFluidDescription, the
        // undisturbed rock temperature from GeothermalProperties. Not in the service API yet.
        public bool HydraulicTransientTemperature = false;
        public double HydraulicFormationConductivity = 2.0;          // [W/(m.K)] thermal conductivity of the rock
        public double HydraulicFormationHeatCapacity = 2.2e6;        // [J/(m3.K)] volumetric heat capacity of the rock
        public double HydraulicPipeWallConductivity = 45.0;          // [W/(m.K)] thermal conductivity of the pipe wall (steel)
        // First set point, copied by the service from the first entry of the set-point list: the hydraulic model
        // starts in steady circulation at this rate and back pressure. Later set points reach it through
        // Solver.OuterStep.
        public double FlowRate;                                      // [m3/s] pump rate of the first set point, at pump-suction conditions
        public double SurfaceBackPressure;                           // [Pa] back pressure of the first set point
    }

}
