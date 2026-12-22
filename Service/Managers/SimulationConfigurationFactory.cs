using MathNet.Numerics.LinearAlgebra;
using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Setup;
using System;
using System.Threading.Tasks;

namespace NORCE.Drilling.Simulator4nDOF.Service.Managers
{
    /// <summary>
    /// Builds the simulator configuration of a simulation: its contextual data resolved from the microservices,
    /// its Config, initial values and first set point.
    /// </summary>
    /// <remarks>
    /// The field runner (FieldRunner/) compiles this file and <see cref="ContextualDataResolver"/> too, so that a
    /// well run there is configured exactly as the service configures it. Keep both free of anything that only the
    /// service has (logging, the database, the web host).
    /// </remarks>
    internal static class SimulationConfigurationFactory
    {
        /// <summary>Resolves the contextual data of the simulation and builds its configuration.</summary>
        public static async Task<Configuration> CreateAsync(Simulation simulation)
        {
            var resolvedContext = await ContextualDataResolver.ResolveAsync(simulation);
            return Create(simulation, resolvedContext);
        }

        /// <summary>
        /// Configuration of the simulation from its resolved contextual data.
        /// </summary>
        /// <remarks>
        /// A ContextualData.WellheadPressure that is not positive means atmospheric pressure. A
        /// ContextualData.SurfacePipePressure that is not positive is estimated: the pressure at the top of the string
        /// in steady circulation at the pump rate of the first set point, from the hydraulic model
        /// (<see cref="DrillingSetupEstimator.EstimateSurfacePressures"/>). The static flow model then starts in
        /// agreement with the hydraulic model.
        /// </remarks>
        public static Configuration Create(Simulation simulation, ResolvedContextualData resolvedContext)
        {
            ArgumentNullException.ThrowIfNull(simulation);
            ArgumentNullException.ThrowIfNull(resolvedContext);
            var contextualData = simulation.ContextualData ?? throw new Exception("Contextual data is required for the simulation.");
            _ = simulation.InitialValues ?? throw new Exception("Initial values are required for the simulation.");
            _ = simulation.Config ?? throw new Exception("A Config is required for the simulation.");
            if (resolvedContext.Rig.MainRigMast?.TopDrive == null)
            {
                resolvedContext.Rig.MainRigMast ??= new RigMast();
                resolvedContext.Rig.MainRigMast.TopDrive ??= new TopDrive();
                resolvedContext.Rig.MainRigMast.TopDrive.TopDriveControllerType = TopDriveControllerType.StiffPIController;
                resolvedContext.Rig.MainRigMast.TopDrive.ProportionalGain = 50;
                resolvedContext.Rig.MainRigMast.TopDrive.IntegralGain = 5;
            }
            if (resolvedContext.BitRadius <= 0)
            {
                throw new Exception("Bit radius could not be derived from the drill string.");
            }
            if (resolvedContext.FluidDensity <= 0)
            {
                throw new Exception("Fluid density could not be derived from the drilling fluid description.");
            }
            var topDrive = resolvedContext.Rig.MainRigMast.TopDrive;

            var config = new Configuration()
            {
                DrillingFluidDescription = resolvedContext.DrillingFluidDescription,
                Trajectory = resolvedContext.Trajectory,
                SurveyRun = resolvedContext.SurveyRun,
                DrillString = resolvedContext.DrillString,
                PumpPressure = contextualData.SurfacePipePressure,
                BitDepth = simulation.InitialValues.BitDepth,                             // [m]
                FluidTemperature = contextualData.Temperature,                 // [K]
                HoleDepth = simulation.InitialValues.HoleDepth,                           // [m]
                TopOfStringPosition = simulation.InitialValues.TopOfStringPosition,                   // [m]
                SurfaceRPM = simulation.SetPointsList?.Count > 0 ? simulation.SetPointsList[0].SurfaceRPM : 0,            // [rad/s]
                TopOfStringVelocity = simulation.SetPointsList?.Count > 0 ? simulation.SetPointsList[0].TopOfStringVelocity : 0,         // [m/s]
                CasingSection = resolvedContext.CasingSection,
                OpenHoleSection = resolvedContext.OpenHoleSection,
                BitRadius = resolvedContext.BitRadius,                     // [m]
                //SleeveDistancesFromBit = Vector<double>.Build.DenseOfArray(new double[] { 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700 }),
                SleeveDistancesFromBit = Vector<double>.Build.DenseOfArray(new double[] { }),
                SensorDistanceFromBit = simulation.Config.VirtualSensorPositionFromBit,
                FluidDensity = resolvedContext.FluidDensity,                       // [kg/m3] Density of drilling mud
                ElementLength = simulation.Config.LengthBetweenLumpedElements,
                MinimumAxialElementLength = simulation.Config.MinimumAxialElementLength,
                MinimumElementLength = simulation.Config.MinimumElementLength,
                CoulombKineticFriction = simulation.Config.CoulombKineticFriction,
                CoulombStaticFriction = simulation.Config.CoulombStaticFriction,
                UseHeave = simulation.Config.UseHeave,
                HeaveAmplitude = simulation.Config.HeaveAmplitude,
                HeavePeriod = simulation.Config.HeavePeriod,
                TopdriveStartupTime = simulation.Config.TopDriveStartupTime,
                TopDriveController = (int)topDrive.TopDriveControllerType,
                VFDFilterTimeconstantZTorque = topDrive.VFDFilterTimeConstant ?? 0.005,
                EncoderTimeConstantZTorque = topDrive.EncoderTimeConstant ?? 0.002,
                AccelerationFilterTimeConstantZTorque = topDrive.AccelerationFilterTimeConstant ?? 0.005,
                TorqueHighPassFilterTimeConstantZTorque = topDrive.TorqueHighPassFilterTimeConstant ?? 20,
                TorqueLowPassFilterTimeConstantZTorque = topDrive.TorqueLowPassFilterTimeConstant ?? 0.005,
                AdditionalTuningFactorZTorque = topDrive.TuningFactor ?? 0.25,
                InertiaCorrectionFactorZTorque = topDrive.InertiaCorrectionFactor ?? 1.00,
                KpSoftTorqueSpeed = topDrive.ProportionalGain ?? 50,
                KiSoftTorqueSpeed = topDrive.IntegralGain ?? 5,
                TuningFrequenceySoftTorqueSpeed = topDrive.TuningFrequency ?? 0.2,
                KpStiffAndZTorque = topDrive.ProportionalGain ?? 50,
                KiStiffAndZTorque = topDrive.IntegralGain ?? 5,
                SolverType = contextualData.SolverType,
                // Not positive → atmospheric, as in the hydraulic model; the static flow model takes it as it is
                WellheadPressure = contextualData.WellheadPressure > 0 ? contextualData.WellheadPressure : HydraulicConventions.AtmosphericPressure,
                GeothermalProperties = resolvedContext.GeothermalProperties,
                // Transient hydraulic model (SurfacePipePressure above still feeds the static SimulatorFlow).
                // Clients built from the generated model do not carry the defaults and send zeros: where zero is
                // not a valid value (discharge coefficient, viscosity) it falls back to the default; a zero grid
                // length or ramp time is valid and kept. Off (0) and Newtonian (0) are the enum defaults.
                HydraulicCouplingMode = simulation.Config.HydraulicCouplingMode,
                // Negative → 0: the grid is then derived from the time step alone
                HydraulicGridLength = Math.Max(simulation.Config.HydraulicGridLength, 0.0),
                // Negative → the 5 s default; 0 means the boundary conditions jump to each set point at once
                HydraulicPumpRampTime = simulation.Config.HydraulicPumpRampTime >= 0 ? simulation.Config.HydraulicPumpRampTime : 5.0,
                // C_d must lie in (0, 1]; anything else → 0.95
                BitNozzleDischargeCoefficient = simulation.Config.BitNozzleDischargeCoefficient is > 0 and <= 1 ? simulation.Config.BitNozzleDischargeCoefficient : 0.95,
                HydraulicRheologyModel = simulation.Config.HydraulicRheologyModel,
                // Non-positive → the 0.02 Pa·s default
                HydraulicViscosity = simulation.Config.HydraulicViscosity > 0 ? simulation.Config.HydraulicViscosity : 0.02,
                // Creeps (0) is the enum default. Clients that leave out the break-down of the gel send zeros → the defaults
                HydraulicMudAtRest = simulation.Config.HydraulicMudAtRest,
                HydraulicGelFastFraction = simulation.Config.HydraulicGelFastFraction is > 0 and <= 1 ? simulation.Config.HydraulicGelFastFraction : 0.75,
                HydraulicGelFastBreakTime = simulation.Config.HydraulicGelFastBreakTime > 0 ? simulation.Config.HydraulicGelFastBreakTime : 10.0,
                HydraulicGelSlowBreakTime = simulation.Config.HydraulicGelSlowBreakTime > 0 ? simulation.Config.HydraulicGelSlowBreakTime : 100.0,
                HydraulicGelIgnoreTemperature = simulation.Config.HydraulicGelIgnoreTemperature,
                // None (0) is the enum default; the correction acts in mode OneWay only
                HydraulicAnnularCorrection = simulation.Config.HydraulicAnnularCorrection,
                // The first set point: the hydraulic model starts in steady circulation at this rate and back
                // pressure; Solver.OuterStep then applies every set point, this one included, step by step
                FlowRate = simulation.SetPointsList?.Count > 0 ? simulation.SetPointsList[0].FlowRate : 0,
                SurfaceBackPressure = simulation.SetPointsList?.Count > 0 ? simulation.SetPointsList[0].SurfaceBackPressure : 0
            };

            // Not positive → the pressure at the top of the string in steady circulation at the first set point. If the
            // hydraulic model cannot be built for this configuration, the string is open to the wellhead pressure, as
            // at rest; a run with the hydraulic model switched on then reports the failure itself.
            if (!(contextualData.SurfacePipePressure > 0))
            {
                try
                {
                    config.PumpPressure = DrillingSetupEstimator.EstimateSurfacePressures(config).TopOfStringPressure;
                }
                catch (Exception exception) when (exception is not OutOfMemoryException)
                {
                    config.PumpPressure = config.WellheadPressure;
                }
            }

            return config;
        }
    }
}
