using MathNet.Numerics.Distributions;
using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.LinearAlgebra.Factorization;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using OSDC.DotnetLibraries.General.Common;
using System;
using System.Reflection;
using System.Reflection.Metadata;
using System.Text.RegularExpressions;
using static NORCE.Drilling.Simulator4nDOF.Simulator.Utilities;
using NORCE.Drilling.Simulator4nDOF.Simulator.NumericalIntegrationMethods;
using NORCE.Drilling.Simulator4nDOF.Simulator.SimulatorModels;
using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.BitRockModels;
using System.Reflection.Metadata.Ecma335;

using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling;

namespace NORCE.Drilling.Simulator4nDOF.Simulator
{
    public class Solver
    {
        private State state;
        private Output output;
        private SimulationParameters parameters;
        private readonly Configuration configuration;
        //private Input simulationParameters.Input;
        private TopdriveController topdriveController;
        
        private LumpedElementModel drillStringModel;
        private IBitRock bitRockModel;

        private ISolverODE<LumpedElementModel> solverODE;

        // Transient hydraulic model; null in coupling mode Off. In mode Uncoupled it exchanges nothing with the
        // mechanics, which keep the static SimulatorFlow.
        private readonly HydraulicModel? hydraulicModel;
        // Loads of the hydraulics on the string in coupling mode TwoWay (stage 8, note D3); null in the other modes
        private readonly HydraulicToMechanical? hydraulicLoads;
        // Mud motor between the two models in coupling mode TwoWay (stage 9, note D4); null otherwise
        private readonly HydraulicMotorCoupling? hydraulicMotor;
        // [m] The bit is on bottom while it is less than this above the deepest point reached
        private readonly double bitOnBottomTolerance;

        public Solver(SimulationParameters simulationParameters, in DataModel.Configuration configuration)
        {
            this.parameters = simulationParameters;
            this.configuration = configuration;
            bitOnBottomTolerance = configuration.BitOnBottomTolerance;
        
            state = new State(in simulationParameters);                        
            output = new Output(in simulationParameters, in configuration);
            topdriveController = new TopdriveController(in configuration, in simulationParameters);
            bitRockModel = configuration.BitRockModelEnum switch
            {
                BitRockModelEnum.Detournay => new Detournay(
                                                    simulationParameters.Drillstring,
                                                    configuration),
                BitRockModelEnum.MSE => new MSE(),
                _ => throw new ArgumentException($"Unknown BitRockModelEnum: {configuration.BitRockModelEnum}")
            };
            drillStringModel = new LumpedElementModel(in simulationParameters, in bitRockModel);
          
            //Create an instance of the selected ODE solver
            solverODE = simulationParameters.SolverType switch
            {
                SolverType.EulerMethod => solverODE = new EulerMethod(simulationParameters),
                SolverType.VerletMethod => solverODE = new VerletMethod(simulationParameters),
                _ => throw new ArgumentException($"Unknown SolverType: {simulationParameters.SolverType}")
            };

            // Transient hydraulic model, unless it is switched off: the U-tube of the well is built from this
            // initial configuration (string, bit and hole depths, wellbore, fluid, first set point) and starts in
            // steady circulation. Output keeps a reference to it so that the service can log the hydraulic
            // scalars and profiles together with those of the mechanics.
            // In modes OneWay and TwoWay the hydraulics also starts from the position and motion of the string at t = 0.
            if (configuration.HydraulicCouplingMode != HydraulicCouplingMode.Off)
            {
                // Mode TwoWay with a mud motor: the motor law of the hydraulics also gives the torque of the mechanics. A run
                // that starts circulating starts with the rotor at its speed without load, Q/V, the speed at which the
                // motor has no pressure drop to speak of, rather than with a stalled rotor under the full flow.
                Hydraulics.Network.LumpedElements.MotorCharacteristics? motor = HydraulicModel.MotorCharacteristicsOf(configuration);
                if (motor != null)
                {
                    MudMotor mudMotor = simulationParameters.MudMotor;
                    hydraulicMotor = new HydraulicMotorCoupling(motor, mudMotor.I_rotor + mudMotor.M_rotor * Math.Pow(mudMotor.delta_rotor, 2) * Math.Pow(mudMotor.N_rotor, 2));
                    state.MudStatorAngularVelocity = state.AngularVelocity[state.AngularVelocity.Count - 1];
                    if (configuration.HydraulicInitialEquilibrium)
                        state.MudRotorAngularVelocity = state.MudStatorAngularVelocity + configuration.FlowRate / motor.Displacement;
                }
                hydraulicModel = BuildHydraulicModel(configuration);
                // The flow through the motor is that of the pump at the density of the mud at the bit, not at pump suction:
                // the rotor takes the speed of that flow, and the hydraulics starts again with it
                if (hydraulicMotor != null && configuration.HydraulicInitialEquilibrium && configuration.FlowRate != 0.0)
                {
                    state.MudRotorAngularVelocity = state.MudStatorAngularVelocity + hydraulicModel.MotorMassRate / hydraulicModel.MotorDensity / hydraulicMotor.Characteristics.Displacement;
                    hydraulicModel = BuildHydraulicModel(configuration);
                }
                if (configuration.HydraulicCouplingMode == HydraulicCouplingMode.TwoWay)
                {
                    hydraulicLoads = new HydraulicToMechanical(configuration.BitPumpOffArea);
                    UpdateHydraulicLoads();
                    // A run that starts circulating would start with a load step on the string: it starts instead in
                    // the axial equilibrium under the loads of the initial state (note D3 section 4.7), unless the bit
                    // is on bottom or would reach it. The hydraulics is then built again around the moved string.
                    if (configuration.HydraulicInitialEquilibrium && StartInHydraulicEquilibrium())
                    {
                        hydraulicModel = BuildHydraulicModel(configuration);
                        hydraulicLoads = new HydraulicToMechanical(configuration.BitPumpOffArea);
                        UpdateHydraulicLoads();
                    }
                }
                output.Hydraulics = hydraulicModel;
            }
        }

        /// <summary>The hydraulic model of the configuration, from the state of the mechanics now when it follows the string.</summary>
        private HydraulicModel BuildHydraulicModel(in DataModel.Configuration configuration)
        {
            bool followsString = configuration.HydraulicCouplingMode is HydraulicCouplingMode.OneWay or HydraulicCouplingMode.TwoWay;
            MechanicalToHydraulic? start = followsString ? MechanicalToHydraulic.Capture(state, parameters, 0.0) : null;
            return new HydraulicModel(configuration, parameters.Trajectory, parameters.Wellbore, start);
        }

        /// <summary>Mode TwoWay: loads of the hydraulic state on the string in its current position, passed to the mechanics.</summary>
        private void UpdateHydraulicLoads()
        {
            if (hydraulicModel == null || hydraulicLoads == null)
                return;
            hydraulicLoads.Update(hydraulicModel, state, parameters, state.BitOnBotton);
            drillStringModel.SetHydraulicLoads(hydraulicLoads);
            // The flow through the mud motor over the next outer step
            if (hydraulicMotor != null)
            {
                hydraulicMotor.Update(hydraulicModel);
                drillStringModel.SetHydraulicMotor(hydraulicMotor);
            }
        }

        /// <summary>
        /// Moves the string to its axial equilibrium under the current hydraulic loads, if the bit is off bottom and
        /// stays off bottom.
        /// </summary>
        /// <returns>True when the string was moved.</returns>
        private bool StartInHydraulicEquilibrium()
        {
            double holeDepth = Math.Max(state.HoleDepth, parameters.Input.InitialBitDepth);
            if (parameters.Input.InitialBitDepth > holeDepth - bitOnBottomTolerance)
                return false;
            double[] displacement = drillStringModel.SolveAxialEquilibrium(state);
            if (parameters.Input.InitialBitDepth + displacement[^1] > holeDepth - bitOnBottomTolerance || displacement.Any(d => !double.IsFinite(d)))
            {
                for (int j = 0; j < state.ZDisplacement.Count; j++)
                    state.ZDisplacement[j] = 0.0;
                return false;
            }
            return true;
        }

        /// <summary>The transient hydraulic model, or null in coupling mode Off.</summary>
        public HydraulicModel? Hydraulics => hydraulicModel;

        public (State, Output, Input) OuterStep(SetPoints setPoints)
        {
            parameters.TopDriveDrawwork.SurfaceRotation = setPoints.SurfaceRPM;
            parameters.TopDriveDrawwork.SurfaceAxialVelocity = setPoints.TopOfStringVelocity;
            parameters.Input.BottomExtraNormalForce = setPoints.BottomExtraSideForce;
            parameters.Input.DifferenceStaticKineticFriction = setPoints.DifferenceStaticKineticFriction;
            parameters.Input.StickingBoolean = setPoints.Sticking;

            if (setPoints.StribeckCriticalVelocity > 0)
            {
                parameters.Input.StribeckCriticalVelocity = setPoints.StribeckCriticalVelocity;
                parameters.Friction.Stribeck = 1.0 / parameters.Input.StribeckCriticalVelocity;
            }
            if (parameters.Friction.StaticFrictionCoefficient.Count == parameters.Friction.KinematicFrictionCoefficient.Count)
            {
                for (int i = 0; i < parameters.Friction.StaticFrictionCoefficient.Count; i++)
                {
                    parameters.Friction.StaticFrictionCoefficient[i] = parameters.Friction.KinematicFrictionCoefficient[i] + parameters.Input.DifferenceStaticKineticFriction;
                }
            }

            // Calculate Drawworks speed and surface rotational speed then apply controller 
            topdriveController.StateStep(state, in parameters);
            // Controller for top drive - calculate u.tau_Motor
            topdriveController.ControllerStep(state, in parameters);

            //UpdateDepths(); // BitDepth, HoleDepth, TopOfStringPosition, OnBottom

            if (parameters.MovingDrillstring)
            {
                // update trajectory parameters and buoyancy force calculations
                if (Math.Abs(state.BitDepth - state.PreviousCalculatedBitDepth) > 1.0)
                {
                    parameters.Trajectory.UpdateTrajectory(parameters.Drillstring);
                    parameters.Flow.UpdateBuoyancy(parameters.Trajectory, parameters.Drillstring, parameters.UseBuoyancyFactor);
                    parameters.Wellbore.UpdateWellbore(parameters.Drillstring);
                    state.PreviousCalculatedBitDepth = state.BitDepth;
                }

                // if the top most element has traveled more than the length of the top axial-torsional
                // element, we create a new axial-torsional element and its lateral elements;
                // we also need to reconstruct the parameter and state vectors to include the new elements
                if (state.ZDisplacement[0] > parameters.Drillstring.AxialElementLength[0])
                {
                    AddNewLumpedElement();
                }
            }

            // Hydraulics over [t, t + Δt] (section 3.6 of the integration plan): in mode Uncoupled before the
            // mechanics, in modes OneWay and TwoWay after it, from the motion of the string over the step (note D2
            // section 6). Nothing is written to parameters.Flow in any mode. In mode TwoWay the mechanics takes the
            // loads of the hydraulic state at t over the step: the coupling is explicit and staggered, the loads lag
            // the motion by one outer step.
            bool followsString = hydraulicModel?.FollowsString == true;
            double hydraulicTime = hydraulicModel?.Time ?? 0.0;
            if (hydraulicModel != null)
            {
                // Set points of this outer step (pump rate, back pressure), reached through the ramps from the
                // current hydraulic time
                hydraulicModel.SetBoundaryConditions(setPoints.FlowRate, setPoints.SurfaceBackPressure);
                // One outer step in CFL-limited sub-steps; a hydraulic failure stops the hydraulics only and is
                // reported by hydraulicModel.FailureMessage
                if (!followsString)
                    hydraulicModel.Advance(parameters.OuterLoopTimeStep);
            }
            // Mode TwoWay: the loads of the hydraulic state at t, on the string where it is now
            UpdateHydraulicLoads();
            InnerStep();
            // Modes OneWay and TwoWay: the hydraulics follows the string from its state at t to its state at t + Δt; a mud
            // motor crosses it with the law of the mechanics over the step (note D4)
            if (hydraulicMotor != null)
            {
                hydraulicModel!.MotorRelativeSpeed = hydraulicMotor.MeanRelativeSpeed;
                hydraulicModel.MotorInterface = hydraulicMotor.Interface;
            }
            if (followsString && output.SimulationHealthy)
                hydraulicModel!.Advance(MechanicalToHydraulic.Capture(state, parameters, hydraulicTime + parameters.OuterLoopTimeStep));
            output.UpdateSSI(state.Step * parameters.OuterLoopTimeStep);
            state.Step += 1;
            return (state, output, parameters.Input);
        }

        public void UpdateDepths()
        {
            state.BitDepth = state.BitDepth + output.BitVelocity * parameters.OuterLoopTimeStep;
            state.TopDrive.AxialPosition = state.TopDrive.AxialPosition - state.TopDrive.AxialVelocity * parameters.OuterLoopTimeStep;

            if (state.HoleDepth - state.BitDepth < 1E-3 && !state.BitOnBotton)
                state.OnBottomStart = state.Step;

            state.BitOnBotton = state.HoleDepth - state.BitDepth < 1E-3 || state.OnBottomStart > 0;            
            state.HoleDepth = Math.Max(state.BitDepth, state.HoleDepth);
        }
         public void UpdateDepthInnerLoop()
        {
            state.BitDepth = parameters.Input.InitialBitDepth + state.ZDisplacement[state.ZDisplacement.Count - 1];
            state.TopDrive.AxialPosition = parameters.Input.InitialTopOfStringPosition + state.TopDrive.RelativeAxialPosition;

            //  The bit is on bottom while it is within the tolerance of the deepest point reached, so that the small
            // axial vibrations of a drilling bit do not take it off bottom at every step
            bool onBottom = state.BitDepth > state.HoleDepth - bitOnBottomTolerance;
            if (onBottom && !state.BitOnBotton)
                state.OnBottomStart = state.Step;

            state.BitOnBotton = onBottom;
            state.HoleDepth = Math.Max(state.BitDepth, state.HoleDepth);
        }

        public void InnerStep()
        {
            // Set these output values in the beginning to match matlab plotting
            output.TopDriveRotationInRPM = state.TopDrive.AngularVelocity;
            if (!parameters.UseMudMotor)
                output.BitRotationInRPM = state.AngularVelocity[state.AngularVelocity.Count - 1];
            else
                output.BitRotationInRPM = state.MudRotorAngularVelocity;

            // Wave equations are transformed into their Riemann invariants
            drillStringModel.PrepareModel(state, parameters);
            
            // Solve lumped and distributed equations
            for (int innerIterationNo = 0; innerIterationNo < parameters.InnerLoopIterations; innerIterationNo++)
            {                
                // Update bit depth and top of string position based on current velocities for use in the bit-rock interaction model and top drive model within the inner loop
                UpdateDepthInnerLoop();                                                                               
                // Assuming the top drive is represented by the first element in the state vector for angular velocities
                //state.TopDrive.AngularVelocity = state.AngularVelocity[0]; 
                // Calculate lateral accelerations                    
                bool stringHealth = solverODE.IntegrationStep(state, drillStringModel, in parameters);
                bool sleeveHealth = solverODE.IntegrationSleeve(state, drillStringModel, in parameters);
                bool topDriveHealth = solverODE.IntegrationSurfacePosition(state, drillStringModel, in parameters);
                // A divergence of any part is reported to the caller, which stops the simulation on it
                output.SimulationHealthy = stringHealth && sleeveHealth && topDriveHealth;

                //Abort simulation in case of divergence
                if (!output.SimulationHealthy)
                {
                    return;
                }
                // Mud motor
                if (parameters.UseMudMotor)
                {
                    if (hydraulicMotor == null)
                    {
                        state.MudStatorAngularVelocity = state.WhirlVelocity[state.WhirlVelocity.Count - 1];
                        state.MudRotorAngularVelocity = state.MudRotorAngularVelocity + parameters.InnerLoopTimeStep / (parameters.MudMotor.I_rotor + parameters.MudMotor.M_rotor * Math.Pow(parameters.MudMotor.delta_rotor, 2) * Math.Pow(parameters.MudMotor.N_rotor, 2)) *
                            (state.AngularAcceleration[state.AngularAcceleration.Count - 1] * parameters.MudMotor.M_rotor * Math.Pow(parameters.MudMotor.delta_rotor, 2) * parameters.MudMotor.N_stator * parameters.MudMotor.N_rotor + state.MudTorque - state.TorqueOnBit);
                    }
                    else
                    {
                        // Mode TwoWay (stage 9, note D4): the same rotor equation, implicit in the motor torque, which
                        // falls with the rotor speed at the rate k = −dT/dω_rel ≥ 0: ω⁺ = ω + Δt·F/(I + Δt·k). The motor
                        // holds its speed stiffly where it leaks little, and an explicit step would oscillate there.
                        // The stator is the motor housing, which turns with the string at its last node (the speed-torque
                        // curve above takes the lateral whirl rate there instead)
                        state.MudStatorAngularVelocity = state.AngularVelocity[state.AngularVelocity.Count - 1];
                        double inertia = parameters.MudMotor.I_rotor + parameters.MudMotor.M_rotor * Math.Pow(parameters.MudMotor.delta_rotor, 2) * Math.Pow(parameters.MudMotor.N_rotor, 2);
                        double force = state.AngularAcceleration[state.AngularAcceleration.Count - 1] * parameters.MudMotor.M_rotor * Math.Pow(parameters.MudMotor.delta_rotor, 2) * parameters.MudMotor.N_stator * parameters.MudMotor.N_rotor + state.MudTorque - state.TorqueOnBit;
                        double before = state.MudRotorAngularVelocity - state.MudStatorAngularVelocity;
                        double stiffness = -hydraulicMotor.Torque(before).Slope;
                        state.MudRotorAngularVelocity += parameters.InnerLoopTimeStep * force / (inertia + parameters.InnerLoopTimeStep * stiffness);
                        // The displaced volume of the step, at the mean speed of the step
                        double after = state.MudRotorAngularVelocity - state.MudStatorAngularVelocity;
                        hydraulicMotor.Accumulate(0.5 * (before + after), parameters.InnerLoopTimeStep, state.MudTorque);
                    }
                }
            }            
            // Bending moments
            drillStringModel.UpdateBendingMoments(state, parameters);
            // Update output based on new state values
            output.UpdateOutput(state, parameters);
            
        }

        public void AddNewLumpedElement()
        {
            (int lateralElementsAdded, double addedLength) = parameters.AddNewElement();
            if (lateralElementsAdded == 0)
                return;
            state.AddNewLumpedElement(lateralElementsAdded, addedLength);
            solverODE.AddNewLumpedElement(lateralElementsAdded, addedLength);
            // The reference positions of the old nodes moved down by the new element length. The new top node takes
            // the reference of the old top node, so the top-of-string reference is unchanged: the shift of
            // TopDrive.RelativeAxialPosition in State.AddNewLumpedElement already moves the top drive onto it.
            parameters.Input.InitialBitDepth += addedLength;

            parameters.Trajectory.UpdateTrajectory(parameters.Drillstring);
            parameters.Flow.UpdateBuoyancy(parameters.Trajectory, parameters.Drillstring, parameters.UseBuoyancyFactor);
            parameters.Wellbore.UpdateWellbore(parameters.Drillstring);
            // The model arrays depend on the discretization and on the flow properties
            drillStringModel = new LumpedElementModel(in parameters, in bitRockModel);
            // Modes OneWay and TwoWay: the hydraulics lengthens the top of the string and takes the mud of the new
            // stand from the pit (stage 6 step 4)
            if (hydraulicModel?.FollowsString == true)
                hydraulicModel.AddStringElement(MechanicalToHydraulic.Capture(state, parameters, hydraulicModel.Time), addedLength);
        }
    }
}
