using static NORCE.Drilling.Simulator4nDOF.Simulator.Utilities;
using NORCE.Drilling.Simulator4nDOF.Simulator.BitRockModels;
using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using System.Numerics;


namespace NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel
{
    public class SimulationParameters
    {
        //Simulation metadata
        public bool UseMudMotor;
        public bool MovingDrillstring {get; set;} = true;
        public Input Input;
        public IBitRock BitRock;
        public MudMotor MudMotor;
        public SimulatorTrajectory Trajectory;
        public SimulatorWellbore Wellbore;
        public SimulatorDrillString Drillstring;
        public SimulatorFlow Flow;
        // DrillString from the microservice. It is used as an input for model
        public Friction Friction;
        public TopDriveDrawwork TopDriveDrawwork;
        // Discretization properties - NumberOfElements and NumberOfNodes refer to the lateral grid
        public int NumberOfElements;
        public int NumberOfNodes; 
        public int NumberOfAxialElements;
        public int NumberOfAxialNodes;
        public double DrillStringLength;
        // 
        public int CellsInDepthOfCut = 5;

        //Integration properties
        public double OuterLoopTimeStep;
        public double InnerLoopTimeStep;
        public int InnerLoopIterations;
        /// <summary>
        /// [s] Suggested largest inner-loop time step for a stable explicit integration (see EstimateStableTimeStep).
        /// It is a suggestion only: InnerLoopTimeStep is not changed by it.
        /// </summary>
        public double SuggestedInnerLoopTimeStep;
        public double dxl;
        public double dtl;
        public SolverType SolverType {get; set;}
        //Buyoancy
        public bool UseBuoyancyFactor {get; set;} = true;
        //Output properties
        public bool UsePipeMovementReconstruction {get; set;} = true;
        

        public SimulationParameters(DataModel.Configuration configuration)
        {
            Input = new Input()
            {
                InitialBitDepth = configuration.BitDepth,
                InitialHoleDepth = configuration.HoleDepth,
                InitialTopOfStringPosition = configuration.TopOfStringPosition,
                InitialTopOfStringVelocity = configuration.TopOfStringVelocity
            };
            Drillstring = new SimulatorDrillString(configuration);

            NumberOfElements  = Drillstring.ElementLength.Count;
            NumberOfNodes     = Drillstring.ElementLength.Count + 1;
            NumberOfAxialElements = Drillstring.AxialElementLength.Count;
            NumberOfAxialNodes    = Drillstring.AxialElementLength.Count + 1;
            Wellbore         = new SimulatorWellbore(
                in Drillstring,
                in configuration.CasingSection,
                configuration.OpenHoleSection);
            Trajectory        = configuration.SurveyRun != null
                ? new SimulatorTrajectory(Drillstring, configuration.SurveyRun)
                : configuration.Trajectory != null
                    ? new SimulatorTrajectory(Drillstring, configuration.Trajectory)
                    : throw new ArgumentException("The configuration needs either a Trajectory or a SurveyRun.");
            Flow              = new SimulatorFlow(configuration, Trajectory, Drillstring);
            MudMotor          = new MudMotor();
            Friction          = new Friction(NumberOfNodes, configuration.CoulombStaticFriction, configuration.CoulombKineticFriction, configuration.Stribeck);
            DrillStringLength = configuration.BitDepth - configuration.TopOfStringPosition;
            TopDriveDrawwork  = new TopDriveDrawwork()
            {
                SurfaceRotation = configuration.SurfaceRPM,
                SurfaceAxialVelocity = configuration.TopOfStringVelocity,
                TopDriveControllerType = configuration.TopDriveController,
                HeaveAmplitude = configuration.HeaveAmplitude,
                HeavePeriod = configuration.HeavePeriod,
                TopDriveStartupTime = configuration.TopdriveStartupTime,
                ConnectionTime = configuration.ConnectionTime
            };
           
            double dtTemp = 1E-4;  // Needs to be changed
            dxl = 1.0 / CellsInDepthOfCut;
            // That is the depth of cut minimum time-step
            dtl = dxl / (10.0 * TopDriveDrawwork.SurfaceRotation);  // The CFL condition here will use 10 times the top speed for the depth of cut PDE
            
            OuterLoopTimeStep = configuration.TimeStep; // time step of outer loop, which updates the distributed cells and calculates the bit forces
            InnerLoopIterations = (int)Math.Max(Math.Ceiling(configuration.TimeStep / dtTemp), Math.Ceiling(configuration.TimeStep / dtl)); // number of iterations in the inner loop
            InnerLoopTimeStep = configuration.TimeStep / InnerLoopIterations; // time step of inner loop      
            SuggestedInnerLoopTimeStep = EstimateStableTimeStep(Drillstring);
            UseMudMotor = configuration.UseMudMotor;
            MovingDrillstring = configuration.MovingDrillstring;
            UseBuoyancyFactor = configuration.UseBuoyancyFactor;
            UsePipeMovementReconstruction = configuration.UsePipeMovementReconstruction;
            SolverType = configuration.SolverType;
        }

        /// <summary>
        /// Estimates the largest stable time step 2/ω_max of the explicit (Verlet) integration of the lumped string.
        /// ω_max is bounded with the Gershgorin theorem on the lumped lateral, axial and torsional systems:
        /// ω² ≤ 2·Σk/m at each node, with the stiffnesses k of the elements on either side and half their masses.
        /// It ignores the fluid added mass and the tension and pressure stiffnesses, and the bound overestimates
        /// ω_max by up to √2, so the estimate is approximate: a time step above it may diverge.
        /// </summary>
        /// <param name="drillString">The discretized drill string.</param>
        /// <returns>[s] The suggested inner-loop time step.</returns>
        public static double EstimateStableTimeStep(SimulatorDrillString drillString)
        {
            static double MaximumSquaredFrequency(int elements, Func<int, double> stiffness, Func<int, double> mass)
            {
                double[] nodeStiffness = new double[elements + 1];
                double[] nodeMass = new double[elements + 1];
                for (int e = 0; e < elements; e++)
                {
                    double k = stiffness(e), m = 0.5 * mass(e);
                    nodeStiffness[e] += k;
                    nodeStiffness[e + 1] += k;
                    nodeMass[e] += m;
                    nodeMass[e + 1] += m;
                }
                double maximum = 0;
                for (int i = 0; i <= elements; i++)
                    if (nodeMass[i] > 0)
                        maximum = Math.Max(maximum, 2.0 * nodeStiffness[i] / nodeMass[i]);
                return maximum;
            }
            var d = drillString;
            double lateral = MaximumSquaredFrequency(d.ElementLength.Count,
                e => SimulatorModels.LumpedElementModel.LateralBendingStiffness(d.ElementYoungModuli[e], d.ElementSecondMomentOfArea[e], d.ElementLength[e]),
                e => d.ElementDensity[e] * d.ElementArea[e] * d.ElementLength[e]);
            double axial = MaximumSquaredFrequency(d.AxialElementLength.Count,
                e => d.AxialElementYoungModuli[e] * d.AxialElementArea[e] / d.AxialElementLength[e],
                e => d.AxialElementDensity[e] * d.AxialElementArea[e] * d.AxialElementLength[e]);
            double torsional = MaximumSquaredFrequency(d.AxialElementLength.Count,
                e => d.AxialElementShearModuli[e] * d.AxialElementPolarInertia[e] / d.AxialElementLength[e],
                e => d.AxialElementDensity[e] * d.AxialElementPolarInertia[e] * d.AxialElementLength[e]);
            double maximumSquaredFrequency = Math.Max(lateral, Math.Max(axial, torsional));
            return maximumSquaredFrequency > 0 ? 2.0 / Math.Sqrt(maximumSquaredFrequency) : double.PositiveInfinity;
        }

        /// <summary>
        /// Activates a new axial-torsional element, and its lateral elements, at the top of the string.
        /// </summary>
        /// <returns>The number of lateral elements added and the length of the new axial-torsional element.</returns>
        public (int LateralElementsAdded, double AddedLength) AddNewElement()
        {
            // Insert the first inactive axial-torsional element at the top of each active list
            (int lateralElementsAdded, double addedLength) = Drillstring.ActivateAxialElement();
            if (lateralElementsAdded == 0)
                return (0, 0.0);

            NumberOfElements = Drillstring.ElementLength.Count;
            NumberOfNodes = NumberOfElements + 1;
            NumberOfAxialElements = Drillstring.AxialElementLength.Count;
            NumberOfAxialNodes = NumberOfAxialElements + 1;
            // Fields without Inactive counterparts
            Friction.StaticFrictionCoefficient = ExtendVectorStart(Friction.StaticFrictionCoefficient[0], Friction.StaticFrictionCoefficient, lateralElementsAdded);
            Friction.KinematicFrictionCoefficient = ExtendVectorStart(Friction.KinematicFrictionCoefficient[0], Friction.KinematicFrictionCoefficient, lateralElementsAdded);
            Flow.AddNewNodes(lateralElementsAdded);
            for (int i = 0; i < Drillstring.SleeveIndexPosition.Count; i++)
            {
                Drillstring.SleeveIndexPosition[i] += lateralElementsAdded;
            }
            Drillstring.IndexSensor += lateralElementsAdded;
            return (lateralElementsAdded, addedLength);
        }
    }
}
