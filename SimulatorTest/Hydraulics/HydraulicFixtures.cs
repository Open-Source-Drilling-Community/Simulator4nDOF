using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// A realistic well for the hydraulic tests, built in code so that no microservice is needed: an 8½-in.
    /// section drilled to 4200 m MD through a 9⅝-in. casing, a deviated trajectory, a geothermal gradient, and a
    /// drill string with an 8½-in. PDC bit, a near-bit stabiliser, an MWD with pressure-loss constants, 6½-in.
    /// collars, a jar, 5-in. heavy-weight pipe and 5-in. drill pipe with tool joints.
    /// </summary>
    internal static class HydraulicFixtures
    {
        public const double BitDepth = 4000.0;
        public const double HoleDepth = 4100.0;
        public const double SurfaceTemperature = 283.15;
        public const double GeothermalGradient = 0.03;

        /// <summary>Bit TFA: six 12/32-in. nozzles [m²].</summary>
        public static readonly double BitTotalFlowArea = 6.0 * 0.25 * Math.PI * Math.Pow(12.0 / 32.0 * 0.0254, 2);

        private static GaussianDrillingProperty Value(double mean) => new() { GaussianValue = new GaussianDistribution { Mean = mean } };

        internal static DrillStringComponentPart Part(string name, double length, double outer, double inner) => new()
        {
            Name = name,
            TotalLength = length,
            OuterDiameter = outer,
            InnerDiameter = inner,
            YoungModulus = 2.07e11,
            PoissonRatio = 0.3,
            MaterialDensity = 7850.0,
            CrossSectionArea = 0.25 * Math.PI * (outer * outer - inner * inner),
            FirstCrossSectionTorsionalInertia = Math.PI / 32.0 * (Math.Pow(outer, 4) - Math.Pow(inner, 4))
        };

        internal static DrillStringSection Section(string name, int count, DrillStringComponentTypes type, params DrillStringComponentPart[] parts) => new()
        {
            Name = name,
            Count = count,
            SectionComponentList = new List<DrillStringComponent>
            {
                new() { Name = name, Type = type, PartList = parts.ToList(), Length = parts.Sum(p => p.TotalLength) }
            }
        };

        /// <summary>The drill string, listed from the bit upwards.</summary>
        public static DrillString DrillString()
        {
            DrillStringComponentPart bit = Part("8½-in. PDC", 0.35, 0.2159, 0.05);
            bit.TotalFlowAreaCondition1 = BitTotalFlowArea;
            DrillStringComponentPart mwd = Part("MWD", 9.5, 0.1714, 0.0714);
            mwd.PressureLossConstantLowFlowRate = 1.35e9;   // ≈ 15 bar at 2000 L/min (assumed definition, see ToolPressureLoss)
            mwd.PressureLossConstantHighFlowRate = 1.20e9;
            mwd.FlowrateThresholdValue = 0.02;
            return new DrillString
            {
                Name = "8½-in. rotary BHA",
                DrillStringSectionList = new List<DrillStringSection>
                {
                    Section("Bit", 1, DrillStringComponentTypes.Bit, bit),
                    Section("Near-bit stabiliser", 1, DrillStringComponentTypes.Stabilizer, Part("Stabiliser", 1.8, 0.2127, 0.0714)),
                    Section("MWD", 1, DrillStringComponentTypes.Mwd, mwd),
                    Section("Drill collars", 9, DrillStringComponentTypes.DrillCollar, Part("6½-in. collar", 9.45, 0.1651, 0.0714)),
                    Section("Jar", 1, DrillStringComponentTypes.Jar, Part("Jar", 9.8, 0.1651, 0.0714)),
                    Section("Heavy-weight drill pipe", 15, DrillStringComponentTypes.HeavyWeightDrillPipe,
                        Part("Box", 0.5, 0.1651, 0.0762), Part("Body", 8.3, 0.127, 0.0762), Part("Pin", 0.5, 0.1651, 0.0762)),
                    Section("Drill pipe", 450, DrillStringComponentTypes.DrillPipe,
                        Part("Box", 0.3, 0.1683, 0.0826), Part("Body", 8.9, 0.127, 0.1086), Part("Pin", 0.3, 0.1683, 0.0826)),
                }
            };
        }

        /// <summary>Casing 13⅜ in. to 1200 m, 9⅝ in. to 2500 m, then 8½-in. open hole.</summary>
        public static CasingSection Casing() => new()
        {
            TopDepth = Value(0.0),
            CasingSectionSizeTable = new List<BoreHoleSize>
            {
                new() { HoleSize = Value(0.3153), Length = Value(1200.0) },
                new() { HoleSize = Value(0.2205), Length = Value(1300.0) },
            }
        };

        public static OpenHoleSection OpenHole() => new()
        {
            HoleSizes = new List<BoreHoleSize> { new() { HoleSize = Value(0.2159), Length = Value(1700.0) } }
        };

        /// <summary>Casing or hole inner diameter at an MD [m].</summary>
        public static double HoleDiameterAt(double measuredDepth) =>
            measuredDepth <= 1200.0 ? 0.3153 : measuredDepth <= 2500.0 ? 0.2205 : 0.2159;

        public static readonly double[] HoleSectionBottomDepths = { 1200.0, 2500.0, 4200.0 };

        /// <summary>Vertical to 1000 m, build to 45° at 3°/30 m, tangent below. Inclination in radians.</summary>
        public static Trajectory Trajectory()
        {
            double[] md = { 0.0, 1000.0, 1150.0, 1300.0, 1450.0, 4300.0 };
            double[] inclination = { 0.0, 0.0, 15.0, 30.0, 45.0, 45.0 };
            var stations = new List<SurveyStation>();
            double tvd = 0.0;
            for (int i = 0; i < md.Length; i++)
            {
                double inc = inclination[i] * Math.PI / 180.0;
                if (i > 0)
                {
                    double previous = inclination[i - 1] * Math.PI / 180.0;
                    double dogleg = Math.Abs(inc - previous);
                    double ratio = dogleg > 1e-12 ? 2.0 / dogleg * Math.Tan(0.5 * dogleg) : 1.0;
                    tvd += 0.5 * (md[i] - md[i - 1]) * (Math.Cos(previous) + Math.Cos(inc)) * ratio;
                }
                stations.Add(new SurveyStation { MD = md[i], Inclination = inc, Azimuth = 0.5, TVD = tvd });
            }
            return new Trajectory { SurveyStationList = stations };
        }

        /// <summary>TVD at an MD, by linear interpolation between the stations, as <c>SimulatorTrajectory.VerticalDepthAt</c> does.</summary>
        public static Func<double, double> VerticalDepthAt()
        {
            var stations = Trajectory().SurveyStationList.ToArray();
            double[] md = stations.Select(s => s.MD!.Value).ToArray();
            double[] tvd = stations.Select(s => s.TVD!.Value).ToArray();
            return depth =>
            {
                if (depth <= md[0])
                    return tvd[0] + (depth - md[0]) * (tvd[1] - tvd[0]) / (md[1] - md[0]);
                for (int i = 1; i < md.Length; i++)
                {
                    if (depth <= md[i])
                        return tvd[i - 1] + (depth - md[i - 1]) * (tvd[i] - tvd[i - 1]) / (md[i] - md[i - 1]);
                }
                return tvd[^1] + (depth - md[^1]) * (tvd[^1] - tvd[^2]) / (md[^1] - md[^2]);
            };
        }

        public static GeothermalProperties Geothermal() => new()
        {
            GeothermalDataList = new List<GeothermalData>
            {
                new() { VerticalDepth = 0.0, Temperature = SurfaceTemperature, TemperatureGradient = GeothermalGradient },
                new() { VerticalDepth = 3000.0, Temperature = SurfaceTemperature + 3000.0 * GeothermalGradient, TemperatureGradient = GeothermalGradient },
            }
        };

        /// <summary>Polynomial PVT (default drilling fluid), geothermal temperature, Newtonian friction.</summary>
        public static HydraulicSubModels SubModels(double viscosity)
        {
            var friction = new NewtonianWallFriction();
            return new HydraulicSubModels
            {
                LiquidPvt = new PolynomialPvt(PolynomialPvtCoefficients.Default),
                SoundSpeed = new PvtSoundSpeed(),
                Rheology = new ConstantRheologyProvider(new NewtonianRheology(viscosity)),
                PipeFriction = friction,
                AnnulusFriction = friction,
                Thermal = FrozenGeothermalTemperature.FromGeothermalProperties(Geothermal(), SurfaceTemperature)
            };
        }

        public static DrillStringHydraulicGeometry StringGeometry() =>
            DrillStringHydraulicGeometry.FromDrillString(DrillString(), BitDepth, 0.0);

        public static HydraulicGridSettings Grid(double timeStep = 0.01) => new() { TimeStep = timeStep };

        /// <summary>
        /// A complete simulator configuration of the well, for the stage 5 tests through <c>Solver</c>: the
        /// string hangs with its bit 10 m off bottom, the top drive rotates it, the mud is the default fluid.
        /// </summary>
        public static Simulator.DataModel.Configuration Configuration(Model.HydraulicCouplingMode mode, double flowRate = 0.0) => new()
        {
            SensorDistanceFromBit = 63,
            SleeveDistancesFromBit = MathNet.Numerics.LinearAlgebra.Vector<double>.Build.Dense(0),
            FluidDensity = 1700.0,
            BitDepth = BitDepth,
            HoleDepth = BitDepth + 10.0,
            TopOfStringPosition = 25.0,   // also the initial top-drive height; below 1 m the top-drive controller starts a connection
            SurfaceRPM = 10.0,
            TopOfStringVelocity = 0.0,
            DrillString = DrillString(),
            DrillingFluidDescription = new DrillingFluidDescription
            {
                FluidMassDensity = Value(1700.0),
                ReferenceTemperature = Value(SurfaceTemperature)
            },
            CasingSection = Casing(),
            OpenHoleSection = OpenHole(),
            Trajectory = Trajectory(),
            GeothermalProperties = Geothermal(),
            BitRadius = 0.2159 / 2.0,
            ElementLength = 30.0,
            FluidTemperature = SurfaceTemperature,
            PumpPressure = 1e5,
            WellheadPressure = 1e5,
            UseHeave = false,
            SolverType = Model.SolverType.VerletMethod,   // the Euler integrator diverges within a few steps for this string
            HydraulicCouplingMode = mode,
            HydraulicViscosity = 0.02,
            FlowRate = flowRate
        };

        /// <summary>The string interior alone (stage 2): the bit discharges into a prescribed annulus pressure.</summary>
        public static CirculationSystem StringInterior(HydraulicSubModels subModels, IHydraulicBoundaryCondition pump, IHydraulicBoundaryCondition annulusPressureAtBit, double timeStep = 0.01) =>
            CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = StringGeometry(),
                VerticalDepthAt = VerticalDepthAt(),
                SubModels = subModels,
                Grid = Grid(timeStep),
                Pump = pump,
                Outlet = annulusPressureAtBit
            });

        /// <summary>The U-tube (stage 3): string, bit, annulus to the wellhead, open hole below the bit.</summary>
        public static CirculationSystem UTube(HydraulicSubModels subModels, IHydraulicBoundaryCondition pump, IHydraulicBoundaryCondition wellhead, double holeDepth = HoleDepth, double timeStep = 0.01)
        {
            DrillStringHydraulicGeometry drillString = StringGeometry();
            return CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = drillString,
                Annulus = AnnulusHydraulicGeometry.Build(drillString, HoleDiameterAt, HoleSectionBottomDepths, 0.0),
                HoleDepth = holeDepth,
                HoleDiameterAt = HoleDiameterAt,
                VerticalDepthAt = VerticalDepthAt(),
                SubModels = subModels,
                Grid = Grid(timeStep),
                Pump = pump,
                Outlet = wellhead
            });
        }
    }
}
