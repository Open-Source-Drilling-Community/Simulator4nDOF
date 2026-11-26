using System.Runtime.CompilerServices;
using MathNet.Numerics.LinearAlgebra;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest
{
    /// <summary>
    /// Pins the static flow profiles of <see cref="SimulatorFlow"/>, which feed the mechanics in hydraulic
    /// coupling mode Off. The values were recorded before the PVT law moved to
    /// <c>Hydraulics.SubModels.Pvt.PolynomialPvt</c>, and that move reproduces them bit for bit.
    /// </summary>
    /// <remarks>
    /// The values include the known errors of the static model: the pressures follow MD rather than TVD,
    /// and dSigmaDx is still zero after construction. A correction of the static model changes them on
    /// purpose and records a new baseline here.
    /// </remarks>
    public class SimulatorFlowTests
    {
        private static GaussianDrillingProperty Value(double? mean) =>
            new() { GaussianValue = new GaussianDistribution { Mean = mean } };

        private static SimulatorDrillString CreateDrillString()
        {
            const int n = 150;
            const double od = 0.127, id = 0.1086, toolJointOd = 0.168, toolJointId = 0.0826;
            double outerArea = Math.PI / 4 * od * od, innerArea = Math.PI / 4 * id * id;
            var drillString = (SimulatorDrillString)RuntimeHelpers.GetUninitializedObject(typeof(SimulatorDrillString));
            drillString.ElementLength = Enumerable.Repeat(29.7, n).ToList();
            drillString.RelativeNodeDepth = Enumerable.Range(0, n + 1).Select(i => 150.0 + i * 29.7).ToList();
            drillString.ElementOuterArea = Enumerable.Repeat(outerArea, n).ToList();
            drillString.ElementInnerArea = Enumerable.Repeat(innerArea, n).ToList();
            drillString.ElementToolJointOuterArea = Enumerable.Repeat(Math.PI / 4 * toolJointOd * toolJointOd, n).ToList();
            drillString.ElementToolJointInnerArea = Enumerable.Repeat(Math.PI / 4 * toolJointId * toolJointId, n).ToList();
            drillString.ElementArea = Enumerable.Repeat(outerArea - innerArea, n).ToList();
            drillString.ElementWeightCorrectionFactor = Enumerable.Repeat(1.05, n).ToList();
            typeof(SimulatorDrillString).GetField(nameof(SimulatorDrillString.SteelDensity))!.SetValue(drillString, 7850.0);
            drillString.ToolJointLength = 0.5;
            return drillString;
        }

        private static SimulatorFlow CreateFlow(DrillingFluidDescription fluid, double pumpPressure, double wellheadPressure)
        {
            SimulatorDrillString drillString = CreateDrillString();
            var stations = new List<SurveyStation>
            {
                new() { MD = 0, Inclination = 0, Azimuth = 0, TVD = 0 },
                new() { MD = 800, Inclination = 0.2, Azimuth = 0.5, TVD = 790 },
                new() { MD = 2000, Inclination = 0.8, Azimuth = 0.9, TVD = 1700 },
                new() { MD = 4500, Inclination = 1.2, Azimuth = 1.0, TVD = 2600 },
            };
            var trajectory = new SimulatorTrajectory(drillString, new Trajectory { SurveyStationList = stations });
            var geothermal = new GeothermalProperties
            {
                GeothermalDataList = new List<GeothermalData>
                {
                    new() { VerticalDepth = 0, Temperature = 280, TemperatureGradient = 0.025 },
                    new() { VerticalDepth = 1500, Temperature = 317.5, TemperatureGradient = 0.03 },
                    new() { VerticalDepth = 3000, Temperature = 362.5, TemperatureGradient = 0.035 },
                }
            };
            var configuration = new Configuration
            {
                SensorDistanceFromBit = 63,
                SleeveDistancesFromBit = Vector<double>.Build.Dense(0),
                FluidDensity = 1500,
                BitDepth = 0, HoleDepth = 0, TopOfStringPosition = 0, SurfaceRPM = 0, TopOfStringVelocity = 0,
                DrillString = new DrillString(),
                DrillingFluidDescription = fluid,
                BitRadius = 0.1,
                PumpPressure = pumpPressure,
                WellheadPressure = wellheadPressure,
                UseBuoyancyFactor = true,
                GeothermalProperties = geothermal,
            };
            return new SimulatorFlow(configuration, trajectory, drillString);
        }

        private static void AssertPinned(double actual, double expected, string name) =>
            Assert.That(actual, Is.EqualTo(expected).Within(1e-12 * Math.Abs(expected)), name);

        [Test]
        public void ProfilesWithGivenPvtParametersAreUnchanged()
        {
            var fluid = new DrillingFluidDescription
            {
                FluidMassDensity = Value(1400),
                ReferenceTemperature = Value(300),
                FluidPVTParameters = new FluidPVTParameters { A0 = Value(1500), B0 = Value(-0.6), C0 = Value(-1.2e-6), D0 = Value(5.5e-9), E0 = Value(2.0e-14), F0 = Value(-5e-17) }
            };
            SimulatorFlow flow = CreateFlow(fluid, 2.5e7, 1e5);
            Assert.Multiple(() =>
            {
                AssertPinned(flow.StringPressure[150], 84570832.1408501, "StringPressure at the bit");
                AssertPinned(flow.StringDensity[150], 1319.9200809832537, "StringDensity at the bit");
                AssertPinned(flow.StringTemperature[0], 304.7411443037971, "StringTemperature at the top");
                AssertPinned(flow.StringTemperature[150], 450.05516230379897, "StringTemperature at the bit");
                AssertPinned(flow.AnnulusPressure[150], 59214639.33049099, "AnnulusPressure at the bit");
                AssertPinned(flow.AnnulusDensity[75], 1315.4347030300023, "AnnulusDensity at node 75");
                AssertPinned(flow.AnnulusTemperature[150], 425.31401800000185, "AnnulusTemperature at the bit");
                AssertPinned(flow.HydrostaticStringPressure[149], 34094605.523223706, "HydrostaticStringPressure at node 149");
                AssertPinned(flow.HydrostaticAnnulusPressure[149], 33877260.02708285, "HydrostaticAnnulusPressure at node 149");
                AssertPinned(flow.BuoyantWeightPerLength[10], 229.01781074405056, "BuoyantWeightPerLength at node 10");
                AssertPinned(flow.AxialBuoyancyForceChangeOfDiameters[10], -65668.1087994865, "AxialBuoyancyForceChangeOfDiameters at node 10");
                Assert.That(flow.dSigmaDx[10], Is.EqualTo(0.0), "dSigmaDx is computed before BuoyantWeightPerLength");
            });
        }

        [Test]
        public void ProfilesWithBrineAndBaseOilMixingAreUnchanged()
        {
            var fluid = new DrillingFluidDescription
            {
                FluidMassDensity = Value(null),
                ReferenceTemperature = Value(295),
                DrillingFluidComposition = new DrillingFluidComposition
                {
                    BrineProperies = new Brine
                    {
                        MassFraction = Value(0.3),
                        MassDensity = Value(1200),
                        PVTParameters = new BrinePVTParameters
                        {
                            S0 = Value(1050), S1 = Value(700), S2 = Value(-100), S3 = Value(50),
                            Bw = Value(-0.45), Cw = Value(-1.0e-6), Dw = Value(5.0e-9), Ew = Value(1.5e-14), Fw = Value(-3e-17)
                        }
                    },
                    BaseOilProperies = new BaseOil
                    {
                        MassFraction = Value(0.7),
                        MassDensity = Value(820),
                        PVTParameters = new BaseOilPVTParameters
                        {
                            A0 = Value(1050), B0 = Value(-0.7), C0 = Value(-2.0e-6), D0 = Value(9.0e-9), E0 = Value(3.0e-14), F0 = Value(-7e-17)
                        }
                    }
                }
            };
            SimulatorFlow flow = CreateFlow(fluid, 1.2e7, 2e5);
            Assert.Multiple(() =>
            {
                AssertPinned(flow.StringPressure[150], 59745401.905136295, "StringPressure at the bit");
                AssertPinned(flow.StringDensity[150], 1070.1434756739575, "StringDensity at the bit");
                AssertPinned(flow.StringTemperature[0], 293.85377989357386, "StringTemperature at the top");
                AssertPinned(flow.AnnulusPressure[150], 47589399.90679805, "AnnulusPressure at the bit");
                AssertPinned(flow.AnnulusDensity[75], 1053.4527466187237, "AnnulusDensity at node 75");
                AssertPinned(flow.HydrostaticAnnulusPressure[149], 27131605.513442967, "HydrostaticAnnulusPressure at node 149");
                AssertPinned(flow.BuoyantWeightPerLength[10], 238.23565934906543, "BuoyantWeightPerLength at node 10");
            });
        }
    }
}
