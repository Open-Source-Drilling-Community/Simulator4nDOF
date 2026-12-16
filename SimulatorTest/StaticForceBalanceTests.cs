using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.BitRockModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.SimulatorModels;
using NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest
{
    /// <summary>
    /// Stage S of the hydraulic integration plan: the static tension of the mechanics against a force balance
    /// written independently of <see cref="SimulatorFlow"/> and <see cref="LumpedElementModel.PrepareModel"/>.
    /// </summary>
    /// <remarks>
    /// The balance works on the raw parts of the string, not on the merged elements of the model. From the bit
    /// up, the true axial force in the steel takes:
    /// <list type="bullet">
    ///   <item>the pressure on the bottom end of the bit, −p·(A_o − A_i);</item>
    ///   <item>the pressure on every shoulder where a part meets the next one,
    ///         ΔT = −p·(A_o,above − A_o,below) + p·(A_i,above − A_i,below);</item>
    ///   <item>the weight of the steel along the string axis, ρ_s·g·A·cos θ per metre.</item>
    /// </list>
    /// The pressures are gauge pressures of a column at rest, integrated here along TVD with the PVT law and the
    /// geothermal temperature of the fixture. The effective tension is then T_true + p_a·A_o − p_i·A_i, with
    /// the areas of the part at the point. The model's static tension is an effective tension: it integrates
    /// the buoyant weight, which holds these pressure forces (Archimedes), and must match the balance at every
    /// node. The part of the string above the surface datum stands in air. The remaining differences are the
    /// Poisson term of the 1 bar surface pressures, (1 − 2ν)·(A_o − A_i)·1 bar, 1.4 kN across the 8½-in. bit and
    /// stabiliser, and the element-wise integration of cos θ.
    /// </remarks>
    public class StaticForceBalanceTests
    {
        private const double Gravity = 9.81;
        private const double SteelDensity = 7850.0;
        private const double AtmosphericPressure = 1e5;

        /// <summary>No contact at the bit: the string hangs off bottom.</summary>
        private sealed class NoBitContact : IBitRock
        {
            public void CalculateInteractionForce(State state, in SimulationParameters simulationParameters, in BitInternalForces bitInternalForces)
            {
                state.TorqueOnBit = 0.0;
                state.WeightOnBit = 0.0;
            }
            public void ManageStickingOnBottom(State state, in SimulationParameters parameters, in BitInternalForces bitInternalForces) { }
        }

        public enum WellPath { Vertical, Deviated }
        public enum StringKind
        {
            /// <summary>The BHA and the drill pipe of the fixture, with tool joints and diameter steps.</summary>
            BhaWithToolJoints,
            /// <summary>Plain drill-pipe body from the bit to the top: no tool joint and no diameter step.</summary>
            PlainPipe
        }

        private static Trajectory VerticalTrajectory() => new()
        {
            SurveyStationList = new List<SurveyStation>
            {
                new() { MD = 0.0, Inclination = 0.0, Azimuth = 0.5, TVD = 0.0 },
                new() { MD = 4300.0, Inclination = 0.0, Azimuth = 0.5, TVD = 4300.0 }
            }
        };

        private static DrillString PlainPipe()
        {
            const double outer = 0.127, inner = 0.1086;
            return new DrillString
            {
                Name = "Plain pipe",
                DrillStringSectionList = new List<DrillStringSection>
                {
                    HydraulicFixtures.Section("Bit", 1, DrillStringComponentTypes.Bit, HydraulicFixtures.Part("Bit", 0.35, outer, inner)),
                    HydraulicFixtures.Section("Drill pipe", 450, DrillStringComponentTypes.DrillPipe, HydraulicFixtures.Part("Body", 9.5, outer, inner)),
                }
            };
        }

        private static Configuration Configure(WellPath path, StringKind kind)
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Off);
            if (path == WellPath.Vertical)
                configuration.Trajectory = VerticalTrajectory();
            if (kind == StringKind.PlainPipe)
                configuration.DrillString = PlainPipe();
            return configuration;
        }

        /// <summary>The tension at the lateral nodes of a string at rest, as the mechanics computes it.</summary>
        private static double[] ModelTension(SimulationParameters parameters)
        {
            var state = new State(in parameters);
            var model = new LumpedElementModel(in parameters, new NoBitContact());
            model.PrepareModel(in state, in parameters);
            model.CalculateAccelerations(state, in parameters);
            return Enumerable.Range(0, parameters.NumberOfElements + 1).Select(i => state.Tension[i + 1]).ToArray();
        }

        /// <summary>Gauge pressure of the mud column at rest against TVD, integrated with RK4 in 1 m steps.</summary>
        private static Func<double, double> ColumnPressure(double maximumVerticalDepth)
        {
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            double Temperature(double z) => HydraulicFixtures.SurfaceTemperature + HydraulicFixtures.GeothermalGradient * z;
            double Gradient(double z, double p) => Gravity * pvt.Density(p, Temperature(z));
            int count = (int)Math.Ceiling(maximumVerticalDepth) + 2;
            var pressure = new double[count];
            pressure[0] = AtmosphericPressure;
            for (int k = 1; k < count; k++)
            {
                double z = k - 1, p = pressure[k - 1];
                double k1 = Gradient(z, p), k2 = Gradient(z + 0.5, p + 0.5 * k1), k3 = Gradient(z + 0.5, p + 0.5 * k2), k4 = Gradient(z + 1.0, p + k3);
                pressure[k] = p + (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
            }
            return z =>
            {
                if (z <= 0.0)
                    return 0.0;
                int k = Math.Min((int)Math.Floor(z), count - 2);
                return pressure[k] + (z - k) * (pressure[k + 1] - pressure[k]) - AtmosphericPressure;
            };
        }

        /// <summary>Linear interpolation in a table, held constant beyond its ends.</summary>
        private static Func<double, double> Interpolation(double[] x, double[] y) => value =>
        {
            if (value <= x[0])
                return y[0];
            for (int i = 1; i < x.Length; i++)
                if (value <= x[i])
                    return y[i - 1] + (value - x[i - 1]) * (y[i] - y[i - 1]) / (x[i] - x[i - 1]);
            return y[^1];
        };

        /// <summary>
        /// The effective tension at the given MDs (sorted from the bit up) of the string of the configuration,
        /// with its bit at <paramref name="bitDepth"/> and its top at <paramref name="topDepth"/>.
        /// </summary>
        private static double[] ForceBalance(Configuration configuration, double bitDepth, double topDepth, double[] queries)
        {
            var stations = configuration.Trajectory.SurveyStationList;
            double[] stationDepth = stations.Select(s => s.MD!.Value).ToArray();
            Func<double, double> inclination = Interpolation(stationDepth, stations.Select(s => s.Inclination!.Value).ToArray());
            Func<double, double> verticalDepth = Interpolation(stationDepth, stations.Select(s => s.TVD!.Value).ToArray());
            Func<double, double> pressure = ColumnPressure(stations.Max(s => s.TVD!.Value));
            double PressureAt(double md) => md <= 0.0 ? 0.0 : pressure(verticalDepth(md));

            // The parts from the bit up
            var parts = new List<(double Length, double Outer, double Inner)>();
            foreach (DrillStringSection section in configuration.DrillString.DrillStringSectionList)
                for (int n = 0; n < section.Count; n++)
                    foreach (DrillStringComponent component in section.SectionComponentList)
                        foreach (DrillStringComponentPart part in component.PartList)
                            parts.Add((part.TotalLength, 0.25 * Math.PI * part.OuterDiameter * part.OuterDiameter,
                                       0.25 * Math.PI * part.InnerDiameter * part.InnerDiameter));

            var result = new double[queries.Length];
            int next = 0;
            double trueTension = 0.0, depth = bitDepth, outerBelow = 0.0, innerBelow = 0.0;
            // The effective tension at the queries at or below the current depth, with the areas of the current part
            void Record(double outer, double inner)
            {
                while (next < queries.Length && queries[next] >= depth - 1e-9)
                {
                    double pq = PressureAt(queries[next]);
                    result[next] = trueTension + pq * outer - pq * inner;
                    next++;
                }
            }
            foreach (var (length, outer, inner) in parts)
            {
                // Shoulder at the bottom of the part (the bottom end of the bit for the first one)
                double p = PressureAt(depth);
                trueTension += -p * (outer - outerBelow) + p * (inner - innerBelow);
                Record(outer, inner);
                double top = Math.Max(depth - length, topDepth);
                // Steel weight along the axis, by the midpoint rule in steps of at most 0.25 m, stopping at the queries
                while (depth > top + 1e-12)
                {
                    double stepEnd = Math.Max(top, depth - 0.25);
                    if (next < queries.Length && queries[next] > stepEnd && queries[next] < depth)
                        stepEnd = queries[next];
                    trueTension += SteelDensity * Gravity * (outer - inner) * Math.Cos(inclination(0.5 * (depth + stepEnd))) * (depth - stepEnd);
                    depth = stepEnd;
                    Record(outer, inner);
                }
                outerBelow = outer;
                innerBelow = inner;
                if (depth <= topDepth + 1e-12)
                    break;
            }
            Assert.That(next, Is.EqualTo(queries.Length), "every query lies on the string");
            return result;
        }

        /// <summary>Compares the model's tension at every node with the force balance; returns the largest difference.</summary>
        private static double CompareWithForceBalance(SimulationParameters parameters, Configuration configuration, string label)
        {
            double[] model = ModelTension(parameters);
            List<double> nodeDepth = parameters.Drillstring.RelativeNodeDepth;
            int last = parameters.NumberOfElements;
            // From the bit up
            double[] queries = Enumerable.Range(0, last + 1).Select(i => nodeDepth[last - i]).ToArray();
            double[] balance = ForceBalance(configuration, nodeDepth[last], nodeDepth[0], queries);
            double hookload = balance[^1];
            double largest = 0.0;
            int worst = 0;
            for (int k = 0; k <= last; k++)
            {
                double difference = Math.Abs(model[last - k] - balance[k]);
                if (difference > largest)
                {
                    largest = difference;
                    worst = last - k;
                }
            }
            TestContext.Out.WriteLine($"{label}: hookload {hookload / 1e3:F1} kN (model {model[0] / 1e3:F1} kN), largest difference {largest / 1e3:F2} kN at node {worst}, MD {nodeDepth[worst]:F1} m");
            Assert.Multiple(() =>
            {
                Assert.That(hookload, Is.GreaterThan(3e5), "a heavy string: the test is not trivial");
                for (int k = 0; k <= last; k++)
                    Assert.That(model[last - k], Is.EqualTo(balance[k]).Within(1.5e3 + 5e-4 * hookload), $"{label}: node {last - k}, MD {queries[k]:F1} m");
            });
            return largest;
        }

        [Test]
        public void StaticTensionMatchesAnIndependentForceBalance([Values] WellPath path, [Values] StringKind kind)
        {
            Configuration configuration = Configure(path, kind);
            var parameters = new SimulationParameters(configuration);
            CompareWithForceBalance(parameters, configuration, $"{path}, {kind}");
        }

        [Test]
        public void ForceBalanceSeesThePressureForces()
        {
            // The balance itself: the steel weight alone, without the pressure forces, is far above the buoyed
            // weight, so a model that left them out, or counted them twice, would fail the comparison
            Configuration configuration = Configure(WellPath.Vertical, StringKind.BhaWithToolJoints);
            var parameters = new SimulationParameters(configuration);
            List<double> nodeDepth = parameters.Drillstring.RelativeNodeDepth;
            double bit = nodeDepth[^1], top = nodeDepth[0];
            double hookload = ForceBalance(configuration, bit, top, new[] { top })[0];
            double steelWeight = 0.0;
            for (int k = 0; k < parameters.NumberOfElements; k++)
                steelWeight += SteelDensity * Gravity * parameters.Drillstring.ElementArea[k] * parameters.Drillstring.ElementLength[k];
            double meanDensity = parameters.Flow.AnnulusDensity.Average();
            Assert.That(hookload, Is.EqualTo(steelWeight * (1.0 - meanDensity / SteelDensity)).Within(1).Percent,
                "vertical well: the hookload is the steel weight times the buoyancy factor");
        }

        [Test]
        public void NewElementKeepsTheStaticPressuresAndTheForceBalance()
        {
            Configuration configuration = Configure(WellPath.Deviated, StringKind.BhaWithToolJoints);
            var parameters = new SimulationParameters(configuration);
            var solver = new Solver(parameters, in configuration);
            int before = parameters.NumberOfElements;
            solver.AddNewLumpedElement();
            Assert.That(parameters.NumberOfElements, Is.GreaterThan(before), "an element was added at the top");
            SimulatorFlow flow = parameters.Flow;
            Assert.Multiple(() =>
            {
                // The reference depths moved down by the new element: the pressures follow them as their hydrostatic parts do
                for (int i = 0; i <= parameters.NumberOfElements; i++)
                {
                    Assert.That(flow.AnnulusPressure[i] - flow.HydrostaticAnnulusPressure[i], Is.EqualTo(configuration.WellheadPressure).Within(100.0), $"annulus at node {i}");
                    Assert.That(flow.StringPressure[i] - flow.HydrostaticStringPressure[i], Is.EqualTo(configuration.PumpPressure).Within(100.0), $"string at node {i}");
                }
            });
            CompareWithForceBalance(parameters, configuration, "after a new element");
        }
    }
}
