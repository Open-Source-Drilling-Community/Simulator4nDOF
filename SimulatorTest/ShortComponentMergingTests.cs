using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest
{
    /// <summary>
    /// Components shorter than <see cref="Configuration.MinimumElementLength"/> are merged with their neighbour.
    /// The test string has a 0.35 m bit (OD 0.2159 m) below a 1.8 m stabiliser (OD 0.2127 m).
    /// </summary>
    public class ShortComponentMergingTests
    {
        private const double BitLength = 0.35, StabiliserLength = 1.8, BitDiameter = 0.2159;

        private static Configuration Configuration(double minimumElementLength)
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Off);
            configuration.MinimumElementLength = minimumElementLength;
            return configuration;
        }

        private static double TotalLength(SimulatorDrillString d) => d.ElementLength.Sum() + d.InactiveElementLength.Sum();

        [Test]
        public void NoLateralElementIsShorterThanTheMinimum()
        {
            var merged = new SimulatorDrillString(Configuration(1.0));
            var unmerged = new SimulatorDrillString(Configuration(0.0));
            Assert.Multiple(() =>
            {
                Assert.That(unmerged.ElementLength[^1], Is.EqualTo(BitLength).Within(1e-12), "without merging, the bit is its own element");
                Assert.That(merged.ElementLength.Min(), Is.GreaterThanOrEqualTo(1.0));
                Assert.That(merged.ElementLength[^1], Is.EqualTo(BitLength + StabiliserLength).Within(1e-12), "the bit is merged with the stabiliser");
                Assert.That(merged.ElementLength.Count, Is.EqualTo(unmerged.ElementLength.Count - 1));
                Assert.That(TotalLength(merged), Is.EqualTo(TotalLength(unmerged)).Within(1e-9));
                Assert.That(merged.RelativeNodeDepth[^1], Is.EqualTo(unmerged.RelativeNodeDepth[^1]).Within(1e-9), "the bit node stays at the bit");
            });
        }

        [Test]
        public void MergedElementHasEquivalentProperties()
        {
            var m = new SimulatorDrillString(Configuration(1.0));
            var u = new SimulatorDrillString(Configuration(0.0));
            int bit = u.ElementLength.Count - 1, stabiliser = bit - 1, merged = m.ElementLength.Count - 1;
            double Sum(Func<SimulatorDrillString, int, double> f) => f(u, bit) + f(u, stabiliser);
            double length = m.ElementLength[merged];
            Assert.Multiple(() =>
            {
                Assert.That(m.ElementDensity[merged] * m.ElementArea[merged] * length,
                    Is.EqualTo(Sum((d, k) => d.ElementDensity[k] * d.ElementArea[k] * d.ElementLength[k])).Within(1e-9).Percent, "mass");
                Assert.That(m.ElementDensity[merged] * m.ElementPolarInertia[merged] * length,
                    Is.EqualTo(Sum((d, k) => d.ElementDensity[k] * d.ElementPolarInertia[k] * d.ElementLength[k])).Within(1e-9).Percent, "rotational inertia");
                Assert.That(length / (m.ElementYoungModuli[merged] * m.ElementArea[merged]),
                    Is.EqualTo(Sum((d, k) => d.ElementLength[k] / (d.ElementYoungModuli[k] * d.ElementArea[k]))).Within(1e-9).Percent, "axial flexibility");
                Assert.That(length / (m.ElementShearModuli[merged] * m.ElementPolarInertia[merged]),
                    Is.EqualTo(Sum((d, k) => d.ElementLength[k] / (d.ElementShearModuli[k] * d.ElementPolarInertia[k]))).Within(1e-9).Percent, "torsional flexibility");
                Assert.That(length / (m.ElementYoungModuli[merged] * m.ElementSecondMomentOfArea[merged]),
                    Is.EqualTo(Sum((d, k) => d.ElementLength[k] / (d.ElementYoungModuli[k] * d.ElementSecondMomentOfArea[k]))).Within(1e-9).Percent, "bending flexibility");
                Assert.That(m.ElementInnerArea[merged] * length, Is.EqualTo(Sum((d, k) => d.ElementInnerArea[k] * d.ElementLength[k])).Within(1e-9).Percent, "bore volume");
                Assert.That(m.ElementOuterArea[merged] * length, Is.EqualTo(Sum((d, k) => d.ElementOuterArea[k] * d.ElementLength[k])).Within(1e-9).Percent, "outer volume");
            });
        }

        [Test]
        public void ContactUsesTheLargestDiameter()
        {
            var m = new SimulatorDrillString(Configuration(1.0));
            int merged = m.ElementLength.Count - 1;
            Assert.Multiple(() =>
            {
                Assert.That(m.ElementOuterRadius[merged], Is.EqualTo(0.5 * BitDiameter).Within(1e-12));
                Assert.That(m.NodeOuterRadius[^1], Is.EqualTo(0.5 * BitDiameter).Within(1e-12), "bit node");
                Assert.That(m.NodeOuterRadius[^2], Is.EqualTo(0.5 * BitDiameter).Within(1e-12), "top node of the merged element");
                Assert.That(m.ElementToolJointOuterArea[merged], Is.EqualTo(0.25 * Math.PI * BitDiameter * BitDiameter).Within(1e-12));
            });
        }

        [Test]
        public void SuggestedTimeStepFollowsTheShortestStiffElement()
        {
            // The 0.35 m bit element sets a stable step below the fixed 1e-4 s inner step, and the run diverges;
            // merged with the stabiliser, the suggested step is above it
            var merged = new SimulationParameters(Configuration(1.0));
            var unmerged = new SimulationParameters(Configuration(0.0));
            TestContext.Out.WriteLine($"inner step {merged.InnerLoopTimeStep:G3} s; suggested {merged.SuggestedInnerLoopTimeStep:G3} s merged, {unmerged.SuggestedInnerLoopTimeStep:G3} s unmerged");
            Assert.Multiple(() =>
            {
                Assert.That(unmerged.SuggestedInnerLoopTimeStep, Is.LessThan(unmerged.InnerLoopTimeStep));
                Assert.That(merged.SuggestedInnerLoopTimeStep, Is.GreaterThan(merged.InnerLoopTimeStep));
            });
        }

        [Test]
        public void ActivatedElementsTakeTheirOwnSecondMomentOfArea()
        {
            // The active string ends at the top of the jar, so the old top element differs from the inactive ones
            double belowHeavyWeight = HydraulicFixtures.DrillString().DrillStringSectionList
                .TakeWhile(section => section.Name != "Heavy-weight drill pipe")
                .Sum(section => section.Count * section.SectionComponentList.Sum(component => component.Length));
            Configuration configuration = Configuration(1.0);
            configuration.TopOfStringPosition = configuration.BitDepth - belowHeavyWeight + 1e-3;
            var parameters = new SimulationParameters(configuration);
            SimulatorDrillString d = parameters.Drillstring;
            double oldTop = d.ElementSecondMomentOfArea[0];
            int count = d.InactiveAxialElementLateralCount[0];
            List<double> inactive = d.InactiveElementSecondMomentOfArea.Take(count).ToList();
            var (added, _) = parameters.AddNewElement();
            inactive.Reverse();   // each activated element is inserted at the top
            Assert.Multiple(() =>
            {
                Assert.That(added, Is.EqualTo(count));
                Assert.That(inactive, Has.None.EqualTo(oldTop).Within(1e-15), "the test needs an old top element that differs");
                Assert.That(d.ElementSecondMomentOfArea.Take(count).ToList(), Is.EqualTo(inactive).Within(1e-15));
            });
        }

        [Test]
        public void MergedStringStaysHealthy()
        {
            // With the 0.35 m bit element the lumped model diverged after 0.12 s
            Configuration configuration = Configuration(1.0);
            var parameters = new SimulationParameters(configuration);
            var solver = new Simulator.Solver(parameters, in configuration);
            Output output = null!;
            for (int step = 0; step < 300; step++)
            {
                (_, output, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = 0.0, FlowRate = 0.0 });
                if (!output.SimulationHealthy)
                    Assert.Fail($"diverged at outer step {step}");
            }
            Assert.That(output.SimulationHealthy);
        }
    }
}
