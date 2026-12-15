using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.BitRockModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.SimulatorModels;
using NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest
{
    /// <summary>
    /// The bit-rock interaction: the weight on bit acts on the bit, the Detournay cutting forces and depth of cut,
    /// and the on-bottom condition. The well and the string are those of <see cref="HydraulicFixtures"/>.
    /// </summary>
    public class BitRockTests
    {
        private static (SimulationParameters Parameters, Configuration Configuration) Build(Action<Configuration>? change = null)
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Off);
            change?.Invoke(configuration);
            return (new SimulationParameters(configuration), configuration);
        }

        /// <summary>A bit-rock model that applies a fixed weight on bit, on or off bottom.</summary>
        private sealed class FixedWeightBit : IBitRock
        {
            private readonly double weight;
            public FixedWeightBit(double weight) => this.weight = weight;
            public void CalculateInteractionForce(State state, in SimulationParameters simulationParameters, in BitInternalForces bitInternalForces)
            {
                state.TorqueOnBit = 0.0;
                state.WeightOnBit = weight;
            }
            public void ManageStickingOnBottom(State state, in SimulationParameters parameters, in BitInternalForces bitInternalForces) { }
        }

        private static double BitAxialAccelerationAtRest(SimulationParameters parameters, double weightOnBit)
        {
            IBitRock bitRock = new FixedWeightBit(weightOnBit);
            var state = new State(in parameters);
            var model = new LumpedElementModel(in parameters, in bitRock);
            model.PrepareModel(in state, in parameters);
            model.CalculateAccelerations(state, in parameters);
            return state.ZAcceleration[parameters.NumberOfAxialNodes - 1];
        }

        [Test]
        public void WeightOnBitResistsTheBit()
        {
            var (parameters, _) = Build();
            double free = BitAxialAccelerationAtRest(parameters, 0.0);
            double loaded = BitAxialAccelerationAtRest(parameters, 10e3);
            double twiceLoaded = BitAxialAccelerationAtRest(parameters, 20e3);
            Assert.Multiple(() =>
            {
                Assert.That(loaded - free, Is.LessThan(0.0), "a positive weight on bit pushes the bit up");
                Assert.That(twiceLoaded - free, Is.EqualTo(2.0 * (loaded - free)).Within(1e-9 * Math.Abs(loaded - free)), "linear in the weight on bit");
            });
        }

        /// <summary>
        /// Weight and torque on bit of a bit on bottom, turning at <paramref name="omega"/>, with the depth of cut
        /// <paramref name="depthOfCut"/> per blade, pressed by the string with <paramref name="push"/>.
        /// </summary>
        private static (double Weight, double Torque) Detournay(double omega, double depthOfCut, double push = 1e6)
        {
            var (parameters, configuration) = Build();
            var state = new State(in parameters);
            state.BitOnBotton = true;
            state.AngularVelocity[state.AngularVelocity.Count - 1] = omega;
            state.DepthOfCut[state.DepthOfCut.Count - 1] = depthOfCut;
            new Detournay(parameters.Drillstring, configuration).CalculateInteractionForce(state, in parameters, new BitInternalForces { ElasticAxialForce = push, AxialForceSum = push });
            return (state.WeightOnBit, state.TorqueOnBit);
        }

        [Test]
        public void DetournayCuttingForcesFollowTheRockStrength()
        {
            // W_c = ζ·ε·a·d and T_c = ε·a²·d/2·reg(ω), with d = N·l the depth of cut per revolution
            var (parameters, configuration) = Build();
            const double omega = 12.0, depthOfCut = 0.5e-3, zeta = 0.8;
            double a = parameters.Drillstring.BitRadius, epsilon = configuration.RockStrengthEpsilon, d = configuration.PdcBladeNo * depthOfCut;
            double reg = omega / Math.Sqrt(omega * omega + Math.Pow(2 * Math.PI * 0.2, 2));
            var cutting = Detournay(omega, depthOfCut);
            var frictionOnly = Detournay(omega, 0.0);
            Assert.Multiple(() =>
            {
                Assert.That(frictionOnly.Weight, Is.EqualTo(a * configuration.BitWearLength * 60e6).Within(1e-9).Percent, "contact (wear flat) weight on bit");
                Assert.That(cutting.Weight - frictionOnly.Weight, Is.EqualTo(zeta * epsilon * a * d).Within(1e-9).Percent, "cutting weight on bit");
                Assert.That(cutting.Torque - frictionOnly.Torque, Is.EqualTo(epsilon * a * a * d / 2.0 * reg).Within(1e-9).Percent, "cutting torque on bit");
            });
        }

        [Test]
        public void ContactWeightIsAReaction()
        {
            // Pressed less than a·l·σ, the wear flats carry the whole push and the bit does not cut; not pressed,
            // they carry nothing
            var (parameters, configuration) = Build();
            double fullContact = parameters.Drillstring.BitRadius * configuration.BitWearLength * 60e6;
            Assert.Multiple(() =>
            {
                Assert.That(Detournay(12.0, 0.0, 0.5 * fullContact).Weight, Is.EqualTo(0.5 * fullContact).Within(1e-9).Percent);
                Assert.That(Detournay(12.0, 0.0, 0.0).Weight, Is.EqualTo(0.0));
                Assert.That(Detournay(12.0, 0.0, -1e4).Weight, Is.EqualTo(0.0), "a string that pulls the bit up");
                Assert.That(Detournay(12.0, 0.0, 0.0).Torque, Is.LessThan(Detournay(12.0, 0.0, fullContact).Torque), "the contact torque follows the contact weight");
            });
        }

        [Test]
        public void DepthOfCutReachesTheSteadyValue()
        {
            // At constant ω and bit velocity V, each blade cuts l = 2π·V/(N·ω)
            var (parameters, configuration) = Build();
            const double omega = 12.0, velocity = 0.01;
            var state = new State(in parameters);
            state.BitOnBotton = true;
            state.AngularVelocity[state.AngularVelocity.Count - 1] = omega;
            state.ZVelocity[state.ZVelocity.Count - 1] = velocity;
            var bit = new Detournay(parameters.Drillstring, configuration);
            for (int step = 0; step < (int)(2.0 / parameters.InnerLoopTimeStep); step++)
                bit.CalculateInteractionForce(state, in parameters, new BitInternalForces());
            Assert.That(state.DepthOfCut[state.DepthOfCut.Count - 1],
                Is.EqualTo(2 * Math.PI * velocity / (configuration.PdcBladeNo * omega)).Within(1e-6).Percent);
        }

        [TestCase(0.5e-3, true)]
        [TestCase(2.0e-3, false)]
        public void BitIsOnBottomWithinTheTolerance(double heightAboveBottom, bool onBottom)
        {
            var (parameters, configuration) = Build(c => c.HoleDepth = c.BitDepth + heightAboveBottom);
            var solver = new Solver(parameters, in configuration);
            var (state, _, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 0.0, TopOfStringVelocity = 0.0, FlowRate = 0.0 });
            Assert.That(state.BitOnBotton, Is.EqualTo(onBottom), $"bit {(state.HoleDepth - state.BitDepth) * 1000:F3} mm above the bottom");
        }

        [Test]
        public void BitDrillsWhenTheStringIsLowered()
        {
            // On bottom at 120 rpm, with the top lowered at 0.05 m/s: the string compresses until the weight on bit
            // exceeds the contact component and the bit cuts
            const double omega = 4 * Math.PI, topVelocity = 0.05;
            var (parameters, configuration) = Build(c =>
            {
                c.HoleDepth = c.BitDepth;
                c.SurfaceRPM = omega;
                c.TopOfStringVelocity = topVelocity;
                c.CoulombKineticFriction = 0.0;
                c.CoulombStaticFriction = 0.0;
            });
            var solver = new Solver(parameters, in configuration);
            State state = null!;
            Output output = null!;
            double startDepth = double.NaN;
            for (int step = 0; step < 2000; step++)
            {
                (state, output, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = omega, TopOfStringVelocity = topVelocity, FlowRate = 0.0 });
                if (step == 0)
                    startDepth = state.BitDepth;
                Assert.That(output.SimulationHealthy, $"diverged at step {step}");
            }
            double contactWeight = parameters.Drillstring.BitRadius * configuration.BitWearLength * 60e6;
            TestContext.Out.WriteLine($"bit advanced {(state.BitDepth - startDepth) * 1000:F1} mm, WOB {state.WeightOnBit / 1000:F1} kN, TOB {state.TorqueOnBit / 1000:F2} kN·m, bit {state.AngularVelocity[^1]:F2} rad/s");
            Assert.Multiple(() =>
            {
                Assert.That(state.BitOnBotton);
                Assert.That(state.BitDepth - startDepth, Is.GreaterThan(5e-3), "the bit advances");
                Assert.That(state.WeightOnBit, Is.GreaterThan(contactWeight), "the bit cuts");
                Assert.That(state.TorqueOnBit, Is.GreaterThan(0.0));
                Assert.That(state.AngularVelocity[^1], Is.EqualTo(omega).Within(25).Percent);
            });
        }
    }
}
