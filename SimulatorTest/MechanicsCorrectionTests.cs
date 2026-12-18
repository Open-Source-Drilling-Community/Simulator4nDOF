using MathNet.Numerics.LinearAlgebra;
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
    /// Checks the corrections of the mechanical model against physics that does not depend on the
    /// implementation: the sign of the torque on bit, the bending stiffness, the static tension of a hanging
    /// string, the static pressures along TVD, the gross outer area, the non-uniform second derivative, a lateral node
    /// on the hole axis, a string at rest without rotation and the stator of the mud motor.
    /// The well and the string are those of <see cref="HydraulicFixtures"/>, with the bit 10 m off bottom.
    /// </summary>
    public class MechanicsCorrectionTests
    {
        private static (SimulationParameters Parameters, Configuration Configuration) Build()
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Off);
            return (new SimulationParameters(configuration), configuration);
        }

        /// <summary>A bit-rock model that applies a fixed torque on bit, on or off bottom.</summary>
        private sealed class FixedTorqueBit : IBitRock
        {
            private readonly double torque;
            public FixedTorqueBit(double torque) => this.torque = torque;
            public void CalculateInteractionForce(State state, in SimulationParameters simulationParameters, in BitInternalForces bitInternalForces)
            {
                state.TorqueOnBit = torque;
                state.WeightOnBit = 0.0;
            }
            public void ManageStickingOnBottom(State state, in SimulationParameters parameters, in BitInternalForces bitInternalForces) { }
        }

        /// <summary>The accelerations of a string at rest, after an optional change of its state.</summary>
        private static State AccelerationsAtRest(SimulationParameters parameters, IBitRock bitRock, Action<State>? prepare = null)
        {
            var state = new State(in parameters);
            prepare?.Invoke(state);
            var model = new LumpedElementModel(in parameters, in bitRock);
            model.PrepareModel(in state, in parameters);
            model.CalculateAccelerations(state, in parameters);
            return state;
        }

        [Test]
        public void TorqueOnBitResistsTheRotation()
        {
            var (parameters, _) = Build();
            int bit = parameters.NumberOfAxialNodes - 1;
            double free = AccelerationsAtRest(parameters, new FixedTorqueBit(0.0)).AngularAcceleration[bit];
            double loaded = AccelerationsAtRest(parameters, new FixedTorqueBit(1000.0)).AngularAcceleration[bit];
            double twiceLoaded = AccelerationsAtRest(parameters, new FixedTorqueBit(2000.0)).AngularAcceleration[bit];
            Assert.Multiple(() =>
            {
                Assert.That(loaded - free, Is.LessThan(0.0), "a positive torque on bit decelerates the bit");
                Assert.That(twiceLoaded - free, Is.EqualTo(2.0 * (loaded - free)).Within(1e-9 * Math.Abs(loaded - free)), "linear in the torque on bit");
            });
        }

        [Test]
        public void StuckBitOffBottomTakesTheElasticTorque()
        {
            // The string at rest, twisted above the bit: the stuck bit takes the elastic torque as its reaction,
            // and the net torque on the bit node vanishes (with the old sign it doubled)
            var (parameters, configuration) = Build();
            parameters.Input.StickingBoolean = true;
            int bit = parameters.NumberOfAxialNodes - 1;
            IBitRock bitRock = new Detournay(parameters.Drillstring, configuration);
            State state = AccelerationsAtRest(parameters, bitRock, s =>
            {
                s.BitOnBotton = false;
                s.AngularDisplacement[bit - 1] = 0.05;
            });
            Assert.Multiple(() =>
            {
                Assert.That(state.TorqueOnBit, Is.GreaterThan(100.0), "the twist loads the bit");
                Assert.That(Math.Abs(state.AngularAcceleration[bit]), Is.LessThan(1e-9 * state.TorqueOnBit), "no net torque on the stuck bit");
                Assert.That(state.AngularAcceleration[bit - 1], Is.LessThan(0.0), "the node above the bit springs back");
            });
        }

        [Test]
        public void LateralBendingStiffnessIsPiToTheFourthEIOverTwoLCubed()
        {
            const double youngModulus = 2.07e11, secondMomentOfArea = 4.5e-6, length = 6.0;
            double stiffness = LumpedElementModel.LateralBendingStiffness(youngModulus, secondMomentOfArea, length);
            Assert.Multiple(() =>
            {
                Assert.That(stiffness, Is.EqualTo(Math.Pow(Math.PI, 4) * youngModulus * secondMomentOfArea / (2.0 * Math.Pow(length, 3))).Within(1e-9).Percent);
                Assert.That(LumpedElementModel.LateralBendingStiffness(youngModulus, secondMomentOfArea, 2.0 * length), Is.EqualTo(stiffness / 8.0).Within(1e-9).Percent, "k_b ∝ 1/L³ [N/m]");
            });
        }

        /// <remarks>
        /// Checked at the top and at the bit only. <see cref="StaticForceBalanceTests"/> checks every node against
        /// an independent force balance.
        /// </remarks>
        [Test]
        public void StaticTensionOfAHangingStringIsItsAxialBuoyedWeight()
        {
            var (parameters, configuration) = Build();
            IBitRock bitRock = new Detournay(parameters.Drillstring, configuration);
            State state = AccelerationsAtRest(parameters, bitRock);
            SimulatorDrillString drillString = parameters.Drillstring;
            int elements = parameters.NumberOfElements;
            // Same fluid inside and outside (pump and wellhead pressures are equal): BF = 1 − ρ_f/ρ_s
            double axialBuoyedWeight = 0.0;
            for (int k = 0; k < elements; k++)
            {
                double fluidDensity = parameters.Flow.AnnulusDensity[k];
                double weightPerLength = 9.81 * (drillString.SteelDensity - fluidDensity) * drillString.ElementArea[k] * drillString.ElementWeightCorrectionFactor[k];
                double inclination = 0.5 * (parameters.Trajectory.InterpolatedThetaAtNode[k] + parameters.Trajectory.InterpolatedThetaAtNode[k + 1]);
                axialBuoyedWeight += weightPerLength * Math.Cos(inclination) * drillString.ElementLength[k];
            }
            double top = state.Tension[1];
            double bit = state.Tension[elements + 1];
            Assert.Multiple(() =>
            {
                Assert.That(axialBuoyedWeight, Is.GreaterThan(5e5), "a heavy string: the test is not trivial");
                Assert.That(top, Is.EqualTo(axialBuoyedWeight).Within(1).Percent, "tension at the top");
                Assert.That(Math.Abs(bit), Is.LessThan(0.01 * axialBuoyedWeight), "tension at the bit");
            });
        }

        [Test]
        public void StaticPressuresFollowTheVerticalDepthFromTheSurface()
        {
            var (parameters, configuration) = Build();
            SimulatorFlow flow = parameters.Flow;
            int last = parameters.NumberOfElements;
            double bitVerticalDepth = parameters.Trajectory.InterpolatedVerticalDepthAtNode[last];
            double minimumDensity = flow.AnnulusDensity.Minimum(), maximumDensity = flow.AnnulusDensity.Maximum();
            Assert.Multiple(() =>
            {
                Assert.That(parameters.Drillstring.RelativeNodeDepth[last] - bitVerticalDepth, Is.GreaterThan(500.0), "a deviated well: MD and TVD differ");
                // Hydrostatic pressure at the bit between ρ_min·g·z and ρ_max·g·z
                double annulusColumn = flow.AnnulusPressure[last] - configuration.WellheadPressure;
                Assert.That(annulusColumn, Is.InRange(9.81 * minimumDensity * bitVerticalDepth * 0.999, 9.81 * maximumDensity * bitVerticalDepth * 1.001), "annulus pressure at the bit");
                // Pressures minus their hydrostatic parts are the surface pressures at every node, the bit included
                for (int i = 0; i <= last; i++)
                {
                    Assert.That(flow.AnnulusPressure[i] - flow.HydrostaticAnnulusPressure[i], Is.EqualTo(configuration.WellheadPressure).Within(100.0), $"annulus at node {i}");
                    Assert.That(flow.StringPressure[i] - flow.HydrostaticStringPressure[i], Is.EqualTo(configuration.PumpPressure).Within(100.0), $"string at node {i}");
                }
                // The axial weight gradient is that of the buoyant weight just computed
                for (int i = 0; i < last; i++)
                {
                    double inclination = 0.5 * (parameters.Trajectory.InterpolatedThetaAtNode[i] + parameters.Trajectory.InterpolatedThetaAtNode[i + 1]);
                    Assert.That(flow.dSigmaDx[i], Is.EqualTo(flow.BuoyantWeightPerLength[i] * Math.Cos(inclination)).Within(1e-9).Percent, $"dSigmaDx of element {i}");
                }
            });
        }

        [Test]
        public void OuterAreaIsTheGrossAreaOfTheOuterDiameter()
        {
            var (parameters, _) = Build();
            SimulatorDrillString drillString = parameters.Drillstring;
            const double collarOuterDiameter = 0.1651;
            Assert.Multiple(() =>
            {
                for (int k = 0; k < drillString.ElementArea.Count; k++)
                    Assert.That(drillString.ElementOuterArea[k] - drillString.ElementInnerArea[k], Is.EqualTo(drillString.ElementArea[k]).Within(1e-9).Percent, $"A_o − A_i = A for element {k}");
                int collar = drillString.ElementOuterRadius.FindIndex(r => Math.Abs(r - 0.5 * collarOuterDiameter) < 1e-12);
                Assert.That(collar, Is.GreaterThanOrEqualTo(0), "a collar element");
                Assert.That(drillString.ElementOuterArea[collar], Is.EqualTo(0.25 * Math.PI * collarOuterDiameter * collarOuterDiameter).Within(1e-9).Percent, "collar outer area");
                // The elements above the top of the string are drill pipe, as the top active element
                Assert.That(drillString.InactiveElementToolJointOuterArea, Is.Not.Empty, "inactive drill pipe above the top of the string");
                Assert.That(drillString.InactiveElementToolJointOuterArea[0], Is.EqualTo(drillString.ElementToolJointOuterArea[0]).Within(1e-12).Percent, "inactive tool-joint outer area");
            });
        }

        [Test]
        public void SecondDerivativeOfAQuadraticIsExactOnANonUniformGrid()
        {
            double[] x = { 0.0, 0.7, 2.0, 2.4, 4.1, 7.0 };
            List<double> dx = x.Skip(1).Zip(x, (b, a) => b - a).ToList();
            Vector<double> values = Vector<double>.Build.DenseOfEnumerable(x.Select(v => 3.0 * v * v - 2.0 * v + 1.0));
            Vector<double> secondDerivative = Utilities.ComputeSecondDerivative(values, dx);
            Assert.That(secondDerivative.ToArray(), Is.All.EqualTo(6.0).Within(1e-9));
        }

        [Test]
        public void ALateralNodeAtTheCentreWithANegativeZeroStaysFinite()
        {
            // A node exactly on the hole axis has no whirl direction; one with a coordinate of −0.0 has
            // Atan2(0, −0) = π, and must still give finite accelerations
            var (parameters, _) = Build();
            State state = AccelerationsAtRest(parameters, new FixedTorqueBit(0.0), s =>
            {
                for (int i = 0; i < s.XDisplacement.Count; i++)
                {
                    s.XDisplacement[i] = -0.0;
                    s.YDisplacement[i] = 0.0;
                }
            });
            Assert.Multiple(() =>
            {
                Assert.That(state.XAcceleration.Concat(state.YAcceleration), Is.All.Not.NaN, "lateral accelerations");
                Assert.That(state.NormalCollisionForce, Is.All.Not.NaN, "contact forces");
                Assert.That(state.AngularAcceleration, Is.All.Not.NaN, "angular accelerations");
            });
        }

        [Test]
        public void AStringAtRestWithoutRotationStaysHealthy()
        {
            // No rotation in the configuration nor in the set points: the string hangs still
            var (_, configuration) = Build();
            configuration.SurfaceRPM = 0.0;
            var parameters = new SimulationParameters(configuration);
            var solver = new Solver(parameters, in configuration);
            State state = null!;
            Output output = null!;
            for (int k = 0; k < 50; k++)
                (state, output, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 0.0, FlowRate = 0.0 });
            Assert.Multiple(() =>
            {
                Assert.That(output.SimulationHealthy, "healthy after 0.5 s");
                Assert.That(state.AngularVelocity.Select(Math.Abs).Max(), Is.LessThan(1e-6), "no rotation [rad/s]");
            });
        }

        [Test]
        public void MudMotorOffBottomTurnsAtItsNoLoadSpeedRelativeToTheHousing()
        {
            // Off bottom the motor carries no load: the rotor turns at the no-load speed ω₀ of the speed-torque curve
            // relative to its stator, the housing, which turns with the string at the bit; and the string turns as it
            // would without the motor
            (double Relative, double Stator, double Bit, double MaxBit) Run(bool motor)
            {
                var (_, configuration) = Build();
                configuration.UseMudMotor = motor;
                configuration.TopdriveStartupTime = 0.5;
                var parameters = new SimulationParameters(configuration);
                var solver = new Solver(parameters, in configuration);
                const int steps = 200, window = 50;
                double relative = 0.0, stator = 0.0, bit = 0.0, maxBit = 0.0;
                for (int k = 0; k < steps; k++)
                {
                    (State state, Output output, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 10.0, FlowRate = 0.0 });
                    Assert.That(output.SimulationHealthy, $"step {k}");
                    maxBit = Math.Max(maxBit, Math.Abs(state.AngularVelocity[^1]));
                    if (k >= steps - window)
                    {
                        relative += (state.MudRotorAngularVelocity - state.MudStatorAngularVelocity) / window;
                        stator += state.MudStatorAngularVelocity / window;
                        bit += state.AngularVelocity[^1] / window;
                    }
                }
                return (relative, stator, bit, maxBit);
            }
            var with = Run(true);
            var without = Run(false);
            double omega0 = new MudMotor().omega0_motor;
            TestContext.Out.WriteLine($"mean over the last 0.5 s: ω_rel {with.Relative:F3} rad/s (ω₀ {omega0}), stator {with.Stator:F4} rad/s, string at the bit {with.Bit:F4} rad/s (largest {with.MaxBit:F4}); without the motor {without.Bit:F4} rad/s (largest {without.MaxBit:F4})");
            Assert.Multiple(() =>
            {
                Assert.That(with.Relative, Is.EqualTo(omega0).Within(0.02 * omega0), "no-load speed");
                Assert.That(with.Stator, Is.EqualTo(with.Bit).Within(1e-9), "the stator turns with the string at the bit");
                Assert.That(with.Bit, Is.EqualTo(without.Bit).Within(0.05), "the string at the bit, as without the motor [rad/s]");
            });
        }

        [Test]
        public void UniformSecondDerivativeOfAQuadraticIsExactAtTheEnds()
        {
            double[] values = Enumerable.Range(0, 6).Select(i => 0.5 * (0.3 * i) * (0.3 * i)).ToArray();
            Assert.That(Utilities.ComputeSecondDerivative(values, 0.3), Is.All.EqualTo(1.0).Within(1e-9));
        }
    }
}
