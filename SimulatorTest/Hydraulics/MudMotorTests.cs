using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;
using Configuration = NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.Configuration;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 9 of the integration plan: the mud motor as a hydraulic machine between the hydraulics and the mechanics
    /// in coupling mode TwoWay (derivation note D4).
    /// </summary>
    [TestFixture]
    public class MudMotorTests
    {
        private const double Density = 1700.0;
        // The motor of the mechanics: V from its revolutions per volume, the curve ω₀, T_max, α
        private static readonly MudMotor Mechanics = new();
        private static MotorCharacteristics Motor(double efficiency = 1.0, double fraction = MotorCharacteristics.DefaultLinearLeakageFraction) =>
            MotorCharacteristics.FromTorqueCurve(Mechanics.V_motor, Mechanics.omega0_motor, Mechanics.T_max_motor, Mechanics.alpha_motor, efficiency, fraction);

        private static LumpedElementContext Context(double p1, double p2) => new() { Pressure1 = p1, Pressure2 = p2, Density = Density, Temperature = 330.0 };

        [Test]
        public void LeakageLawIsOddIncreasingAndInvertedExactly()
        {
            MotorCharacteristics motor = Motor();
            Assert.Multiple(() =>
            {
                foreach (double dp in new[] { -2e7, -7.5e6, -1e5, -1.0, 0.0, 1.0, 1e3, 1e5, 2e6, 7.5e6, 2e7 })
                {
                    (double q, double slope) = motor.Leakage(dp);
                    Assert.That(motor.Leakage(-dp).Flow, Is.EqualTo(-q), $"odd at {dp}");
                    Assert.That(slope, Is.GreaterThanOrEqualTo(motor.LinearLeakage), $"slope at {dp}");
                    double h = Math.Max(1.0, 1e-6 * Math.Abs(dp));
                    double numerical = (motor.Leakage(dp + h).Flow - motor.Leakage(dp - h).Flow) / (2.0 * h);
                    Assert.That(slope, Is.EqualTo(numerical).Within(1e-6 * numerical), $"slope against finite differences at {dp}");
                    Assert.That(motor.PressureDropForLeakage(q).PressureDrop, Is.EqualTo(dp).Within(1e-9 * Math.Abs(dp) + 1e-9), $"inverse at {dp}");
                }
            });
        }

        [Test]
        public void CalibrationReproducesTheTorqueCurveAtNominalFlow()
        {
            // With a vanishing linear leakage the law is the curve of the mechanics, ω = ω₀·(1 − (T/T_max)^α), at the
            // nominal flow V·ω₀; with the default one the stall torque at that flow is 98.9 % of T_max
            foreach (double efficiency in new[] { 1.0, 0.8 })
            {
                MotorCharacteristics exact = Motor(efficiency, 1e-9);
                double nominal = exact.Displacement * Mechanics.omega0_motor;
                Assert.Multiple(() =>
                {
                    for (double fraction = 0.0; fraction <= 1.0; fraction += 0.125)
                    {
                        double torque = fraction * Mechanics.T_max_motor;
                        double pressureDrop = torque / (efficiency * exact.Displacement);
                        double speed = (nominal - exact.Leakage(pressureDrop).Flow) / exact.Displacement;
                        double curve = Mechanics.omega0_motor * (1.0 - Math.Pow(fraction, Mechanics.alpha_motor));
                        Assert.That(speed, Is.EqualTo(curve).Within(1e-6 * Mechanics.omega0_motor), $"η = {efficiency}, T = {torque} N·m");
                        Assert.That(exact.Torque(exact.PressureDrop(nominal, speed).PressureDrop), Is.EqualTo(torque).Within(1e-3 * Mechanics.T_max_motor), $"torque back, T = {torque} N·m");
                    }
                });
            }
            MotorCharacteristics motor = Motor();
            double stall = motor.Torque(motor.PressureDrop(motor.Displacement * Mechanics.omega0_motor, 0.0).PressureDrop);
            TestContext.Out.WriteLine($"V {motor.Displacement * 1e3:F4} L/rad, Δp_r {motor.ReferencePressureDrop / 1e5:F1} bar, stall torque at the nominal flow {stall:F0} N·m");
            Assert.That(stall / Mechanics.T_max_motor, Is.EqualTo(0.989).Within(0.002));
        }

        [Test]
        public void MotorElementCoversItsOperatingEnvelope()
        {
            // Zero flow at rest, no load, rated load, stall, back-driving and reverse flow: finite flows and derivatives,
            // and pressure drops and torques with the signs of the regime
            MotorCharacteristics law = Motor(0.85);
            var motor = new PositiveDisplacementMotor(law, new Orifice(HydraulicFixtures.BitTotalFlowArea));
            const double p2 = 3e7;
            double nominal = law.Displacement * Mechanics.omega0_motor;
            (double Flow, double MotorDrop, LumpedElementFlow Raw) At(double speed, double totalDrop)
            {
                motor.RelativeSpeed = speed;
                LumpedElementContext context = Context(p2 + totalDrop, p2);
                LumpedElementFlow flow = motor.Evaluate(context);
                return (flow.MassRate / Density, motor.PressureDrop(context), flow);
            }
            // The total pressure difference that drives a mass rate through the motor and the nozzles at a rotor speed
            double TotalDrop(double speed, double massRate)
            {
                motor.RelativeSpeed = speed;
                return LumpedElementSolver.UpstreamPressure(motor, massRate, p2, Density, 330.0) - p2;
            }
            var rest = At(0.0, 0.0);
            // No load: the rotor turns at Q/V with the nominal flow through it
            var noLoad = At(Mechanics.omega0_motor, TotalDrop(Mechanics.omega0_motor, Density * nominal));
            // Rated load: the rotor at half its no-load speed with the nominal flow through it
            double rated = TotalDrop(0.5 * Mechanics.omega0_motor, Density * nominal);
            var load = At(0.5 * Mechanics.omega0_motor, rated);
            // Stall: the rotor stopped with the nominal flow through it
            double stalled = TotalDrop(0.0, Density * nominal);
            var stall = At(0.0, stalled);
            // Back-driven: the bit drives the rotor at twice the speed of the flow
            var backDriven = At(2.0 * Mechanics.omega0_motor, TotalDrop(2.0 * Mechanics.omega0_motor, Density * nominal));
            // Reverse flow through a stopped motor, 20 bar from the annulus side
            var reverse = At(0.0, -2e6);
            foreach (var regime in new[] { rest, noLoad, load, stall, backDriven, reverse })
                Assert.That(double.IsFinite(regime.Flow) && double.IsFinite(regime.MotorDrop) && double.IsFinite(regime.Raw.MassRateDerivativePressure1) && regime.Raw.MassRateDerivativePressure1 > 0.0
                            && regime.Raw.MassRateDerivativePressure2 < 0.0);
            TestContext.Out.WriteLine($"no load: Q {noLoad.Flow * 1e3:F2} L/s, Δp_m {noLoad.MotorDrop / 1e5:F3} bar; rated: Δp {rated / 1e5:F1} bar, Δp_m {load.MotorDrop / 1e5:F1} bar, T {law.Torque(load.MotorDrop):F0} N·m; stall: Δp_m {stall.MotorDrop / 1e5:F1} bar, T {law.Torque(stall.MotorDrop):F0} N·m; back-driven: Q {backDriven.Flow * 1e3:F1} L/s, Δp_m {backDriven.MotorDrop / 1e5:F1} bar; reverse: Q {reverse.Flow * 1e3:F2} L/s");
            Assert.Multiple(() =>
            {
                Assert.That(rest.Flow, Is.EqualTo(0.0).Within(1e-12), "zero flow at rest");
                Assert.That(rest.MotorDrop, Is.EqualTo(0.0).Within(1e-3), "no drop at rest [Pa]");
                // Without load the rotor displaces the whole flow and the motor drops nothing
                Assert.That(noLoad.Flow, Is.EqualTo(nominal).Within(1e-6 * nominal), "no load: Q = V·ω");
                Assert.That(Math.Abs(noLoad.MotorDrop), Is.LessThan(1.0), "no load: no motor drop [Pa]");
                Assert.That(load.Flow, Is.EqualTo(nominal).Within(1e-6 * nominal), "rated load: the flow it was solved for");
                Assert.That(load.MotorDrop, Is.GreaterThan(0.2 * law.ReferencePressureDrop).And.LessThan(stall.MotorDrop), "rated load: between no load and stall");
                Assert.That(law.Torque(stall.MotorDrop), Is.EqualTo(0.989 * Mechanics.T_max_motor).Within(0.01 * Mechanics.T_max_motor), "stall: the stall torque of the calibration");
                Assert.That(backDriven.Flow, Is.EqualTo(nominal).Within(1e-6 * nominal), "back-driven: the flow it was solved for");
                Assert.That(backDriven.MotorDrop, Is.LessThan(0.0), "back-driven: the rotor pumps, the motor drop is negative");
                Assert.That(law.Torque(backDriven.MotorDrop), Is.LessThan(0.0), "back-driven: the fluid brakes the rotor");
                Assert.That(reverse.Flow, Is.LessThan(0.0), "reverse flow through a stopped motor");
                Assert.That(reverse.MotorDrop, Is.LessThan(0.0), "reverse flow: the drop changes sign");
            });
        }

        [Test]
        public void HydraulicPowerIsMechanicalPowerPlusLosses()
        {
            // Δp_m·Q = T·ω + Δp_m·Q_L + (1 − η)·V·Δp_m·ω for any state of the element
            MotorCharacteristics law = Motor(0.85);
            var motor = new PositiveDisplacementMotor(law, new Orifice(HydraulicFixtures.BitTotalFlowArea));
            Assert.Multiple(() =>
            {
                foreach (double speed in new[] { 0.0, 3.0, 8.0, 11.31, 20.0 })
                {
                    foreach (double drop in new[] { 2e6, 6e6, 1e7 })
                    {
                        motor.RelativeSpeed = speed;
                        LumpedElementContext context = Context(3e7 + drop, 3e7);
                        double q = motor.Evaluate(context).MassRate / Density;
                        double dp = motor.PressureDrop(context);
                        double hydraulic = dp * q;
                        double mechanical = law.Torque(dp) * speed;
                        double leakage = dp * law.Leakage(dp).Flow;
                        double friction = (1.0 - law.Efficiency) * law.Displacement * dp * speed;
                        Assert.That(mechanical + leakage + friction, Is.EqualTo(hydraulic).Within(1e-8 * Math.Abs(hydraulic) + 1e-6), $"ω {speed}, Δp {drop}");
                    }
                }
            });
        }

        [Test]
        public void CouplingTorqueFallsWithTheRotorSpeed()
        {
            // The slope the rotor update uses is that of the torque, and the mean speed is that of the steps
            var coupling = new HydraulicMotorCoupling(Motor(), Mechanics.I_rotor);
            coupling.SetFlowRate(0.018);
            Assert.Multiple(() =>
            {
                foreach (double speed in new[] { 0.0, 5.0, 10.0, 11.3, 12.0, 20.0 })
                {
                    (double torque, double slope) = coupling.Torque(speed);
                    double numerical = (coupling.Torque(speed + 1e-6).Torque - coupling.Torque(speed - 1e-6).Torque) / 2e-6;
                    Assert.That(slope, Is.LessThan(0.0));
                    Assert.That(slope, Is.EqualTo(numerical).Within(1e-4 * Math.Abs(numerical)), $"slope at ω = {speed}");
                    Assert.That(double.IsFinite(torque));
                }
            });
            coupling.Accumulate(10.0, 0.001);
            coupling.Accumulate(12.0, 0.003);
            Assert.That(coupling.MeanRelativeSpeed, Is.EqualTo(11.5).Within(1e-12));
        }

        // --- through the simulator ---

        private static SetPoints Hold(double flowRate, double velocity = 0.0) => new() { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = velocity, FlowRate = flowRate };

        private static (Solver Solver, SimulationParameters Parameters) Build(double flowRate, Action<Configuration>? configure = null)
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.TwoWay, flowRate);
            configuration.UseMudMotor = true;
            configure?.Invoke(configuration);
            var parameters = new SimulationParameters(configuration);
            return (new Solver(parameters, in configuration), parameters);
        }

        private static double RelativeSpeed(State state) => state.MudRotorAngularVelocity - state.MudStatorAngularVelocity;

        [Test]
        public void MotorRunsWithoutFlowAndFollowsTheFlowOffBottom()
        {
            // Zero flow at rest: nothing turns the rotor relative to the string and nothing drops across the motor. Off
            // bottom with flow: the rotor turns at Q/V without load, faster with more flow
            (double Speed, double Drop, double Flow, bool Healthy) Run(double flowRate)
            {
                var (solver, _) = Build(flowRate);
                State state = null!;
                Output output = null!;
                double speed = 0.0, drop = 0.0, flow = 0.0;
                int count = 0;
                for (int k = 0; k < 150 && (output == null || output.SimulationHealthy); k++)
                {
                    (state, output, _) = solver.OuterStep(Hold(flowRate));
                    if (k >= 50)
                    {
                        HydraulicModel h = solver.Hydraulics!;
                        speed += RelativeSpeed(state);
                        drop += h.MotorPressureDrop;
                        flow += h.MotorMassRate / h.MotorDensity;
                        count++;
                    }
                }
                return (speed / count, drop / count, flow / count, output.SimulationHealthy && solver.Hydraulics!.FailureMessage == null);
            }
            var still = Run(0.0);
            var low = Run(0.015);
            var high = Run(0.02);
            TestContext.Out.WriteLine($"no flow: ω_rel {still.Speed:F4} rad/s, Δp_m {still.Drop / 1e5:F3} bar; 15 L/s: ω_rel {low.Speed:F3} (Q/V {low.Flow / Mechanics.V_motor:F3}), Δp_m {low.Drop / 1e5:F3} bar; 20 L/s: ω_rel {high.Speed:F3} (Q/V {high.Flow / Mechanics.V_motor:F3}), Δp_m {high.Drop / 1e5:F3} bar");
            Assert.Multiple(() =>
            {
                Assert.That(still.Healthy && low.Healthy && high.Healthy);
                Assert.That(Math.Abs(still.Speed), Is.LessThan(0.05), "no flow: the rotor turns with the string");
                Assert.That(Math.Abs(still.Drop), Is.LessThan(0.5e5), "no flow: no motor drop [Pa]");
                Assert.That(low.Speed, Is.EqualTo(low.Flow / Mechanics.V_motor).Within(0.01 * low.Speed), "15 L/s: ω = Q/V");
                Assert.That(high.Speed, Is.EqualTo(high.Flow / Mechanics.V_motor).Within(0.01 * high.Speed), "20 L/s: ω = Q/V");
                Assert.That(high.Speed / low.Speed, Is.EqualTo(0.02 / 0.015).Within(0.02), "more flow, faster bit");
                Assert.That(Math.Abs(high.Drop), Is.LessThan(0.03 * Motor().ReferencePressureDrop), "no load, small motor drop");
            });
        }

        [Test]
        public void MoreWeightOnBitRaisesTheMotorPressureDropAndTheStandpipePressure()
        {
            // The bit is lowered to bottom at two speeds; the faster one loads the bit more. The torque the bit takes
            // comes from the motor, whose pressure drop and the SPP rise with it while the bit slows down. Over the last
            // 12 s of 18 s the hydraulic power of the motor equals the mechanical power on its rotor (η = 1; the leakage
            // takes the rest).
            // The window is long because the light run is chaotic on bottom: its power gap swings by ±15–27 % from one
            // second to the next, and a perturbation of 1e-12 (the Rheology 1.4.2 update) moved the mean over the last
            // 4 s from 0.5 % to 6.9 %; over 12 s, runs with the hole 1–3 nm deeper or shallower stay within ±3 %. It is
            // not longer because the heavy run's leakage grows with its load: 1.5 % here, 6 % over 6–30 s.
            (double Wob, double Drop, double Spp, double Speed, double Hydraulic, double Mechanical) Run(double velocity)
            {
                var (solver, _) = Build(0.018, configuration =>
                {
                    configuration.HoleDepth = configuration.BitDepth + 0.02;
                    configuration.TopdriveStartupTime = 0.5;
                });
                State state = null!;
                Output output = null!;
                var sums = new double[6];
                int count = 0;
                for (int k = 0; k < 1800; k++)
                {
                    (state, output, _) = solver.OuterStep(Hold(0.018, velocity));
                    Assert.That(output.SimulationHealthy && solver.Hydraulics!.FailureMessage == null, $"v = {velocity} m/s at step {k}");
                    if (k < 600)
                        continue;
                    HydraulicModel h = solver.Hydraulics!;
                    double flow = h.MotorMassRate / h.MotorDensity;
                    double[] values = { state.WeightOnBit, h.MotorPressureDrop, h.TopOfStringPressure, RelativeSpeed(state), h.MotorPressureDrop * flow, state.MudTorque * RelativeSpeed(state) };
                    for (int i = 0; i < sums.Length; i++)
                        sums[i] += values[i];
                    count++;
                }
                return (sums[0] / count, sums[1] / count, sums[2] / count, sums[3] / count, sums[4] / count, sums[5] / count);
            }
            var light = Run(0.01);
            var heavy = Run(0.03);
            foreach (var (name, run) in new[] { ("light", light), ("heavy", heavy) })
                TestContext.Out.WriteLine($"{name}: WOB {run.Wob / 1e3:F1} kN, Δp_m {run.Drop / 1e5:F2} bar, SPP {run.Spp / 1e5:F2} bar, ω_rel {run.Speed:F3} rad/s, Δp_m·Q {run.Hydraulic / 1e3:F2} kW, T·ω {run.Mechanical / 1e3:F2} kW");
            Assert.Multiple(() =>
            {
                Assert.That(heavy.Wob, Is.GreaterThan(1.5 * light.Wob), "the faster lowering loads the bit more");
                Assert.That(heavy.Drop, Is.GreaterThan(light.Drop + 5e5), "more WOB, more motor pressure drop");
                Assert.That(heavy.Spp, Is.GreaterThan(light.Spp + 1e5), "more WOB, more SPP");
                Assert.That(heavy.Speed, Is.LessThan(light.Speed - 0.3), "more WOB, slower bit");
                Assert.That(light.Mechanical, Is.EqualTo(light.Hydraulic).Within(0.05 * light.Hydraulic), "light: power");
                Assert.That(heavy.Mechanical, Is.EqualTo(heavy.Hydraulic).Within(0.05 * heavy.Hydraulic), "heavy: power");
            });
        }

        [Test, Explicit, Category("Slow")]
        public void PumpStartWithTheMotorConvergesWithTheCouplingStep()
        {
            // Stage 9 exit: the motor lags the hydraulics by one outer step at most (the flow is extrapolated over the step),
            // so the pump start at Δt, Δt/2 and Δt/4 gives the same rotor speed and motor drop once the flow has come down
            const double duration = 4.0;
            double[] steps = { 0.01, 0.005, 0.0025 };
            var speed = new double[steps.Length];
            var drop = new double[steps.Length];
            for (int i = 0; i < steps.Length; i++)
            {
                var (solver, _) = Build(0.0, configuration =>
                {
                    configuration.TimeStep = steps[i];
                    configuration.HydraulicGridLength = 2.5;
                    configuration.HydraulicPumpRampTime = 1.0;
                });
                State state = null!;
                Output output = null!;
                int count = (int)Math.Round(duration / steps[i]);
                int window = (int)Math.Round(0.5 / steps[i]);
                for (int k = 0; k < count; k++)
                {
                    (state, output, _) = solver.OuterStep(Hold(0.018));
                    Assert.That(output.SimulationHealthy, $"Δt = {steps[i]} s");
                    if (k >= count - window)
                    {
                        speed[i] += RelativeSpeed(state) / window;
                        drop[i] += solver.Hydraulics!.MotorPressureDrop / window;
                    }
                }
                TestContext.Out.WriteLine($"Δt {steps[i] * 1e3:F1} ms: mean ω_rel over the last 0.5 s {speed[i]:F4} rad/s, Δp_m {drop[i] / 1e5:F3} bar");
            }
            // The interface of the coupling is first order in the step: the rotor speed converges, the differences at least
            // shrinking with the step (3.932, 3.916, 3.909 rad/s when written), and all three agree to 1 %
            Assert.That(Math.Abs(speed[2] - speed[1]), Is.LessThan(0.6 * Math.Abs(speed[1] - speed[0])), "the rotor speed converges with the step");
            Assert.That(speed.Max() - speed.Min(), Is.LessThan(0.01 * speed[^1]), "rotor speed over the coupling steps");
            Assert.That(drop.Max() - drop.Min(), Is.LessThan(0.5e5), "motor drop over the coupling steps [Pa]");
        }
    }
}
