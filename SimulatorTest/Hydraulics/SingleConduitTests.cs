using System.Diagnostics;
using NORCE.Drilling.Simulator4nDOF.Simulator;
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
    /// Stage 1 of the integration plan: a single conduit solved with the method of characteristics. One
    /// liquid of constant sound speed (<see cref="ConstantCompressibilityPvt"/>), Newtonian wall friction,
    /// and a flow-rate, pressure or closed-end condition at each end.
    /// </summary>
    public class SingleConduitTests
    {
        private static readonly double G = Constants.GravitationalAcceleration;

        // ----------------------------------------------------------------------------------------------
        // Helpers
        // ----------------------------------------------------------------------------------------------

        /// <summary>Liquid ρ = ρ₀ + (p − p₀)/c², Newtonian; frictionless walls when <paramref name="viscosity"/> is zero.</summary>
        private static HydraulicSubModels Liquid(double rho0, double p0, double c, double viscosity = 0.0, IThermalModel? thermal = null, ILiquidPvtModel? pvt = null)
        {
            IWallFrictionModel friction = viscosity > 0.0 ? new NewtonianWallFriction() : new FrictionlessWall();
            return new HydraulicSubModels
            {
                LiquidPvt = pvt ?? new ConstantCompressibilityPvt(rho0, p0, c),
                SoundSpeed = new PvtSoundSpeed(),
                Rheology = new ConstantRheologyProvider(new NewtonianRheology(viscosity > 0.0 ? viscosity : 1e-3)),
                PipeFriction = friction,
                AnnulusFriction = friction,
                Thermal = thermal ?? new UniformTemperature(300.0)
            };
        }

        private sealed record Conduit(HydraulicNetwork Network, ConduitBranch Branch, HydraulicNode Inlet, HydraulicNode Outlet);

        /// <summary>One branch with a boundary node at each end. Set the branch state before calling.</summary>
        private static Conduit Build(ConduitBranch branch, IHydraulicBoundaryCondition? inlet, IHydraulicBoundaryCondition? outlet, double courant = 0.95)
        {
            var inletNode = new HydraulicNode("inlet", inlet).Connect(branch, FlowPathEnd.Inlet);
            var outletNode = new HydraulicNode("outlet", outlet).Connect(branch, FlowPathEnd.Outlet);
            return new Conduit(new HydraulicNetwork(new[] { branch }, new[] { inletNode, outletNode }, courant), branch, inletNode, outletNode);
        }

        private static double[] Uniform(int count, double value) => Enumerable.Repeat(value, count).ToArray();

        /// <summary>
        /// Reference steady profile: dp/ds = f(p), integrated by classical RK4 from the outlet (s = L) back to
        /// the inlet with <paramref name="stepsPerInterval"/> steps per grid interval; values at the grid points.
        /// </summary>
        private static double[] MarchFromOutlet(Func<double, double> gradient, double outletPressure, int intervals, double gridSpacing, int stepsPerInterval = 40)
        {
            var result = new double[intervals + 1];
            double p = outletPressure;
            result[intervals] = p;
            double h = -gridSpacing / stepsPerInterval;
            for (int i = intervals - 1; i >= 0; i--)
            {
                for (int k = 0; k < stepsPerInterval; k++)
                {
                    double k1 = gradient(p);
                    double k2 = gradient(p + 0.5 * h * k1);
                    double k3 = gradient(p + 0.5 * h * k2);
                    double k4 = gradient(p + h * k3);
                    p += h * (k1 + 2 * k2 + 2 * k3 + k4) / 6.0;
                }
                result[i] = p;
            }
            return result;
        }

        /// <summary>Colebrook–White by plain fixed-point iteration, independent of the production solver.</summary>
        private static double ColebrookReference(double re, double relativeRoughness)
        {
            double x = 8.0;
            for (int k = 0; k < 200; k++)
                x = -2.0 * Math.Log10(relativeRoughness / 3.7 + 2.51 * x / re);
            return 1.0 / (x * x);
        }

        // ----------------------------------------------------------------------------------------------
        // Rest
        // ----------------------------------------------------------------------------------------------

        [TestCase(1.0, FlowPathEnd.Inlet, TestName = "RestStaysAtRest(vertical, downward)")]
        [TestCase(0.5, FlowPathEnd.Inlet, TestName = "RestStaysAtRest(inclined, downward)")]
        [TestCase(-0.5, FlowPathEnd.Outlet, TestName = "RestStaysAtRest(inclined, upward)")]
        public void RestStaysAtRest(double verticalDepthGradient, FlowPathEnd topEnd)
        {
            const double length = 2000.0, topPressure = 2.0e5;
            double inletDepth = verticalDepthGradient > 0.0 ? 0.0 : -verticalDepthGradient * length;
            var path = FlowPath.Straight(length, inletDepth, verticalDepthGradient);
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(path, 0.1, 4.6e-5), 100, Liquid(1200.0, 1.0e5, 1200.0, viscosity: 0.03));
            branch.InitializeAtRest(topPressure, topEnd);
            double[] initial = branch.Pressure.ToArray();

            // The rest state is the hydrostatic reference of stage 0
            var march = new SteadyStateMarch(new ConstantCompressibilityPvt(1200.0, 1.0e5, 1200.0), new UniformTemperature(300.0));
            FlowPathProfile reference = march.AtRest(path, branch.Abscissa, topPressure, topEnd);

            var pressureTop = new PressureBoundaryCondition(topPressure);
            var closed = new ClosedEndBoundaryCondition();
            Conduit conduit = topEnd == FlowPathEnd.Inlet ? Build(branch, pressureTop, closed) : Build(branch, closed, pressureTop);
            for (int step = 0; step < 10_000; step++)
                conduit.Network.Step(conduit.Network.MaximumStableTimeStep());

            double maximumVelocity = branch.Velocity.Max(Math.Abs);
            double maximumPressureChange = branch.Pressure.Select((p, i) => Math.Abs(p - initial[i])).Max();
            TestContext.Out.WriteLine($"dz/ds = {verticalDepthGradient}: max |u| = {maximumVelocity:G3} m/s, max |Δp| = {maximumPressureChange:G3} Pa after 10⁴ steps ({conduit.Network.Time:F1} s)");
            Assert.Multiple(() =>
            {
                Assert.That(maximumVelocity, Is.LessThan(1e-9));
                Assert.That(maximumPressureChange, Is.LessThan(1e-12 * initial.Max()));
                for (int i = 0; i < initial.Length; i++)
                    Assert.That(initial[i], Is.EqualTo(reference.Pressure[i]).Within(1e-12 * reference.Pressure[i]), $"stage 0 reference at s = {branch.Abscissa[i]} m");
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Waves
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void PressureStepArrivesAfterLOverCAndReflectsPositivelyAtAClosedEnd()
        {
            const double length = 1000.0, c = 1000.0, p0 = 1.0e5, dp = 1.0e5;
            const int n = 100;
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), 0.1, 0.0), n, Liquid(1000.0, p0, c));
            branch.SetState(Uniform(n + 1, p0), Uniform(n + 1, 0.0));
            Conduit conduit = Build(branch, new PressureBoundaryCondition(p0 + dp), new ClosedEndBoundaryCondition(), courant: 1.0);

            double arrival = double.NaN;
            var outletHistory = new List<(double T, double P)>();
            while (conduit.Network.Time < 2.8 * length / c)
            {
                conduit.Network.Step(conduit.Network.MaximumStableTimeStep());
                if (double.IsNaN(arrival) && branch.Pressure[n / 2] >= p0 + 0.5 * dp)
                    arrival = conduit.Network.Time;
                outletHistory.Add((conduit.Network.Time, branch.Pressure[n]));
            }
            Assert.Multiple(() =>
            {
                Assert.That(arrival, Is.EqualTo(0.5 * length / c).Within(1.5 * length / n / c), "arrival at mid-length");
                foreach (var (t, p) in outletHistory.Where(h => h.T < 0.9 * length / c))
                    Assert.That(p, Is.EqualTo(p0).Within(1e-6 * dp), $"closed end before arrival, t = {t:F4} s");
                foreach (var (t, p) in outletHistory.Where(h => h.T > 1.1 * length / c))
                    Assert.That(p, Is.EqualTo(p0 + 2.0 * dp).Within(1e-3 * dp), $"closed end after reflection (+1), t = {t:F4} s");
            });
        }

        [Test]
        public void PressureStepReflectsNegativelyAtAPressureBoundary()
        {
            const double length = 1000.0, c = 1000.0, p0 = 1.0e5, dp = 1.0e5;
            const int n = 100;
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), 0.1, 0.0), n, Liquid(1000.0, p0, c));
            branch.SetState(Uniform(n + 1, p0), Uniform(n + 1, 0.0));
            Conduit conduit = Build(branch, new PressureBoundaryCondition(p0 + dp), new PressureBoundaryCondition(p0), courant: 1.0);
            double impedance = 1000.0 * c;

            var history = new List<(double T, double MidPressure, double OutletVelocity)>();
            while (conduit.Network.Time < 2.4 * length / c)
            {
                conduit.Network.Step(conduit.Network.MaximumStableTimeStep());
                history.Add((conduit.Network.Time, branch.Pressure[n / 2], branch.Velocity[n]));
            }
            Assert.Multiple(() =>
            {
                foreach (var (t, p, _) in history.Where(h => h.T > 0.6 * length / c && h.T < 1.4 * length / c))
                    Assert.That(p, Is.EqualTo(p0 + dp).Within(1e-3 * dp), $"incident wave at mid-length, t = {t:F4} s");
                foreach (var (t, p, _) in history.Where(h => h.T > 1.6 * length / c))
                    Assert.That(p, Is.EqualTo(p0).Within(1e-3 * dp), $"incident and reflected (−1) waves cancel at mid-length, t = {t:F4} s");
                foreach (var (t, _, u) in history.Where(h => h.T > 1.1 * length / c))
                    Assert.That(u, Is.EqualTo(2.0 * dp / impedance).Within(1e-3 * dp / impedance), $"velocity doubles at the pressure boundary, t = {t:F4} s");
            });
        }

        [Test]
        public void InstantValveClosureGivesTheJoukowskySurge()
        {
            const double length = 1000.0, c = 1200.0, p0 = 1.0e6, rho0 = 1000.0, u0 = 0.3;
            const int n = 100;
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), 0.1, 0.0), n, Liquid(rho0, p0, c));
            branch.SetState(Uniform(n + 1, p0), Uniform(n + 1, u0));
            double massRate = rho0 * branch.Area * u0;
            // The valve discharges the flow out of the outlet node (negative external rate) until t = 0, then closes.
            Conduit conduit = Build(branch, new PressureBoundaryCondition(p0), MassRateBoundaryCondition.Closure(-massRate, 0.0, 0.0), courant: 1.0);

            double surge = rho0 * c * u0;
            double period = 4.0 * length / c;
            var history = new List<(double T, double P)> { (0.0, p0) };
            while (conduit.Network.Time < 2.2 * period)
            {
                conduit.Network.Step(conduit.Network.MaximumStableTimeStep());
                history.Add((conduit.Network.Time, branch.Pressure[n]));
            }
            // Times at which the valve pressure falls through p0: 2L/c, 6L/c, ...
            var downCrossings = new List<double>();
            for (int k = 1; k < history.Count; k++)
            {
                if (history[k - 1].P > p0 && history[k].P <= p0)
                {
                    double fraction = (history[k - 1].P - p0) / (history[k - 1].P - history[k].P);
                    downCrossings.Add(history[k - 1].T + fraction * (history[k].T - history[k - 1].T));
                }
            }
            Assert.Multiple(() =>
            {
                foreach (var (t, p) in history.Where(h => h.T > 0.1 * period && h.T < 0.4 * period))
                    Assert.That(p - p0, Is.EqualTo(surge).Within(5e-3 * surge), $"surge ρ·c·u₀ during the first 2L/c, t = {t:F4} s");
                foreach (var (t, p) in history.Where(h => h.T > 0.6 * period && h.T < 0.9 * period))
                    Assert.That(p - p0, Is.EqualTo(-surge).Within(5e-3 * surge), $"−ρ·c·u₀ during the next 2L/c, t = {t:F4} s");
                Assert.That(downCrossings, Has.Count.GreaterThanOrEqualTo(2));
                Assert.That(downCrossings[0], Is.EqualTo(0.5 * period).Within(0.01 * period), "first fall through p₀ at 2L/c");
                Assert.That(downCrossings[1] - downCrossings[0], Is.EqualTo(period).Within(0.01 * period), "period 4L/c");
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Steady states
        // ----------------------------------------------------------------------------------------------

        private sealed record LaminarRun(ConduitBranch Branch, double[] Reference, double MassRate, double FrictionDrop);

        /// <summary>
        /// Upward inclined pipe (dz/ds = −0.6), Re ≈ 500, flow ramped up over 2 s from rest; reference
        /// dp/ds = ρ(p)·g·dz/ds − 32·μ·u/D² with u = ṁ/(ρ(p)·A).
        /// </summary>
        private static LaminarRun RunLaminarUpwardPipe(int n, FrictionTreatment treatment, double duration)
        {
            const double length = 500.0, diameter = 0.05, mu = 0.2, rho0 = 1000.0, p0 = 1.0e5, c = 1400.0, dzds = -0.6, outletPressure = 2.0e5;
            var path = FlowPath.Straight(length, -dzds * length, dzds);
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(path, diameter, 4.6e-5), n, Liquid(rho0, p0, c, mu), treatment);
            branch.InitializeAtRest(outletPressure, FlowPathEnd.Outlet);
            double area = branch.Area;
            double massRate = rho0 * area * 2.0;
            Assert.That(rho0 * 2.0 * diameter / mu, Is.LessThan(2100.0), "laminar");
            Conduit conduit = Build(branch, MassRateBoundaryCondition.Ramp(massRate, 2.0), new PressureBoundaryCondition(outletPressure));
            for (int k = 0; k < (int)Math.Round(duration / 0.01); k++)
                conduit.Network.Advance(0.01);

            double Rho(double p) => rho0 + (p - p0) / (c * c);
            double[] reference = MarchFromOutlet(p => Rho(p) * G * dzds - 32.0 * mu * massRate / (Rho(p) * area * diameter * diameter), outletPressure, n, branch.IntervalLength);
            return new LaminarRun(branch, reference, massRate, 32.0 * mu * 2.0 * length / (diameter * diameter));
        }

        [Test]
        public void LaminarSteadyStateIsHagenPoiseuillePlusHydrostatics([Values] FrictionTreatment treatment)
        {
            const int n = 100;
            var (branch, reference, massRate, frictionDrop) = RunLaminarUpwardPipe(n, treatment, 12.0);
            double area = branch.Area;
            double maximumError = branch.Pressure.Select((p, i) => Math.Abs(p - reference[i])).Max();
            TestContext.Out.WriteLine($"{treatment}: p_in = {branch.Pressure[0]:F1} Pa, reference {reference[0]:F1} Pa, max error {maximumError:G3} Pa ({maximumError / frictionDrop:G3} of the friction drop)");
            Assert.Multiple(() =>
            {
                // First-order scheme: the plan's prototype matched Hagen–Poiseuille within 2·10⁻⁵
                Assert.That(maximumError, Is.LessThan(5e-5 * frictionDrop), "pressure profile");
                for (int i = 0; i <= n; i++)
                    Assert.That(branch.Density[i] * area * branch.Velocity[i], Is.EqualTo(massRate).Within(3e-5 * massRate), $"mass rate at s = {branch.Abscissa[i]} m");
            });
        }

        [Test]
        public void SteadyStateErrorDecreasesWithTheGridSpacing()
        {
            // The steady errors come from the first-order evaluation of the coefficients and sources at the feet;
            // the mass-rate drift along the pipe halves when Δs is halved.
            LaminarRun coarse = RunLaminarUpwardPipe(100, FrictionTreatment.ExplicitAtFoot, 12.0);
            LaminarRun fine = RunLaminarUpwardPipe(200, FrictionTreatment.ExplicitAtFoot, 12.0);
            double MassRateError(LaminarRun run) => Math.Abs(run.Branch.OutletMassRate - run.MassRate) / run.MassRate;
            double PressureError(LaminarRun run) => Math.Abs(run.Branch.Pressure[0] - run.Reference[0]) / run.FrictionDrop;
            TestContext.Out.WriteLine($"outlet mass-rate error {MassRateError(coarse):G3} → {MassRateError(fine):G3}; inlet pressure error {PressureError(coarse):G3} → {PressureError(fine):G3} of the friction drop");
            Assert.Multiple(() =>
            {
                Assert.That(MassRateError(coarse) / MassRateError(fine), Is.InRange(1.7, 2.4), "first order in the mass rate");
                Assert.That(PressureError(fine), Is.LessThan(PressureError(coarse)), "the pressure error decreases");
            });
        }

        [Test]
        public void TurbulentSteadyStateIsDarcyWeisbachWithColebrookWhite([Values] FrictionTreatment treatment)
        {
            // Horizontal pipe, water-like liquid, Re = 2·10⁵; the flow is ramped up over 10 s.
            const double length = 500.0, diameter = 0.1, roughness = 4.6e-5, mu = 1e-3, rho0 = 1000.0, p0 = 1.0e5, c = 1400.0, outletPressure = 3.0e5;
            const int n = 100;
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), diameter, roughness), n, Liquid(rho0, p0, c, mu), treatment);
            double area = branch.Area;
            double massRate = rho0 * area * 2.0;

            // Re = ṁ·D/(A·μ) is constant along the pipe, so f is too: dp/ds = −f·ṁ²/(2·D·A²·ρ(p))
            double re = massRate * diameter / (area * mu);
            double f = ColebrookReference(re, roughness / diameter);
            double Rho(double p) => rho0 + (p - p0) / (c * c);
            double[] reference = MarchFromOutlet(p => -f * massRate * massRate / (2.0 * diameter * area * area * Rho(p)), outletPressure, n, branch.IntervalLength);

            // Turbulent friction damps the pipe modes slowly (≈ f·u/(2D) ≈ 0.17 1/s), so the run starts from the
            // steady solution, as section 5 of the plan allows, and must stay there.
            branch.SetState(reference, reference.Select(p => massRate / (Rho(p) * area)).ToArray());
            Conduit conduit = Build(branch, new MassRateBoundaryCondition(massRate), new PressureBoundaryCondition(outletPressure));
            for (int k = 0; k < 2000; k++)
                conduit.Network.Advance(0.01);
            double frictionDrop = reference[0] - outletPressure;
            double maximumError = branch.Pressure.Select((p, i) => Math.Abs(p - reference[i])).Max();
            TestContext.Out.WriteLine($"{treatment}: Re = {re:G3}, f = {f:G5}, Δp = {branch.Pressure[0] - outletPressure:F2} Pa, reference {frictionDrop:F2} Pa, max error {maximumError:G3} Pa ({maximumError / frictionDrop:G3})");
            Assert.Multiple(() =>
            {
                Assert.That(re, Is.GreaterThan(4000.0));
                Assert.That(maximumError, Is.LessThan(5e-5 * frictionDrop), "pressure profile");
                for (int i = 0; i <= n; i++)
                    Assert.That(branch.Density[i] * area * branch.Velocity[i], Is.EqualTo(massRate).Within(3e-5 * massRate), $"mass rate at s = {branch.Abscissa[i]} m");
            });
        }

        [Test]
        public void SemiImplicitAndExplicitFrictionAgreeDuringAPumpStart()
        {
            // Laminar pipe, pump start ramped over 1 s. Both treatments are first order: the explicit one takes F_w
            // at the upstream foot of each characteristic, the semi-implicit one at the grid point itself, so they
            // differ by about the friction drop over one interval, Δs·F_w, and both converge as Δs → 0.
            const double length = 500.0, diameter = 0.05, mu = 0.2, rho0 = 1000.0, p0 = 1.0e5, c = 1400.0, outletPressure = 2.0e5;
            const int n = 100;
            var histories = new Dictionary<FrictionTreatment, List<double>>();
            foreach (FrictionTreatment treatment in Enum.GetValues<FrictionTreatment>())
            {
                var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), diameter, 0.0), n, Liquid(rho0, p0, c, mu), treatment);
                branch.InitializeAtRest(outletPressure, FlowPathEnd.Outlet);
                Conduit conduit = Build(branch, MassRateBoundaryCondition.Ramp(rho0 * branch.Area * 2.0, 1.0), new PressureBoundaryCondition(outletPressure));
                var history = new List<double>();
                for (int k = 0; k < 1000; k++)
                {
                    conduit.Network.Advance(0.01);
                    history.Add(branch.Pressure[0]);
                }
                histories[treatment] = history;
            }
            double surge = rho0 * c * 2.0;
            double intervalFrictionDrop = 32.0 * mu * 2.0 / (diameter * diameter) * length / n;
            double maximumDifference = histories[FrictionTreatment.ExplicitAtFoot].Zip(histories[FrictionTreatment.SemiImplicit], (a, b) => Math.Abs(a - b)).Max();
            double finalDifference = Math.Abs(histories[FrictionTreatment.ExplicitAtFoot][^1] - histories[FrictionTreatment.SemiImplicit][^1]);
            TestContext.Out.WriteLine($"max |p_explicit − p_semi-implicit| at the inlet over 10 s: {maximumDifference:G3} Pa ({maximumDifference / intervalFrictionDrop:G3} of Δs·F_w, {maximumDifference / surge:G3} of the surge ρ·c·u); at 10 s: {finalDifference:G3} Pa");
            Assert.Multiple(() =>
            {
                Assert.That(maximumDifference, Is.LessThan(intervalFrictionDrop), "during the transient");
                Assert.That(finalDifference, Is.LessThan(5e-5 * 32.0 * mu * 2.0 * length / (diameter * diameter)), "at steady state");
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Mass balance
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void MassBalanceClosesWhenFillingAClosedPipe()
        {
            const double length = 1000.0, diameter = 0.1, rho0 = 1000.0, p0 = 1.0e5, c = 1200.0, initialPressure = 1.0e6;
            const int n = 100;
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), diameter, 4.6e-5), n, Liquid(rho0, p0, c, 0.01));
            branch.InitializeAtRest(initialPressure, FlowPathEnd.Inlet);
            double initialMass = branch.Mass;
            double initialMeanPressure = MeanPressure(branch);
            Conduit conduit = Build(branch, MassRateBoundaryCondition.Ramp(1.0, 1.0), new ClosedEndBoundaryCondition());
            for (int k = 0; k < 1000; k++)
                conduit.Network.Advance(0.01);

            double injected = branch.CumulativeInletMass - branch.CumulativeOutletMass;
            double residual = branch.Mass - initialMass - injected;
            double volume = branch.Area * length;
            double pressureRise = MeanPressure(branch) - initialMeanPressure;
            double allowedResidual = Math.Min(1e-3 * rho0, 1e-5 * initialMass);
            TestContext.Out.WriteLine($"injected {injected:F6} kg, inventory change {branch.Mass - initialMass:F6} kg, residual {residual:G3} kg ({residual / injected:G3} of the injected mass, {residual / initialMass:G3} of the inventory)");
            Assert.Multiple(() =>
            {
                Assert.That(injected, Is.EqualTo(9.5).Within(1e-9), "prescribed inflow: 1 kg/s ramped over 1 s, for 10 s");
                Assert.That(Math.Abs(residual), Is.LessThan(allowedResidual), "at most 1 L of liquid and 10⁻⁵ of the inventory");
                Assert.That(pressureRise, Is.EqualTo(c * c * injected / volume).Within(c * c * allowedResidual / volume), "mean pressure rise c²·Δm/V");
                Assert.That(branch.OutletMassRate, Is.EqualTo(0.0).Within(1e-12), "closed end");
            });
        }

        private static double MeanPressure(ConduitBranch branch)
        {
            double sum = 0.5 * (branch.Pressure[0] + branch.Pressure[branch.IntervalCount]);
            for (int i = 1; i < branch.IntervalCount; i++)
                sum += branch.Pressure[i];
            return sum / branch.IntervalCount;
        }

        // ----------------------------------------------------------------------------------------------
        // Convergence and damping (section 3.5 of the plan)
        // ----------------------------------------------------------------------------------------------

        /// <summary>
        /// A sine wave of frequency f imposed at the inlet of a frictionless line of 2·x; the pressure at x is
        /// fitted with A·cos ωt + B·sin ωt + C over four periods, after the arrival and before the first
        /// reflection. Returns the amplitude ratio and the relative phase-speed error at x.
        /// </summary>
        private static (double Amplitude, double PhaseSpeedError) SineWave(int intervalsToProbe, double courant, double distance = 5000.0, double frequency = 1.0, double? outerStep = null)
        {
            const double c = 1500.0, p0 = 1.0e6, amplitude = 1000.0;
            double rampDuration = 2.0 / frequency;
            int n = 2 * intervalsToProbe;
            var branch = new ConduitBranch("line", ConduitGeometry.Pipe(FlowPath.Straight(2.0 * distance, 0.0, 0.0), 0.1, 0.0), n, Liquid(1000.0, p0, c));
            branch.InitializeAtRest(p0, FlowPathEnd.Inlet);
            double omega = 2.0 * Math.PI * frequency;
            double Envelope(double t) => t >= rampDuration ? 1.0 : Math.Pow(Math.Sin(0.5 * Math.PI * t / rampDuration), 2);
            Conduit conduit = Build(branch, new PressureBoundaryCondition(t => p0 + amplitude * Envelope(t) * Math.Sin(omega * t)), new ClosedEndBoundaryCondition(), courant);

            double windowStart = distance / c + rampDuration + 0.5 / frequency;
            double windowEnd = windowStart + 4.0 / frequency;
            Assert.That(windowEnd, Is.LessThan(3.0 * distance / c), "the window closes before the reflection returns");
            // Normal equations of the least-squares fit of p − p₀ = A·cos ωt + B·sin ωt + C
            var normal = new double[3, 3];
            var rhs = new double[3];
            while (conduit.Network.Time < windowEnd)
            {
                if (outerStep is double step)
                    conduit.Network.Advance(step);
                else
                    conduit.Network.Step(conduit.Network.MaximumStableTimeStep());
                double t = conduit.Network.Time;
                if (t < windowStart)
                    continue;
                double[] basis = { Math.Cos(omega * t), Math.Sin(omega * t), 1.0 };
                double value = branch.Pressure[intervalsToProbe] - p0;
                for (int i = 0; i < 3; i++)
                {
                    rhs[i] += basis[i] * value;
                    for (int j = 0; j < 3; j++)
                        normal[i, j] += basis[i] * basis[j];
                }
            }
            double[] coefficients = MathNet.Numerics.LinearAlgebra.Matrix<double>.Build.DenseOfArray(normal)
                .Solve(MathNet.Numerics.LinearAlgebra.Vector<double>.Build.DenseOfArray(rhs)).ToArray();
            double a = coefficients[0], b = coefficients[1];
            // p − p₀ = R·sin(ω(t − τ)) = R·sin ωt·cos ωτ − R·cos ωt·sin ωτ
            double delayPhase = Math.Atan2(-a, b);
            double expectedDelay = distance / c;
            double delay = delayPhase / omega;
            delay += Math.Round((expectedDelay - delay) * frequency) / frequency;
            return (Math.Sqrt(a * a + b * b) / amplitude, Math.Abs(distance / delay / c - 1.0));
        }

        [Test]
        public void DampingLimitsAreMetWithTheGridDerivedFromTheTimeStep()
        {
            // Outer step 0.01 s, one hydraulic sub-step, grid from section 3.5 at Cr_target = 0.95.
            const double outerStep = 0.01, c = 1500.0;
            int intervals = HydraulicTimeStepping.IntervalCount(5000.0, c, outerStep, 0.95);
            var (amplitude, phaseError) = SineWave(intervals, 0.95, outerStep: outerStep);
            TestContext.Out.WriteLine($"Δs = {5000.0 / intervals:F2} m, Cr = {c * outerStep * intervals / 5000.0:F4}: amplitude {amplitude:F4} and phase-speed error {phaseError:G3} after 5 km at 1 Hz");
            Assert.Multiple(() =>
            {
                Assert.That(5000.0 / intervals, Is.EqualTo(c * outerStep / 0.95).Within(0.1), "Δs ≈ 16 m");
                Assert.That(amplitude, Is.GreaterThanOrEqualTo(0.95), "amplitude kept over 5 km at 1 Hz");
                Assert.That(phaseError, Is.LessThanOrEqualTo(0.005), "phase-speed error over 5 km at 1 Hz");
            });
        }

        [Test]
        public void CourantOneTransportsWavesWithoutDamping()
        {
            var (amplitude, phaseError) = SineWave(312, 1.0);
            TestContext.Out.WriteLine($"Cr = 1: amplitude {amplitude:F6}, phase-speed error {phaseError:G3}");
            Assert.Multiple(() =>
            {
                Assert.That(amplitude, Is.EqualTo(1.0).Within(2e-3));
                Assert.That(phaseError, Is.LessThan(1e-3));
            });
        }

        [TestCase(0.75)]
        [TestCase(0.5)]
        public void LinearInterpolationDampingIsFirstOrderInTheGridSpacing(double courant)
        {
            // 2.5 km at 2 Hz: twice the damping exponent of 5 km at 1 Hz, at half the cost; the order does not depend on it.
            const double distance = 2500.0, frequency = 2.0, c = 1500.0;
            var coarse = SineWave(78, courant, distance, frequency);
            var fine = SineWave(156, courant, distance, frequency);
            double k = 2.0 * Math.PI * frequency / c;
            double Predicted(double ds) => Math.Exp(-0.5 * (1.0 - courant) * k * k * ds * distance);
            double order = Math.Log2(Math.Log(coarse.Amplitude) / Math.Log(fine.Amplitude));
            TestContext.Out.WriteLine($"Cr = {courant}: amplitude {coarse.Amplitude:F4} (Δs = {distance / 78:F1} m, predicted {Predicted(distance / 78):F4}) and {fine.Amplitude:F4} (Δs = {distance / 156:F1} m, predicted {Predicted(distance / 156):F4}); order {order:F3}");
            Assert.Multiple(() =>
            {
                Assert.That(order, Is.InRange(0.9, 1.1), "first order");
                Assert.That(coarse.Amplitude, Is.EqualTo(Predicted(distance / 78)).Within(0.01), "amplification factor of linear interpolation, coarse grid");
                Assert.That(fine.Amplitude, Is.EqualTo(Predicted(distance / 156)).Within(0.01), "amplification factor of linear interpolation, fine grid");
                Assert.That(fine.PhaseSpeedError, Is.LessThan(0.005));
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Time step
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void StepBeyondTheCflLimitIsRejected()
        {
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(1000.0, 0.0, 0.0), 0.1, 0.0), 100, Liquid(1000.0, 1.0e5, 1000.0));
            branch.SetState(Uniform(101, 1.0e5), Uniform(101, 0.0));
            Conduit conduit = Build(branch, new PressureBoundaryCondition(2.0e5), new ClosedEndBoundaryCondition());
            Assert.Throws<InvalidOperationException>(() => conduit.Network.Step(1.5 * branch.IntervalLength / 1000.0));
        }

        [Test]
        public void AdvanceSplitsAnOuterStepIntoStableSubSteps()
        {
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(1000.0, 0.0, 0.0), 0.1, 0.0), 100, Liquid(1000.0, 1.0e5, 1000.0));
            branch.SetState(Uniform(101, 1.0e5), Uniform(101, 0.0));
            Conduit conduit = Build(branch, new PressureBoundaryCondition(2.0e5), new ClosedEndBoundaryCondition());
            int subSteps = conduit.Network.Advance(0.1);
            Assert.Multiple(() =>
            {
                // Δs = 10 m, c = 1000 m/s, Cr 0.95: Δt ≤ 9.5 ms, so 0.1 s needs at least 11 sub-steps
                Assert.That(subSteps, Is.GreaterThanOrEqualTo(11).And.LessThanOrEqualTo(12));
                Assert.That(conduit.Network.Time, Is.EqualTo(0.1).Within(1e-15));
                Assert.That(HydraulicTimeStepping.IntervalCount(1000.0, 1000.0, 0.01, 0.95), Is.EqualTo(95), "Δs ≥ (|u| + c)·Δt/Cr");
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Beyond stage 1: thermal term (derivation note D1) and the node formula with two branches
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void SteadyFlowAlongATemperatureGradientKeepsTheMassRate()
        {
            // Vertical pipe along a geothermal gradient with the polynomial PVT law: the velocity changes with
            // the density, the mass rate does not. Without the thermal term s₁* of D1 the outlet mass rate
            // would drift by about ρ_T·ΔT/ρ ≈ 3 %.
            const double length = 2000.0, diameter = 0.1, mu = 0.02, outletPressure = 3.5e7;
            const int n = 200;
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            var thermal = new LinearGeothermalTemperature(290.0, 0.03);
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 1.0), diameter, 4.6e-5), n, Liquid(0, 0, 0, mu, thermal, pvt));
            branch.InitializeAtRest(outletPressure, FlowPathEnd.Outlet);
            double massRate = branch.Density[0] * branch.Area * 2.0;
            Conduit conduit = Build(branch, MassRateBoundaryCondition.Ramp(massRate, 5.0), new PressureBoundaryCondition(outletPressure));
            for (int k = 0; k < 4000; k++)
                conduit.Network.Advance(0.01);

            double maximumDeviation = Enumerable.Range(0, n + 1).Max(i => Math.Abs(branch.Density[i] * branch.Area * branch.Velocity[i] - massRate)) / massRate;
            TestContext.Out.WriteLine($"u_in = {branch.Velocity[0]:F5} m/s, u_out = {branch.Velocity[n]:F5} m/s, ρ_in = {branch.Density[0]:F2}, ρ_out = {branch.Density[n]:F2} kg/m³; max relative mass-rate deviation {maximumDeviation:G3}");
            Assert.Multiple(() =>
            {
                Assert.That(Math.Abs(branch.Velocity[n] / branch.Velocity[0] - 1.0), Is.GreaterThan(0.01), "the velocity changes along the pipe");
                Assert.That(maximumDeviation, Is.LessThan(5e-5), "the mass rate does not, to the first-order error of the scheme");
            });
        }

        [TestCase(1.0, TestName = "AreaChangeTransmitsAndReflects(identical pipes)")]
        [TestCase(0.4, TestName = "AreaChangeTransmitsAndReflects(area ratio 0.4)")]
        public void AreaChangeTransmitsAndReflects(double areaRatio)
        {
            // Two pipes in series joined by a node: transmitted 2·B₂/(B₁ + B₂), reflected (B₂ − B₁)/(B₁ + B₂),
            // with B = ρ·c/A (section 3.4 of the plan; the paper's eq. 91 divides by zero for identical pipes).
            const double length = 1000.0, c = 1000.0, p0 = 1.0e5, dp = 1.0e4, d1 = 0.1;
            const int n = 100;
            double d2 = d1 * Math.Sqrt(areaRatio);
            HydraulicSubModels liquid = Liquid(1000.0, p0, c);
            var first = new ConduitBranch("first", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), d1, 0.0), n, liquid);
            var second = new ConduitBranch("second", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), d2, 0.0), n, liquid);
            first.SetState(Uniform(n + 1, p0), Uniform(n + 1, 0.0));
            second.SetState(Uniform(n + 1, p0), Uniform(n + 1, 0.0));
            var inlet = new HydraulicNode("inlet", new PressureBoundaryCondition(p0 + dp)).Connect(first, FlowPathEnd.Inlet);
            var junction = new HydraulicNode("junction").Connect(first, FlowPathEnd.Outlet).Connect(second, FlowPathEnd.Inlet);
            var outlet = new HydraulicNode("outlet", new ClosedEndBoundaryCondition()).Connect(second, FlowPathEnd.Outlet);
            var network = new HydraulicNetwork(new[] { first, second }, new[] { inlet, junction, outlet }, 1.0);
            while (network.Time < 1.7 * length / c)
                network.Step(network.MaximumStableTimeStep());

            double transmitted = 2.0 / (1.0 + areaRatio);    // 2·B₂/(B₁ + B₂) with B ∝ 1/A
            double reflected = (1.0 - areaRatio) / (1.0 + areaRatio);
            Assert.Multiple(() =>
            {
                Assert.That((second.Pressure[n / 2] - p0) / dp, Is.EqualTo(transmitted).Within(2e-3), "transmitted wave in the second pipe");
                Assert.That((first.Pressure[n / 2] - p0) / dp, Is.EqualTo(1.0 + reflected).Within(2e-3), "incident plus reflected wave in the first pipe");
                Assert.That(first.OutletMassRate, Is.EqualTo(second.InletMassRate).Within(1e-12 * Math.Abs(first.OutletMassRate)), "mass conservation at the node");
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Performance (section 7 of the plan)
        // ----------------------------------------------------------------------------------------------

        [Test, Explicit, Category("Benchmark")]
        public void CostOfOneHydraulicStep()
        {
            const int n = 1000;
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(5000.0, 2500.0, -0.5), 0.1, 4.6e-5), n, Liquid(1000.0, 1.0e5, 1400.0, 1e-3));
            branch.InitializeAtRest(1.0e6, FlowPathEnd.Outlet);
            Conduit conduit = Build(branch, MassRateBoundaryCondition.Ramp(30.0, 1.0), new PressureBoundaryCondition(1.0e6));
            for (int k = 0; k < 200; k++)
                conduit.Network.Step(conduit.Network.MaximumStableTimeStep());
            const int steps = 5000;
            var watch = Stopwatch.StartNew();
            for (int k = 0; k < steps; k++)
                conduit.Network.Step(conduit.Network.MaximumStableTimeStep());
            watch.Stop();
            double perStep = watch.Elapsed.TotalMilliseconds / steps;
            TestContext.Out.WriteLine($"{n + 1} grid points, turbulent Newtonian friction: {perStep * 1000:F1} µs per step, {perStep * 1e6 / (n + 1):F1} ns per grid point and step");
        }
    }
}
