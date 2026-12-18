using System.Diagnostics;
using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 5 of the integration plan: the hydraulic model inside <see cref="Solver"/>, in coupling mode
    /// Uncoupled, driven by the flow-rate set points.
    /// </summary>
    public class SolverIntegrationTests
    {
        private static SetPoints SetPoints(double flowRate) => new() { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = 0.0, FlowRate = flowRate };

        private static (Solver Solver, Output Output, State State) Run(HydraulicCouplingMode mode, int steps, Func<int, SetPoints> setPoints, double initialFlowRate = 0.0, Action<Configuration>? configure = null)
        {
            Configuration configuration = HydraulicFixtures.Configuration(mode, initialFlowRate);
            configure?.Invoke(configuration);
            var parameters = new SimulationParameters(configuration);
            var solver = new Solver(parameters, in configuration);
            State state = null!;
            Output output = null!;
            for (int k = 0; k < steps; k++)
                (state, output, _) = solver.OuterStep(setPoints(k));
            return (solver, output, state);
        }

        [Test]
        public void UncoupledHydraulicsLeaveTheMechanicsUnchanged()
        {
            // The same second of simulation with and without the hydraulic model, the pumps starting at 0.3 s
            static SetPoints Schedule(int step) => SetPoints(step < 30 ? 0.0 : 0.03);
            var off = Run(HydraulicCouplingMode.Off, 100, Schedule);
            var uncoupled = Run(HydraulicCouplingMode.Uncoupled, 100, Schedule);
            Assert.Multiple(() =>
            {
                Assert.That(off.Output.SimulationHealthy && uncoupled.Output.SimulationHealthy, "the mechanics runs: the comparison is not between two diverged states");
                Assert.That(Math.Abs(off.State.TopDrive.AngularVelocity), Is.GreaterThan(1.0), "the top drive turns the string");
                Assert.That(off.Solver.Hydraulics, Is.Null);
                Assert.That(uncoupled.Solver.Hydraulics, Is.Not.Null);
                Assert.That(uncoupled.Solver.Hydraulics!.FlowRateIn, Is.GreaterThan(0.0), "the pumps run in the hydraulic model");
                Assert.That(uncoupled.Output.WeightOnBit, Is.EqualTo(off.Output.WeightOnBit), "weight on bit");
                Assert.That(uncoupled.Output.TorqueOnBit, Is.EqualTo(off.Output.TorqueOnBit), "torque on bit");
                Assert.That(uncoupled.Output.BitRotationInRPM, Is.EqualTo(off.Output.BitRotationInRPM), "bit rotation");
                Assert.That(uncoupled.Output.BitVelocity, Is.EqualTo(off.Output.BitVelocity), "bit velocity");
                Assert.That(uncoupled.Output.SensorTension, Is.EqualTo(off.Output.SensorTension), "tension at the sensor");
                Assert.That(uncoupled.Output.TensionProfile.ToArray(), Is.EqualTo(off.Output.TensionProfile.ToArray()), "tension profile");
                Assert.That(uncoupled.State.AngularVelocity.ToArray(), Is.EqualTo(off.State.AngularVelocity.ToArray()), "angular velocities");
                Assert.That(uncoupled.State.ZDisplacement.ToArray(), Is.EqualTo(off.State.ZDisplacement.ToArray()), "axial displacements");
                Assert.That(uncoupled.State.TopDrive.TopDriveMotorTorque, Is.EqualTo(off.State.TopDrive.TopDriveMotorTorque), "top-drive torque");
            });
        }

        [Test]
        public void SppAndBhpEqualTheStandAloneUTube()
        {
            // Pumps ramped towards 1800 L/min from 0.1 s; 1 s of simulation in the solver and in the stand-alone network
            const int steps = 100;
            static SetPoints Schedule(int step) => SetPoints(step < 10 ? 0.0 : 0.03);
            var (solver, output, _) = Run(HydraulicCouplingMode.Uncoupled, steps, Schedule);
            HydraulicModel model = solver.Hydraulics!;

            // Stand-alone U-tube of stage 3 with the same closures, geometry, grid and set points
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled);
            HydraulicSubModels subModels = HydraulicSubModelFactory.Create(configuration);
            double suctionDensity = subModels.LiquidPvt.Density(HydraulicConventions.AtmosphericPressure, configuration.FluidTemperature);
            var pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, 0.0, configuration.HydraulicPumpRampTime);
            DrillStringHydraulicGeometry drillString = DrillStringHydraulicGeometry.FromDrillString(configuration.DrillString, configuration.BitDepth, configuration.TopOfStringPosition);
            CirculationSystem reference = CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = drillString,
                Annulus = AnnulusHydraulicGeometry.Build(drillString, HydraulicFixtures.HoleDiameterAt, HydraulicFixtures.HoleSectionBottomDepths, 0.0),
                HoleDepth = configuration.HoleDepth,
                HoleDiameterAt = HydraulicFixtures.HoleDiameterAt,
                VerticalDepthAt = new SimulatorTrajectory(new SimulationParameters(configuration).Drillstring, configuration.Trajectory!).VerticalDepthAt,
                SubModels = subModels,
                Grid = new HydraulicGridSettings { TimeStep = configuration.TimeStep },
                Pump = pump,
                Outlet = new PressureBoundaryCondition(configuration.WellheadPressure)
            });
            reference.InitializeAtRest(0.0);
            for (int k = 0; k < steps; k++)
            {
                pump.SetTarget(suctionDensity * Schedule(k).FlowRate, reference.Network.Time);
                reference.Network.Advance(configuration.TimeStep);
            }
            TestContext.Out.WriteLine($"after {steps * configuration.TimeStep:F1} s: SPP {model.TopOfStringPressure / 1e5:F4} bar (stand-alone {reference.PumpNode.Pressure / 1e5:F4}), BHP {model.BottomholePressure / 1e5:F4} bar (stand-alone {reference.BitOutletNode.Pressure / 1e5:F4}), flow in {model.FlowRateIn * 60000:F1} L/min, out {model.FlowRateOut * 60000:F1} L/min, pit {model.PitVolumeChange * 1000:F1} L, ECD {model.EquivalentCirculatingDensityAtBit:F1} kg/m³");
            Assert.Multiple(() =>
            {
                Assert.That(output.SimulationHealthy, "the mechanics runs alongside");
                Assert.That(ReferenceEquals(output.Hydraulics, model), "the output exposes the model");
                Assert.That(model.HasFailed, Is.False);
                Assert.That(model.Time, Is.EqualTo(steps * configuration.TimeStep).Within(1e-9), "the hydraulics advance with the outer step");
                Assert.That(model.TopOfStringPressure, Is.EqualTo(reference.PumpNode.Pressure).Within(1e-9 * reference.PumpNode.Pressure), "SPP");
                Assert.That(model.BottomholePressure, Is.EqualTo(reference.BitOutletNode.Pressure).Within(1e-9 * reference.BitOutletNode.Pressure), "BHP");
                Assert.That(model.FlowRateIn, Is.EqualTo(0.03 * (1.0 - 0.1) / 5.0).Within(1e-9), "the 5 s pump ramp started at 0.1 s");
            });
        }

        [Test]
        public void SetPointsDriveThePumpThroughTheRamp()
        {
            // A ramp of 0.5 s set at t = 0.1 s, then a second set point at t = 0.3 s: the ramp restarts from where it is
            var (solver, _, _) = Run(HydraulicCouplingMode.Uncoupled, 40, step => SetPoints(step < 10 ? 0.0 : step < 30 ? 0.02 : 0.01),
                configure: configuration => configuration.HydraulicPumpRampTime = 0.5);
            HydraulicModel model = solver.Hydraulics!;
            double atSecondSetPoint = 0.02 * (0.3 - 0.1) / 0.5;
            Assert.That(model.FlowRateIn, Is.EqualTo(atSecondSetPoint + (0.01 - atSecondSetPoint) * (0.4 - 0.3) / 0.5).Within(1e-9));
        }

        [Test]
        public void NonNewtonianRheologyNeedsFlowCurves()
        {
            // The fixture's fluid description has no rheometer flow curves to fit
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled);
            configuration.HydraulicRheologyModel = HydraulicRheologyModel.HerschelBulkley;
            Assert.Throws<InvalidOperationException>(() => HydraulicSubModelFactory.Create(configuration));
        }

        [Test]
        public void HerschelBulkleyMudCirculatesWithAHigherPumpPressureThanTheNewtonianFluid()
        {
            static SetPoints Schedule(int step) => SetPoints(step < 10 ? 0.0 : 0.02);
            var newtonian = Run(HydraulicCouplingMode.Uncoupled, 60, Schedule);
            var mud = Run(HydraulicCouplingMode.Uncoupled, 60, Schedule, configure: configuration =>
            {
                configuration.HydraulicRheologyModel = HydraulicRheologyModel.HerschelBulkley;
                configuration.DrillingFluidDescription.FlowCurve = NonNewtonianFrictionTests.MudFlowCurve();
            });
            HydraulicModel a = newtonian.Solver.Hydraulics!, b = mud.Solver.Hydraulics!;
            TestContext.Out.WriteLine($"SPP Newtonian {a.TopOfStringPressure / 1e5:F3} bar, Herschel–Bulkley {b.TopOfStringPressure / 1e5:F3} bar");
            Assert.Multiple(() =>
            {
                Assert.That(b.FailureMessage, Is.Null);
                Assert.That(double.IsFinite(b.TopOfStringPressure) && double.IsFinite(b.BottomholePressure), Is.True);
                Assert.That(b.FlowRateIn, Is.EqualTo(a.FlowRateIn).Within(1e-12), "same pump schedule");
                // τ_y of 4 to 7.5 Pa with K of 0.25 to 0.5 Pa·sⁿ lose more than the default 0.02 Pa·s
                Assert.That(b.TopOfStringPressure, Is.GreaterThan(a.TopOfStringPressure));
            });
            // Stopping the pumps brings the mud back towards rest without a failure of the hydraulics
            var stopped = Run(HydraulicCouplingMode.Uncoupled, 150, step => SetPoints(step < 10 || step >= 70 ? 0.0 : 0.02), configure: configuration =>
            {
                configuration.HydraulicRheologyModel = HydraulicRheologyModel.HerschelBulkley;
                configuration.DrillingFluidDescription.FlowCurve = NonNewtonianFrictionTests.MudFlowCurve();
            });
            Assert.That(stopped.Solver.Hydraulics!.FailureMessage, Is.Null);
        }

        [Test]
        public void UnknownCouplingModesAreRejected()
        {
            // Off, Uncoupled, OneWay (stage 6) and TwoWay (stage 8) are the modes; any other value is refused
            Configuration configuration = HydraulicFixtures.Configuration((HydraulicCouplingMode)99);
            var parameters = new SimulationParameters(configuration);
            Assert.Throws<NotSupportedException>(() => new Solver(parameters, in configuration));
        }

        [Test, Explicit, Category("Benchmark")]
        public void OverheadOfTheHydraulicsOnTheOuterStep()
        {
            // Target of the plan: hydraulics below 10 % of the outer step. The cost of the mechanics varies from
            // step to step, so the hydraulics is timed on its own, on the same well, and compared with it.
            const int steps = 300;
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Off, 0.03);
            var parameters = new SimulationParameters(configuration);
            var solver = new Solver(parameters, in configuration);
            for (int k = 0; k < 20; k++)
                solver.OuterStep(SetPoints(0.03));
            var watch = Stopwatch.StartNew();
            for (int k = 0; k < steps; k++)
                solver.OuterStep(SetPoints(0.03));
            double mechanics = watch.Elapsed.TotalMilliseconds / steps;

            Configuration hydraulicConfiguration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled, 0.03);
            var model = new HydraulicModel(hydraulicConfiguration, parameters.Trajectory, parameters.Wellbore);
            for (int k = 0; k < 20; k++)
                model.Advance(configuration.TimeStep);
            watch.Restart();
            for (int k = 0; k < steps; k++)
                model.Advance(configuration.TimeStep);
            double hydraulics = watch.Elapsed.TotalMilliseconds / steps;
            int points = model.Circulation.Network.Branches.Sum(b => b.IntervalCount + 1);
            TestContext.Out.WriteLine($"outer step of the mechanics {mechanics:F3} ms; hydraulics {hydraulics:F3} ms for {points} grid points, {model.Circulation.Network.Branches.Count} conduits and {model.Circulation.Network.Links.Count} lumped elements: {hydraulics / mechanics:P1} of the outer step");
        }
    }
}
