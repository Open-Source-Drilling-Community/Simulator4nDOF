using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using GelModel = OSDC.DotnetLibraries.Drilling.Rheology.GelModel;
using GelState = OSDC.DotnetLibraries.Drilling.Rheology.GelState;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// A gelling mud: the yield stress that holds it grows with the time at rest and breaks down in flow
    /// (<c>ConduitBranch.Gel.cs</c>, <see cref="GelSettings"/>).
    /// </summary>
    public class GelTests
    {
        private const double TauY = 6.0;
        private const double Length = 1000.0;
        private const double Diameter = 0.1;
        private const double OutletPressure = 20e5;

        private static readonly IRheologyModel Mud = new HerschelBulkleyRheology(TauY, 0.4, 0.65);
        private static readonly GelModel Gel = new(2.0, 10.0, 0.75, 10.0, 100.0);

        private static HydraulicSubModels Models(GelModel? gel, IRheologyModel? rheology = null, HydraulicSubModels? well = null)
        {
            var friction = new GeneralizedNewtonianWallFriction();
            return new HydraulicSubModels
            {
                LiquidPvt = well?.LiquidPvt ?? new ConstantCompressibilityPvt(1400.0, 1e5, 1200.0),
                SoundSpeed = well?.SoundSpeed ?? new PvtSoundSpeed(),
                Rheology = new ConstantRheologyProvider(rheology ?? Mud),
                PipeFriction = friction,
                AnnulusFriction = friction,
                Thermal = well?.Thermal ?? new UniformTemperature(300.0),
                Gel = gel == null ? null : new GelSettings(gel)
            };
        }

        /// <summary>A horizontal pipe at rest between a condition at the inlet and a constant pressure.</summary>
        private static (HydraulicNetwork Network, ConduitBranch Branch, HydraulicNode Inlet) Pipe(HydraulicSubModels models, Func<double, IHydraulicBoundaryCondition> inlet,
            FrictionTreatment treatment = FrictionTreatment.ExplicitAtFoot)
        {
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(Length, 1000.0, 0.0), Diameter, 4.6e-5), 50, models, treatment);
            branch.InitializeAtRest(OutletPressure, FlowPathEnd.Outlet);
            var inletNode = new HydraulicNode("inlet", inlet(branch.Pressure[0])).Connect(branch, FlowPathEnd.Inlet);
            var outletNode = new HydraulicNode("outlet", new PressureBoundaryCondition(OutletPressure)).Connect(branch, FlowPathEnd.Outlet);
            return (new HydraulicNetwork(new[] { branch }, new[] { inletNode, outletNode }, 0.95), branch, inletNode);
        }

        private static void Advance(HydraulicNetwork network, double duration, Action? every = null)
        {
            for (int k = 0; k < (int)Math.Round(duration / 0.1); k++)
            {
                network.Advance(0.1);
                every?.Invoke();
            }
        }

        [Test]
        public void TheGelHoldsMoreTheLongerTheMudRests([Values] FrictionTreatment treatment, [Values(60.0, 600.0)] double rest)
        {
            RampedBoundaryCondition? pressure = null;
            var (network, branch, inlet) = Pipe(Models(Gel), start => pressure = new RampedBoundaryCondition(HydraulicBoundaryKind.Pressure, start, 5.0), treatment);
            double atRest = inlet.Pressure;
            Advance(network, rest);
            double strength = Gel.Strength(Gel.AfterRest(rest));
            Assert.That(branch.GelStrengthAt(500.0), Is.EqualTo(strength).Within(1e-6), "the build-up of the package");
            // A pressure at the inlet that half the gel would hold, above what the yield stress holds: it stands still. The pressure
            // reaches the mud from the inlet on, which breaks part of the gel there
            double held = 4.0 * (TauY + strength) * Length / Diameter;
            pressure!.SetTarget(atRest + 4.0 * (TauY + 0.5 * strength) * Length / Diameter, network.Time);
            Advance(network, 30.0);
            double standing = branch.Velocity.Max(Math.Abs);
            pressure.SetTarget(atRest + 1.1 * held, network.Time);
            Advance(network, 60.0);
            TestContext.Out.WriteLine($"{strength:F2} Pa after {rest} s; |u| ≤ {standing:G3} m/s with half the gel loaded, {branch.Velocity[25]:F3} m/s at 110 %");
            Assert.Multiple(() =>
            {
                Assert.That(standing, Is.LessThan(1e-9));
                Assert.That(branch.Velocity[25], Is.GreaterThan(0.1), "and it flows once the gel yields");
            });
        }

        [Test]
        public void FlowBreaksTheGelAndLeavesThePressureOfTheMudWithoutGel()
        {
            double[] Run(GelModel? gel, double rest, double flow, out double peak, out double early)
            {
                RampedBoundaryCondition? pump = null;
                var (network, branch, inlet) = Pipe(Models(gel), _ => pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, 0.0, 5.0));
                double atRest = inlet.Pressure, highest = 0.0;
                Advance(network, rest);
                pump!.SetTarget(10.0, network.Time);
                Advance(network, 60.0, () => highest = Math.Max(highest, inlet.Pressure - atRest));
                early = branch.GelStrengthAt(500.0);
                Advance(network, flow);
                peak = highest;
                return new[] { inlet.Pressure - atRest, branch.GelStrengthAt(500.0) };
            }
            double[] without = Run(null, 600.0, 200.0, out double peakWithout, out _);
            Run(Gel, 60.0, 0.0, out double peakShort, out _);
            double[] longRest = Run(Gel, 600.0, 900.0, out double peakLong, out double early);
            // 60 s after the start of a 5 s ramp the slow part remains. The mud at the middle of the pipe has moved in from upstream,
            // where it rested as long
            double slow = 0.25 * Gel.Strength(Gel.AfterRest(600.0));
            TestContext.Out.WriteLine($"Peak {peakWithout / 1e5:F2} bar without gel, {peakShort / 1e5:F2} after 1 min, {peakLong / 1e5:F2} after 10 min; steady {without[0] / 1e5:F3}, {longRest[0] / 1e5:F3} bar; gel {early:F3} Pa after 60 s");
            Assert.Multiple(() =>
            {
                Assert.That(peakShort, Is.GreaterThan(peakWithout + 1e4));
                Assert.That(peakLong, Is.GreaterThan(peakShort + 1e4));
                Assert.That(early, Is.InRange(slow * Math.Exp(-0.6), slow * Math.Exp(-0.5)));
                Assert.That(longRest[1], Is.LessThan(1e-3));
                Assert.That(longRest[0], Is.EqualTo(without[0]).Within(0.01).Percent);
            });
        }

        [Test]
        public void AMudWithoutYieldStressDoesNotGel()
        {
            var (network, branch, _) = Pipe(Models(Gel, new PowerLawRheology(0.8, 0.6)), start => new PressureBoundaryCondition(start));
            Advance(network, 60.0);
            Assert.That(branch.GelStrengthAt(500.0), Is.EqualTo(0.0));
        }

        [Test]
        public void TheWellNeedsAHigherPressureAfterAStop()
        {
            // The U-tube with its lumped passages: 5 min of rest in the well, and the gel carried through its nodes when it restarts
            HydraulicSubModels newtonian = HydraulicFixtures.SubModels(0.02);
            double Peak(GelModel? gel, out double strength, out double left)
            {
                const double step = 0.05;
                var pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, 0.0, 30.0);
                CirculationSystem well = HydraulicFixtures.UTube(Models(gel, well: newtonian), pump, new PressureBoundaryCondition(MovingStringTests.BackPressure), timeStep: step);
                well.InitializeAtRest(0.0);
                double atRest = well.PumpNode.Pressure, peak = 0.0;
                for (int k = 0; k < 6000; k++)
                    well.Network.Advance(step);
                strength = well.AnnulusGelStrengthAt(2000.0);
                pump.SetTarget(10.0, well.Network.Time);
                for (int k = 0; k < 4000; k++)
                {
                    well.Network.Advance(step);
                    peak = Math.Max(peak, well.PumpNode.Pressure - atRest);
                }
                left = well.AnnulusGelStrengthAt(2000.0);
                return peak;
            }
            double without = Peak(null, out _, out _), with = Peak(Gel, out double gelled, out double remaining);
            TestContext.Out.WriteLine($"Peak {without / 1e5:F2} bar without gel, {with / 1e5:F2} bar with {gelled:F2} Pa of gel; {remaining:F3} Pa left");
            Assert.Multiple(() =>
            {
                Assert.That(gelled, Is.EqualTo(Gel.Strength(Gel.AfterRest(300.0))).Within(1).Percent);
                Assert.That(with, Is.GreaterThan(without + 2e5));
                Assert.That(remaining, Is.LessThan(0.1 * gelled));
            });
        }

        [Test]
        public void RotationOfTheStringBreaksTheGel()
        {
            // Pumps off with the string still for 2 min, then rotating: the gel of the annulus breaks, that inside the string stays
            var well = new MovingStringTests.MovingWell(Models(Gel, well: HydraulicFixtures.SubModels(0.02)), 0.0, _ => (0.0, 0.0, 0.0), topOfString: -30.0,
                outletPressure: MovingStringTests.BackPressure, timeStep: 0.05, lateral: time => (time > 120.0 ? 6.0 : 0.0, 0.0, 0.0));
            for (int k = 0; k < 2400; k++)
                well.Advance(0.05);
            double annulus = well.System.AnnulusGelStrengthAt(2000.0), inside = well.System.StringGelStrengthAt(2000.0);
            for (int k = 0; k < 1200; k++)
                well.Advance(0.05);
            double annulusAfter = well.System.AnnulusGelStrengthAt(2000.0), insideAfter = well.System.StringGelStrengthAt(2000.0);
            TestContext.Out.WriteLine($"Annulus {annulus:F2} → {annulusAfter:F2} Pa, string {inside:F2} → {insideAfter:F2} Pa");
            Assert.Multiple(() =>
            {
                Assert.That(annulus, Is.EqualTo(Gel.Strength(Gel.AfterRest(120.0))).Within(2).Percent);
                Assert.That(annulusAfter, Is.LessThan(0.2 * annulus));
                Assert.That(insideAfter, Is.GreaterThan(inside));
            });
        }

        [Test]
        public void TheGelSurvivesTheEventsOfTheGrid()
        {
            // A string that moves breaks the gel at the rate of the model, no faster when the bit crosses grid points; a new
            // element at the top leaves the gel of the string where it is
            const double rest = 120.0;
            var still = new MovingStringTests.MovingWell(Models(Gel, well: HydraulicFixtures.SubModels(0.02)), 0.0,
                time => time > rest ? (2.0 * (time - rest), 2.0, 0.0) : (0.0, 0.0, 0.0), topOfString: -30.0,
                holeDepth: 4100.0, outletPressure: 3.0 * MovingStringTests.BackPressure, timeStep: 0.02);
            for (int k = 0; k < 6000; k++)
                still.Advance(0.02);
            int start = still.System.BitGridPoint;
            double before = still.System.AnnulusGelStrengthAt(2000.0);
            for (int k = 0; k < 1000; k++)
                still.Advance(0.02);
            double after = still.System.AnnulusGelStrengthAt(2000.0);
            double expected = before * (0.75 * Math.Exp(-2.0) + 0.25 * Math.Exp(-0.2));

            var well = new MovingStringTests.MovingWell(Models(Gel, well: HydraulicFixtures.SubModels(0.02)), 0.0, _ => (0.0, 0.0, 0.0), topOfString: 0.0,
                outletPressure: MovingStringTests.BackPressure, timeStep: 0.05);
            for (int k = 0; k < 2400; k++)
                well.Advance(0.05);
            double inside = well.System.StringGelStrengthAt(2000.0);
            well.AddElement(27.0);
            TestContext.Out.WriteLine($"Bit moved {still.System.BitGridPoint - start} grid points: {before:F2} → {after:F2} Pa (break-down alone {expected:F2}); string {inside:F2} → {well.System.StringGelStrengthAt(2000.0):F2} Pa");
            Assert.Multiple(() =>
            {
                Assert.That(still.System.BitGridPoint, Is.GreaterThan(start), "the grid was rebuilt");
                Assert.That(after, Is.EqualTo(expected).Within(5).Percent);
                Assert.That(inside, Is.GreaterThan(1.0));
                Assert.That(well.System.StringGelStrengthAt(2000.0), Is.EqualTo(inside).Within(1).Percent);
            });
        }

        [Test]
        public void TheStringFeelsTheGel()
        {
            var segment = new FrictionSegment { CrossSection = FlowGeometry.Annulus, OuterDiameter = 0.2159, InnerDiameter = 0.127, Roughness = 4.6e-5, Length = 1.0 };
            var friction = new GeneralizedNewtonianWallFriction();
            double Inner(double velocity, double? share, double gel) =>
                ConduitFriction.WallStresses(segment, friction, NoAnnularCorrection.Instance, velocity, 1400.0, Mud, share, gel).InnerWall;
            Assert.Multiple(() =>
            {
                Assert.That(Inner(0.0, 0.4, 5.0), Is.EqualTo(0.4 * (TauY + 5.0)).Within(1e-9));
                Assert.That(Inner(0.5, 1.0, 5.0), Is.EqualTo(Inner(0.5, null, 0.0) + 5.0).Within(1e-9));
                Assert.That(Inner(-0.5, null, 5.0), Is.EqualTo(Inner(-0.5, null, 0.0) - 5.0).Within(1e-9));
            });
        }

        // ------------------------------------------------------------------------------------------------
        // Gel strengths of the fluid description
        // ------------------------------------------------------------------------------------------------

        private static GaussianDrillingProperty Value(double value) => new() { GaussianValue = new GaussianDistribution { Mean = value } };

        private static GelData Reading(double time, double stress, double? temperature = null) =>
            new() { GelDuration = Value(time), GelStrength = Value(stress), Temperature = temperature is double t ? Value(t) : null };

        private static GelSettings Fit(params GelData[] table) => GelSettings.FromDescription(table, new ConstantRheologyProvider(Mud), 293.15, 0.75, 10.0, 100.0);

        [Test]
        public void GelReadingsAreFittedAboveTheStressOfTheFlowingMud()
        {
            double flowing = Mud.ShearStress(GelSettings.ReadingShearRate);
            GelSettings gel = Fit(Reading(10.0, flowing + 2.0), Reading(600.0, flowing + 7.0));
            // A first reading that shows no gel is taken as the least the law can give
            GelSettings flat = Fit(Reading(10.0, flowing - 0.5), Reading(600.0, flowing + 6.0));
            // The strength halves from 300 to 330 K; beyond the measured temperatures it is held
            GelSettings hot = Fit(Reading(10.0, flowing + 2.0, 300.0), Reading(600.0, flowing + 8.0, 300.0), Reading(10.0, flowing + 1.0, 330.0), Reading(600.0, flowing + 4.0, 330.0));
            GelState tenMinutes = hot.Model.AfterRest(600.0);
            Assert.Multiple(() =>
            {
                Assert.That(gel.Strength(gel.Model.AfterRest(10.0), 350.0), Is.EqualTo(2.0).Within(1e-3));
                Assert.That(gel.Strength(gel.Model.AfterRest(600.0), 280.0), Is.EqualTo(7.0).Within(1e-3));
                Assert.That(flat.Strength(flat.Model.AfterRest(600.0), 293.15), Is.EqualTo(6.0).Within(1).Percent);
                Assert.That(flat.Strength(flat.Model.AfterRest(10.0), 293.15), Is.InRange(0.05, 0.2));
                Assert.That(hot.Strength(tenMinutes, 300.0), Is.EqualTo(8.0).Within(0.01));
                Assert.That(hot.Strength(tenMinutes, 330.0), Is.EqualTo(4.0).Within(0.01));
                Assert.That(hot.Strength(tenMinutes, 400.0), Is.EqualTo(4.0).Within(0.01));
                Assert.That(hot.Strength(tenMinutes, 277.0), Is.EqualTo(8.0).Within(0.01));
            });
        }

        [Test]
        public void TheTemperatureOfTheGelCanBeTurnedOff()
        {
            // The strength halves from 300 to 330 K. Without the temperature, one curve through all the readings
            double flowing = Mud.ShearStress(GelSettings.ReadingShearRate);
            GelData[] table = { Reading(10.0, flowing + 2.0, 300.0), Reading(600.0, flowing + 8.0, 300.0), Reading(10.0, flowing + 1.0, 330.0), Reading(600.0, flowing + 4.0, 330.0) };
            GelSettings Settings(bool ignore) => GelSettings.FromDescription(table, new ConstantRheologyProvider(Mud), 293.15, 0.75, 10.0, 100.0, ignore);
            GelSettings on = Settings(false), off = Settings(true);
            GelState rested = off.Model.AfterRest(600.0);
            Assert.Multiple(() =>
            {
                Assert.That(on.Strength(on.Model.AfterRest(600.0), 330.0), Is.EqualTo(4.0).Within(0.01));
                Assert.That(off.Strength(rested, 330.0), Is.EqualTo(off.Strength(rested, 300.0)), "the same at all temperatures");
                Assert.That(off.Strength(rested, 300.0), Is.InRange(4.0, 8.0));
            });

            // The setting reaches the fit
            foreach (bool ignore in new[] { false, true })
            {
                Simulator.DataModel.Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled);
                configuration.HydraulicRheologyModel = HydraulicRheologyModel.HerschelBulkley;
                configuration.HydraulicMudAtRest = HydraulicMudAtRest.SticksAndGels;
                configuration.HydraulicGelIgnoreTemperature = ignore;
                configuration.DrillingFluidDescription.FlowCurve = NonNewtonianFrictionTests.MudFlowCurve();
                configuration.DrillingFluidDescription.GellingProperties = new GellingProperties { GelPropertiesTable = table.ToList() };
                Assert.That(HydraulicSubModelFactory.Create(configuration).Gel!.Model.TemperatureExponent == 0.0, Is.EqualTo(ignore));
            }
        }

        [Test]
        public void GelReadingsThatDoNotGiveAGelAreRejected()
        {
            Assert.Multiple(() =>
            {
                Assert.That(() => GelSettings.FromDescription(null, new ConstantRheologyProvider(Mud), 293.15, 0.75, 10.0, 100.0), Throws.InvalidOperationException.With.Message.Contains("GelPropertiesTable"));
                Assert.That(() => Fit(Reading(10.0, 12.0)), Throws.InvalidOperationException.With.Message.Contains("two different times"));
                Assert.That(() => Fit(Reading(10.0, 5.0), Reading(600.0, 6.0)), Throws.InvalidOperationException.With.Message.Contains("does not gel"));
            });
        }

        [Test]
        public void OneSettingChoosesSticksGelsOrCreeps()
        {
            // Gelling needs sticking, so there is no combination of the two that does not work: a mud that cannot stick is refused
            double flowing = Mud.ShearStress(GelSettings.ReadingShearRate);
            Simulator.DataModel.Configuration Configuration(HydraulicMudAtRest atRest, HydraulicRheologyModel model = HydraulicRheologyModel.HerschelBulkley, bool readings = true)
            {
                Simulator.DataModel.Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled);
                configuration.HydraulicRheologyModel = model;
                configuration.HydraulicMudAtRest = atRest;
                configuration.DrillingFluidDescription.FlowCurve = NonNewtonianFrictionTests.MudFlowCurve();
                configuration.DrillingFluidDescription.GellingProperties = readings
                    ? new GellingProperties { GelPropertiesTable = new List<GelData> { Reading(10.0, flowing + 2.0), Reading(600.0, flowing + 7.0) } }
                    : null;
                return configuration;
            }
            HydraulicSubModels sticks = HydraulicSubModelFactory.Create(Configuration(HydraulicMudAtRest.Sticks));
            HydraulicSubModels gels = HydraulicSubModelFactory.Create(Configuration(HydraulicMudAtRest.SticksAndGels));
            HydraulicSubModels creeps = HydraulicSubModelFactory.Create(Configuration(HydraulicMudAtRest.Creeps));
            Assert.Multiple(() =>
            {
                Assert.That(HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled).HydraulicMudAtRest, Is.EqualTo(HydraulicMudAtRest.Creeps), "the default");
                Assert.That((((GeneralizedNewtonianWallFriction)sticks.PipeFriction).HoldsYieldStress, sticks.Gel == null), Is.EqualTo((true, true)));
                Assert.That((((GeneralizedNewtonianWallFriction)gels.PipeFriction).HoldsYieldStress, gels.Gel == null), Is.EqualTo((true, false)));
                Assert.That((((GeneralizedNewtonianWallFriction)creeps.PipeFriction).HoldsYieldStress, creeps.Gel == null), Is.EqualTo((false, true)));
                Assert.That(gels.Gel!.Model.SlowBreakTime, Is.EqualTo(100.0));
                foreach (HydraulicRheologyModel model in new[] { HydraulicRheologyModel.Newtonian, HydraulicRheologyModel.PowerLaw })
                    Assert.That(() => HydraulicSubModelFactory.Create(Configuration(HydraulicMudAtRest.SticksAndGels, model)), Throws.InvalidOperationException.With.Message.Contains("yield stress"), $"{model}");
                Assert.That(() => HydraulicSubModelFactory.Create(Configuration(HydraulicMudAtRest.SticksAndGels, readings: false)), Throws.InvalidOperationException.With.Message.Contains("GelPropertiesTable"));
            });
        }
    }
}
