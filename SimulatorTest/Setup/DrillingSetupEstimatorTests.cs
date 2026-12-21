using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Setup;
using NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics;
using Configuration = NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.Configuration;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Setup
{
    /// <summary>
    /// The estimate of initial values, surface pressures and set points of a drilling run
    /// (<see cref="DrillingSetupEstimator"/>), in the fixture well of the hydraulic tests: 8½-in. hole, bit at 4000 m.
    /// </summary>
    [TestFixture]
    public class DrillingSetupEstimatorTests
    {
        private const double LitrePerMinute = 1e-3 / 60.0;

        [Test]
        public void TheRulesOfThumbFollowTheBitSize()
        {
            double Inches(double value) => value * 0.0254;
            Assert.Multiple(() =>
            {
                Assert.That(DrillingPractice.FlowRate(Inches(8.5)) / LitrePerMinute, Is.EqualTo(2000.0).Within(1e-9));
                Assert.That(DrillingPractice.SurfaceRotarySpeed(Inches(8.5)) * 60.0 / (2.0 * Math.PI), Is.EqualTo(120.0).Within(1e-9));
                Assert.That(DrillingPractice.RateOfPenetration(Inches(8.5)) * 3600.0, Is.EqualTo(20.0).Within(1e-9));
                // Halfway between 8½ and 12¼ in.: halfway between the rates
                Assert.That(DrillingPractice.FlowRate(Inches(10.375)) / LitrePerMinute, Is.EqualTo(2750.0).Within(1e-9));
                // Outside the table: the nearest size
                Assert.That(DrillingPractice.FlowRate(Inches(2.0)), Is.EqualTo(DrillingPractice.FlowRate(Inches(3.75))));
                Assert.That(DrillingPractice.FlowRate(Inches(36.0)), Is.EqualTo(DrillingPractice.FlowRate(Inches(26.0))));
                // The rate grows with the bit
                Assert.That(DrillingPractice.FlowRate(Inches(12.25)), Is.GreaterThan(DrillingPractice.FlowRate(Inches(8.5))));
                Assert.Throws<ArgumentOutOfRangeException>(() => DrillingPractice.FlowRate(0.0));
            });
        }

        [Test]
        public void TheStringLengthCountsEverySectionAsOftenAsItIsRepeated()
        {
            // Bit, stabiliser, MWD, 9 collars, jar, 15 joints of heavy-weight pipe, 450 joints of drill pipe
            double expected = 0.35 + 1.8 + 9.5 + 9 * 9.45 + 9.8 + 15 * (0.5 + 8.3 + 0.5) + 450 * (0.3 + 8.9 + 0.3);
            var drillString = HydraulicFixtures.DrillString();
            Assert.That(DrillingSetupEstimator.DrillStringLength(drillString), Is.EqualTo(expected).Within(1e-9));
            // A section with Count = 0 is not in the string
            drillString.DrillStringSectionList.Last().Count = 0;
            Assert.That(DrillingSetupEstimator.DrillStringLength(drillString), Is.EqualTo(expected - 450 * 9.5).Within(1e-9));
        }

        [Test]
        public void TheSurfacePressuresAreThoseTheHydraulicModelStartsFrom()
        {
            // A run in mode Uncoupled builds the same hydraulic model: its pressures at t = 0 are the estimate
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled, flowRate: 0.03);
            configuration.SurfaceBackPressure = 5e5;
            SurfacePressureEstimate estimate = DrillingSetupEstimator.EstimateSurfacePressures(configuration);
            var solver = new Solver(new SimulationParameters(configuration), in configuration);
            HydraulicModel hydraulics = solver.Hydraulics!;
            TestContext.Out.WriteLine($"SPP {estimate.StandpipeGaugePressure / 1e5:F2} bar g, top of string {estimate.TopOfStringPressure / 1e5:F2} bar, BHP {estimate.BottomholePressure / 1e5:F2} bar, ECD {estimate.EquivalentCirculatingDensity:F1} kg/m³, v_a,min {estimate.SmallestAnnularVelocity:F2} m/s");
            Assert.Multiple(() =>
            {
                Assert.That(estimate.TopOfStringPressure, Is.EqualTo(hydraulics.TopOfStringPressure).Within(1e-9).Percent);
                Assert.That(estimate.StandpipePressure, Is.EqualTo(hydraulics.StandpipePressure).Within(1e-9).Percent);
                Assert.That(estimate.BottomholePressure, Is.EqualTo(hydraulics.BottomholePressure).Within(1e-9).Percent);
                Assert.That(estimate.WellheadPressure, Is.EqualTo(hydraulics.WellheadPressure));
                // Circulating: friction and the bit put the standpipe well above the outlet pressure
                Assert.That(estimate.StandpipeGaugePressure, Is.GreaterThan(50e5));
                Assert.That(estimate.EquivalentCirculatingDensity, Is.GreaterThan(1700.0));
                // 0.03 m³/s around 5-in. pipe in 12.4-in. casing, the widest annulus: about 0.46 m/s
                Assert.That(estimate.SmallestAnnularVelocity, Is.EqualTo(0.03 / (0.25 * Math.PI * (0.3153 * 0.3153 - 0.127 * 0.127))).Within(0.5).Percent);
            });
        }

        [Test]
        public void TheEstimateLeavesTheConfigurationAsItWas()
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.OneWay, flowRate: 0.025);
            configuration.WellheadPressure = 0.0;
            DrillingSetupEstimator.EstimateSurfacePressures(configuration);
            DrillingSetupEstimator.Estimate(configuration, new DrillingSetupOptions { HoleDepth = HydraulicFixtures.HoleDepth });
            Assert.Multiple(() =>
            {
                Assert.That(configuration.HydraulicCouplingMode, Is.EqualTo(HydraulicCouplingMode.OneWay));
                Assert.That(configuration.FlowRate, Is.EqualTo(0.025));
                Assert.That(configuration.WellheadPressure, Is.EqualTo(0.0));
                Assert.That(configuration.BitDepth, Is.EqualTo(HydraulicFixtures.BitDepth));
                Assert.That(configuration.TopOfStringPosition, Is.EqualTo(25.0));
            });
        }

        [Test]
        public void TheBitHangsOffBottomAndTheTopDriveCanTravelTheWholeSchedule()
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.OneWay);
            var options = new DrillingSetupOptions { HoleDepth = HydraulicFixtures.HoleDepth, MaximumStandpipePressure = 1e9 };   // the 4-km well needs about 280 bar at 2000 L/min
            DrillingSetup setup = DrillingSetupEstimator.Estimate(configuration, options);
            double rop = DrillingPractice.RateOfPenetration(0.2159);
            foreach (string note in setup.Notes)
                TestContext.Out.WriteLine(note);
            Assert.Multiple(() =>
            {
                Assert.That(setup.HoleDepth, Is.EqualTo(HydraulicFixtures.HoleDepth));
                Assert.That(setup.BitDepth, Is.EqualTo(HydraulicFixtures.HoleDepth - options.OffBottomDistance));
                Assert.That(setup.TopOfStringPosition, Is.EqualTo(options.MinimumTopOfStringPosition));
                Assert.That(setup.FlowRate, Is.EqualTo(DrillingPractice.FlowRate(0.2159)));
                Assert.That(setup.SurfaceRotarySpeed, Is.EqualTo(DrillingPractice.SurfaceRotarySpeed(0.2159)));
                Assert.That(setup.RateOfPenetration, Is.EqualTo(rop));
                // Circulate, rotate, tag, drill: the same pump rate throughout, rotation from the second set point on
                Assert.That(setup.SetPoints.Select(s => s.TimeDuration), Is.EqualTo(new[] { 10.0, 10.0, options.OffBottomDistance / options.TagVelocity, 60.0 }));
                Assert.That(setup.SetPoints.Select(s => s.FlowRate), Is.All.EqualTo(setup.FlowRate));
                Assert.That(setup.SetPoints.Select(s => s.SurfaceRPM), Is.EqualTo(new[] { 0.0, setup.SurfaceRotarySpeed, setup.SurfaceRotarySpeed, setup.SurfaceRotarySpeed }));
                Assert.That(setup.SetPoints.Select(s => s.TopOfStringVelocity), Is.EqualTo(new[] { 0.0, 0.0, options.TagVelocity, rop }));
                // The top drive ends the schedule above the height at which a connection starts
                double travel = setup.SetPoints.Sum(s => s.TopOfStringVelocity * s.TimeDuration);
                Assert.That(setup.TopOfStringPosition - travel, Is.GreaterThan(DrillingSetupEstimator.ConnectionHeight));
                // The surface pipe pressure is that at the top of the string in the steady circulation of the first set point
                Assert.That(setup.SurfacePipePressure, Is.EqualTo(setup.Pressures.TopOfStringPressure));
                Assert.That(setup.WellheadPressure, Is.EqualTo(configuration.WellheadPressure));
            });

            // A long drilling set point: the top of the string starts higher, so that the top drive can travel its length
            DrillingSetup longer = DrillingSetupEstimator.Estimate(configuration, new DrillingSetupOptions { HoleDepth = HydraulicFixtures.HoleDepth, DrillingDuration = 3600.0, MaximumStandpipePressure = 1e9 });
            double longTravel = longer.SetPoints.Sum(s => s.TopOfStringVelocity * s.TimeDuration);
            Assert.Multiple(() =>
            {
                Assert.That(longTravel, Is.EqualTo(0.25 + rop * 3600.0).Within(1e-9));
                Assert.That(longer.TopOfStringPosition - longTravel, Is.GreaterThan(DrillingSetupEstimator.ConnectionHeight));
                Assert.That(longer.Notes, Has.Some.Contains("Top-of-string position raised"));
            });
        }

        [Test]
        public void AnEstimatedPumpRateIsLoweredToThePressureLimit()
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.OneWay);
            DrillingSetup free = DrillingSetupEstimator.Estimate(configuration, new DrillingSetupOptions { HoleDepth = HydraulicFixtures.HoleDepth, MaximumStandpipePressure = 1e9 });
            double limit = 0.5 * free.Pressures.StandpipeGaugePressure;
            DrillingSetup limited = DrillingSetupEstimator.Estimate(configuration, new DrillingSetupOptions { HoleDepth = HydraulicFixtures.HoleDepth, MaximumStandpipePressure = limit });
            TestContext.Out.WriteLine($"free: {free.FlowRate / LitrePerMinute:F0} L/min at {free.Pressures.StandpipeGaugePressure / 1e5:F1} bar; limited: {limited.FlowRate / LitrePerMinute:F0} L/min at {limited.Pressures.StandpipeGaugePressure / 1e5:F1} bar (limit {limit / 1e5:F1})");
            Assert.Multiple(() =>
            {
                Assert.That(limited.FlowRate, Is.LessThan(free.FlowRate));
                Assert.That(limited.Pressures.StandpipeGaugePressure, Is.LessThanOrEqualTo(limit));
                // Not lowered much more than needed
                Assert.That(limited.Pressures.StandpipeGaugePressure, Is.GreaterThan(0.9 * limit));
                Assert.That(limited.SetPoints.Select(s => s.FlowRate), Is.All.EqualTo(limited.FlowRate));
                Assert.That(limited.Notes, Has.Some.Contains("Pump rate lowered"));
            });

            // A rate given in the options is kept: the excess only gets a note
            DrillingSetup given = DrillingSetupEstimator.Estimate(configuration, new DrillingSetupOptions { HoleDepth = HydraulicFixtures.HoleDepth, MaximumStandpipePressure = limit, FlowRate = free.FlowRate });
            Assert.Multiple(() =>
            {
                Assert.That(given.FlowRate, Is.EqualTo(free.FlowRate));
                Assert.That(given.Notes, Has.Some.Contains("exceeds the limit"));
            });
        }

        [Test]
        public void AStringThatCannotReachTheBitIsRefused()
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.OneWay);
            double length = DrillingSetupEstimator.DrillStringLength(configuration.DrillString);
            Assert.Multiple(() =>
            {
                Assert.That(() => DrillingSetupEstimator.Estimate(configuration, new DrillingSetupOptions { HoleDepth = length + 100.0 }),
                    Throws.InvalidOperationException.With.Message.Contains("too short"));
                // A hole too shallow for the top of the string and a bit off bottom
                Assert.That(() => DrillingSetupEstimator.Estimate(configuration, new DrillingSetupOptions { HoleDepth = 4.0 }),
                    Throws.InvalidOperationException.With.Message.Contains("too shallow"));
            });
        }
    }
}
