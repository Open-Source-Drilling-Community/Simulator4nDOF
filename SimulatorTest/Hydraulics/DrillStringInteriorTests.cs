using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 2 of the integration plan: the drill-string interior of a real string as one flow line, from the
    /// pump to the bit nozzles, with the polynomial PVT, the geothermal temperature and the trajectory. The bit
    /// discharges into the annulus pressure of the stage 0 hydrostatic reference.
    /// </summary>
    public class DrillStringInteriorTests
    {
        private static readonly double G = Constants.GravitationalAcceleration;

        private static double MassRate(HydraulicSubModels models, double flowRate) =>
            HydraulicConventions.MassRateFromSuctionFlowRate(flowRate, models.LiquidPvt, HydraulicFixtures.SurfaceTemperature);

        /// <summary>Annulus pressure at the bit at rest, from the stage 0 reference marched down from the wellhead.</summary>
        private static double HydrostaticAnnulusPressureAtBit(HydraulicSubModels models)
        {
            var march = new SteadyStateMarch(models.LiquidPvt, models.Thermal);
            FlowPath path = FlowPath.Upward(HydraulicFixtures.VerticalDepthAt(), HydraulicFixtures.BitDepth, 0.0);
            return march.AtRest(path, new[] { 0.0 }, HydraulicConventions.AtmosphericPressure, FlowPathEnd.Outlet).Pressure[0];
        }

        private static (CirculationSystem System, double MassRate) SteadyString(double viscosity, double flowRate, double runTime)
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(viscosity);
            double massRate = MassRate(models, flowRate);
            CirculationSystem system = HydraulicFixtures.StringInterior(models, new MassRateBoundaryCondition(massRate), new PressureBoundaryCondition(HydrostaticAnnulusPressureAtBit(models)));
            system.InitializeSteadyState(massRate, 0.0);
            for (int k = 0; k < (int)Math.Round(runTime / 0.01); k++)
                system.Network.Advance(0.01);
            return (system, massRate);
        }

        /// <summary>Largest |u| over the conduits and the lumped elements [m/s].</summary>
        private static double MaximumSpeed(CirculationSystem system)
        {
            double maximum = system.Network.Branches.Max(branch => branch.Velocity.Max(Math.Abs));
            foreach (PathSegment segment in system.StringPath.Concat(system.AnnulusPath).Where(s => s.Link != null))
                maximum = Math.Max(maximum, Math.Abs(segment.VelocityAt(0.5 * (segment.TopDepth + segment.BottomDepth))));
            return Math.Max(maximum, Math.Abs(system.BitLink.MassRate / (system.BitInletNode.Density * system.BitOrifice.Area)));
        }

        // ----------------------------------------------------------------------------------------------
        // Geometry and topology
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void GeometryComesFromTheRawDrillStringParts()
        {
            DrillStringHydraulicGeometry geometry = HydraulicFixtures.StringGeometry();
            StringComponentSection pipe = geometry.Components[0];
            StringComponentSection stabiliser = geometry.Components[^1];
            double drillPipeSigma = Math.Pow(0.0826 / 0.1086, 2);
            Assert.Multiple(() =>
            {
                Assert.That(geometry.Components.Select(c => c.Type), Is.EqualTo(new[]
                {
                    DrillStringComponentTypes.DrillPipe, DrillStringComponentTypes.HeavyWeightDrillPipe, DrillStringComponentTypes.Jar,
                    DrillStringComponentTypes.DrillCollar, DrillStringComponentTypes.Mwd, DrillStringComponentTypes.Stabilizer
                }), "components from the top, bit excluded");
                Assert.That(geometry.TopDepth, Is.EqualTo(0.0), "the string is cut at the top of the string");
                Assert.That(pipe.Length, Is.EqualTo(4000.0 - (0.35 + 1.8 + 9.5 + 9 * 9.45 + 9.8 + 15 * 9.3)).Within(1e-9), "drill pipe in the hole");
                Assert.That(pipe.InnerDiameter, Is.EqualTo(0.1086), "body inner diameter, not an average");
                Assert.That(pipe.JointInnerDiameter, Is.EqualTo(0.0826));
                Assert.That(pipe.JointOuterDiameter, Is.EqualTo(0.1683));
                Assert.That(pipe.JointsPerLength, Is.EqualTo(1.0 / 9.5).Within(1e-12), "one tool joint per pipe joint");
                Assert.That(pipe.InteriorLossCoefficient, Is.EqualTo((Math.Pow(1 - drillPipeSigma, 2) + 0.5 * (1 - drillPipeSigma)) / (drillPipeSigma * drillPipeSigma) / 9.5).Within(1e-12));
                Assert.That(stabiliser.Length, Is.EqualTo(1.8 + 0.35).Within(1e-12), "the bit length goes to the component above it");
                Assert.That(stabiliser.BottomDepth, Is.EqualTo(HydraulicFixtures.BitDepth));
                Assert.That(geometry.Components.Single(c => c.Type == DrillStringComponentTypes.Mwd).HasPressureLossConstants);
                Assert.That(geometry.BitTotalFlowArea, Is.EqualTo(HydraulicFixtures.BitTotalFlowArea));
                Assert.That(geometry.UsesDefaultBitTotalFlowArea, Is.False);
                Assert.That(geometry.Components.Single(c => c.Type == DrillStringComponentTypes.DrillCollar).JointsPerLength, Is.EqualTo(0.0), "collars without joint parts have no joint loss");
            });
        }

        [Test]
        public void TopFirstAndBitFirstDescriptionsGiveTheSameGeometry()
        {
            DrillString bitFirst = HydraulicFixtures.DrillString();
            var topFirst = new DrillString { DrillStringSectionList = bitFirst.DrillStringSectionList.Reverse().ToList() };
            var a = DrillStringHydraulicGeometry.FromDrillString(bitFirst, HydraulicFixtures.BitDepth, 0.0);
            var b = DrillStringHydraulicGeometry.FromDrillString(topFirst, HydraulicFixtures.BitDepth, 0.0);
            Assert.That(b.Components.Select(c => (c.Type, c.TopDepth, c.BottomDepth)), Is.EqualTo(a.Components.Select(c => (c.Type, c.TopDepth, c.BottomDepth))));
        }

        /// <summary>The fixture string with a 1.2-m crossover section, repeated <paramref name="count"/> times, between the MWD and the collars.</summary>
        private static DrillString WithCrossoverSection(int count)
        {
            DrillString drillString = HydraulicFixtures.DrillString();
            DrillStringComponentPart crossover = HydraulicFixtures.Part("Crossover", 1.2, 0.2, 0.05);
            crossover.PressureLossConstantLowFlowRate = 5e8;
            var sections = drillString.DrillStringSectionList.ToList();
            sections.Insert(3, HydraulicFixtures.Section("Crossover", count, DrillStringComponentTypes.Other, crossover));
            drillString.DrillStringSectionList = sections;
            return drillString;
        }

        [Test]
        public void SectionsRepeatedZeroTimesAreLeftOutOfTheHydraulicString()
        {
            static IEnumerable<(DrillStringComponentTypes, double, double, double, double?)> Describe(DrillStringHydraulicGeometry geometry) =>
                geometry.Components.Select(c => (c.Type, c.TopDepth, c.BottomDepth, c.InnerDiameter, c.LowFlowRateConstant));
            DrillStringHydraulicGeometry without = HydraulicFixtures.StringGeometry();
            DrillStringHydraulicGeometry zero = DrillStringHydraulicGeometry.FromDrillString(WithCrossoverSection(0), HydraulicFixtures.BitDepth, 0.0);
            DrillStringHydraulicGeometry once = DrillStringHydraulicGeometry.FromDrillString(WithCrossoverSection(1), HydraulicFixtures.BitDepth, 0.0);
            Assert.Multiple(() =>
            {
                Assert.That(Describe(zero), Is.EqualTo(Describe(without)), "Count = 0: the section is not in the string");
                Assert.That(once.Components.Count(c => c.Type == DrillStringComponentTypes.Other), Is.EqualTo(1), "Count = 1: the section is in the string");
            });
        }

        [Test]
        public void SectionsRepeatedZeroTimesAreLeftOutOfTheMechanicalString()
        {
            var without = new SimulatorDrillString(HydraulicFixtures.Configuration(Model.HydraulicCouplingMode.Off));
            var configuration = HydraulicFixtures.Configuration(Model.HydraulicCouplingMode.Off);
            configuration.DrillString = WithCrossoverSection(0);
            var zero = new SimulatorDrillString(configuration);
            Assert.Multiple(() =>
            {
                Assert.That(zero.ElementLength, Is.EqualTo(without.ElementLength), "no zero-length element for the section");
                Assert.That(zero.ElementArea, Is.EqualTo(without.ElementArea));
                Assert.That(zero.ElementDensity, Is.EqualTo(without.ElementDensity));
                Assert.That(zero.ElementYoungModuli, Is.EqualTo(without.ElementYoungModuli));
                Assert.That(zero.ElementPolarInertia, Is.EqualTo(without.ElementPolarInertia));
            });
        }

        [Test]
        public void ANegativeSectionCountIsRejected()
        {
            var configuration = HydraulicFixtures.Configuration(Model.HydraulicCouplingMode.Off);
            configuration.DrillString = WithCrossoverSection(-1);
            Assert.Multiple(() =>
            {
                Assert.Throws<ArgumentException>(() => DrillStringHydraulicGeometry.FromDrillString(configuration.DrillString, HydraulicFixtures.BitDepth, 0.0));
                Assert.Throws<ArgumentException>(() => new SimulatorDrillString(configuration));
            });
        }

        [Test]
        public void LongSectionsAreConduitsAndShortOnesAreLumped()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.01);
            CirculationSystem system = HydraulicFixtures.StringInterior(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(HydrostaticAnnulusPressureAtBit(models)));
            system.InitializeAtRest(0.0);
            HydraulicGridSettings grid = HydraulicFixtures.Grid();
            var courant = system.Network.Branches.Select(b => b.SoundSpeed.Max() * grid.TimeStep / b.IntervalLength).ToArray();
            double surface = system.StringSoundSpeed.At(0.0), bit = system.StringSoundSpeed.At(HydraulicFixtures.BitDepth);
            TestContext.Out.WriteLine($"sound speed {surface:F0} m/s at the surface, {bit:F0} m/s at the bit; {system.Network.Branches.Count} conduits, Courant numbers {courant.Min():F3} to {courant.Max():F3}; one sub-step: {system.Network.MaximumStableTimeStep() >= grid.TimeStep}");
            Assert.Multiple(() =>
            {
                // Drill pipe, heavy-weight pipe and collars are conduits; the jar, and the MWD with the stabiliser, are lumped.
                Assert.That(system.Network.Branches.Select(b => b.Name.Split(' ')[1]).Distinct(), Is.EquivalentTo(new[] { "Drill", "Heavy-weight" }), "conduits of drill pipe, heavy-weight pipe and collars");
                Assert.That(system.Network.Branches.Count(b => b.Name.Contains("Drill pipe")), Is.GreaterThan(1), "the drill pipe is split where the sound speed changes");
                Assert.That(system.Network.Links.Count, Is.EqualTo(3), "jar, MWD + stabiliser, bit");
                Assert.That(system.Network.Links.Count(link => link.Element is SeriesElement), Is.EqualTo(1), "consecutive short components in series");
                Assert.That(system.BitInletNode.HoldsOwnPressure, "N1 lies between lumped elements");
                Assert.That(system.Network.Branches.All(branch => branch.IntervalCount >= 2));
                Assert.That(courant.Max(), Is.LessThanOrEqualTo(grid.TargetCourantNumber + 1e-9), "no conduit beyond the target Courant number");
                Assert.That(courant.Min(), Is.GreaterThan(0.85), "and none far below it, where interpolation damps");
                Assert.That(system.Network.MaximumStableTimeStep(), Is.GreaterThanOrEqualTo(grid.TimeStep), "one sub-step per outer step");
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Rest and steady flow
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void RestInADeviatedWellMatchesTheHydrostaticReference()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            double bitPressure = HydrostaticAnnulusPressureAtBit(models);
            CirculationSystem system = HydraulicFixtures.StringInterior(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(bitPressure));
            system.InitializeAtRest(0.0);

            // Stage 0 reference: the string interior at rest, marched up from the bit pressure, at every grid
            // point of the conduits and at the node above the nozzles (the string starts at MD 0, so s = MD).
            var points = new List<(double Depth, Func<double> Pressure)>();
            foreach (PathSegment segment in system.StringPath.Where(s => s.Branch != null))
            {
                ConduitBranch branch = segment.Branch!;
                for (int i = 0; i <= branch.IntervalCount; i++)
                {
                    int index = i;
                    points.Add((segment.TopDepth + branch.Abscissa[i], () => branch.Pressure[index]));
                }
            }
            points.Add((HydraulicFixtures.BitDepth, () => system.BitInletNode.Pressure));
            points = points.OrderBy(p => p.Depth).ToList();
            var march = new SteadyStateMarch(models.LiquidPvt, models.Thermal, 1.0);
            FlowPath path = FlowPath.Downward(HydraulicFixtures.VerticalDepthAt(), 0.0, HydraulicFixtures.BitDepth);
            double[] reference = march.AtRest(path, points.Select(p => p.Depth).ToArray(), bitPressure, FlowPathEnd.Outlet).Pressure;
            double[] initial = points.Select(p => p.Pressure()).ToArray();

            for (int k = 0; k < 2000; k++)
                system.Network.Advance(0.01);
            double speed = MaximumSpeed(system);
            double[] final = points.Select(p => p.Pressure()).ToArray();
            double initialError = initial.Select((p, i) => Math.Abs(p - reference[i])).Max();
            double drift = final.Select((p, i) => Math.Abs(p - initial[i])).Max();
            TestContext.Out.WriteLine($"max deviation from the stage 0 reference {initialError:G3} Pa ({initialError / bitPressure:G3} of the bit pressure); after 20 s max |u| = {speed:G3} m/s, max |Δp| = {drift:G3} Pa");
            Assert.Multiple(() =>
            {
                Assert.That(initialError, Is.LessThan(1e-6 * bitPressure), "initial state against the reference, to the integration tolerance");
                Assert.That(speed, Is.LessThan(1e-5), "|u| stays below 1e-5 m/s");
                Assert.That(drift, Is.LessThan(10.0), "the rest state does not drift");
            });
        }

        [TestCase(0.6, 0.008, TestName = "SteadySppEqualsTheSteadyStateMarch(laminar)")]
        [TestCase(0.003, 0.030, TestName = "SteadySppEqualsTheSteadyStateMarch(turbulent)")]
        public void SteadySppEqualsTheSteadyStateMarch(double viscosity, double flowRate)
        {
            // The march around the loop is the initial state; the transient scheme keeps it within its
            // first-order discretisation error.
            HydraulicSubModels models = HydraulicFixtures.SubModels(viscosity);
            double massRate = MassRate(models, flowRate);
            double bitPressure = HydrostaticAnnulusPressureAtBit(models);
            CirculationSystem system = HydraulicFixtures.StringInterior(models, new MassRateBoundaryCondition(massRate), new PressureBoundaryCondition(bitPressure));
            system.InitializeAtRest(0.0);
            double atRest = system.PumpNode.Pressure;
            system.InitializeSteadyState(massRate, 0.0);
            double marched = system.PumpNode.Pressure;
            for (int k = 0; k < 3000; k++)
                system.Network.Advance(0.01);
            double transient = system.PumpNode.Pressure;
            double dynamic = marched - atRest;
            double re = models.LiquidPvt.Density(1e5, 300) * flowRate / (0.25 * Math.PI * 0.1086 * 0.1086) * 0.1086 / viscosity;
            TestContext.Out.WriteLine($"Re in the drill pipe ≈ {re:G3}: SPP from the march {marched / 1e5:F3} bar, transient after 30 s {transient / 1e5:F3} bar; dynamic part {dynamic / 1e5:F3} bar, difference {(transient - marched) / dynamic:G3} of it");
            Assert.Multiple(() =>
            {
                Assert.That(dynamic, Is.GreaterThan(1e5), "friction and bit pressure drop are significant");
                Assert.That(Math.Abs(transient - marched), Is.LessThan(0.005 * dynamic), "within 0.5 % of the frictional SPP");
                Assert.That(system.BitLink.MassRate, Is.EqualTo(massRate).Within(1e-4 * massRate), "steady bit flow");
            });
        }

        [TestCase(0.010)]
        [TestCase(0.020)]
        [TestCase(0.035)]
        public void TransientSppConvergesToTheSteadyStateMarchAfterAPumpStart(double flowRate)
        {
            // Exit criterion of stage 2: from rest, ramped pump start, the transient SPP converges to the march.
            // Up to two minutes of filling: a step of 0.02 s, the grid scaling with it.
            const double viscosity = 0.02, step = 0.02;
            HydraulicSubModels models = HydraulicFixtures.SubModels(viscosity);
            double massRate = MassRate(models, flowRate);
            double bitPressure = HydrostaticAnnulusPressureAtBit(models);
            CirculationSystem reference = HydraulicFixtures.StringInterior(models, new MassRateBoundaryCondition(massRate), new PressureBoundaryCondition(bitPressure), step);
            reference.InitializeSteadyState(massRate, 0.0);
            double marched = reference.PumpNode.Pressure;
            reference.InitializeAtRest(0.0);
            double atRest = reference.PumpNode.Pressure;

            // The string fills like a capacitance V/c² behind the flow resistance, so the approach to steady state
            // is exponential with a time constant that grows with the rate (about 20 s at 2100 L/min). Run until
            // the bit delivers the pumped rate.
            CirculationSystem system = HydraulicFixtures.StringInterior(models, MassRateBoundaryCondition.Ramp(massRate, 5.0), new PressureBoundaryCondition(bitPressure), step);
            system.InitializeAtRest(0.0);
            while (system.Network.Time < 300.0 && (system.Network.Time < 10.0 || Math.Abs(system.BitLink.MassRate - massRate) > 1e-4 * massRate))
                system.Network.Advance(step);
            double transient = system.PumpNode.Pressure;
            TestContext.Out.WriteLine($"Q = {flowRate * 60000:F0} L/min: march {marched / 1e5:F3} bar, transient {transient / 1e5:F3} bar after {system.Network.Time:F1} s ({(transient - marched) / (marched - atRest):G3} of the frictional SPP)");
            Assert.Multiple(() =>
            {
                Assert.That(system.Network.Time, Is.LessThan(300.0), "the bit flow reaches the pumped rate");
                Assert.That(Math.Abs(transient - marched), Is.LessThan(0.005 * (marched - atRest)));
            });
        }

        [Test]
        public void SteadyFlowAlongTheGeothermalGradientKeepsTheMassRate()
        {
            var (system, massRate) = SteadyString(0.01, 0.025, 30.0);
            double deviation = 0.0;
            foreach (ConduitBranch branch in system.Network.Branches)
            {
                for (int i = 0; i <= branch.IntervalCount; i++)
                    deviation = Math.Max(deviation, Math.Abs(branch.Density[i] * branch.Area * branch.Velocity[i] - massRate) / massRate);
            }
            foreach (HydraulicLink link in system.Network.Links)
                deviation = Math.Max(deviation, Math.Abs(link.MassRate - massRate) / massRate);
            // The drill pipe is split into several conduits; compare its top and its bottom
            ConduitBranch top = system.Network.Branches.First(b => b.Name.Contains("Drill pipe"));
            ConduitBranch bottom = system.Network.Branches.Last(b => b.Name.Contains("Drill pipe"));
            double velocityChange = bottom.Velocity[bottom.IntervalCount] / top.Velocity[0] - 1.0;
            TestContext.Out.WriteLine($"drill pipe: u_top = {top.Velocity[0]:F5} m/s, u_bottom = {bottom.Velocity[bottom.IntervalCount]:F5} m/s ({velocityChange:P2}); T from {top.Temperature[0]:F1} to {bottom.Temperature[bottom.IntervalCount]:F1} K; max relative mass-rate deviation {deviation:G3}");
            Assert.Multiple(() =>
            {
                Assert.That(Math.Abs(velocityChange), Is.GreaterThan(0.002), "the velocity follows the density");
                Assert.That(deviation, Is.LessThan(1e-4), "the mass rate does not, to the first-order error of the scheme");
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Pump start and stop
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void PumpStartReachesTheBitAfterTheTravelTimeAndCompressesTheString()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            double massRate = MassRate(models, 0.02);
            double bitPressure = HydrostaticAnnulusPressureAtBit(models);
            CirculationSystem system = HydraulicFixtures.StringInterior(models, MassRateBoundaryCondition.Ramp(massRate, 0.0), new PressureBoundaryCondition(bitPressure));
            system.InitializeAtRest(0.0);
            double initialMass = system.Network.Mass;
            double initialSpp = system.PumpNode.Pressure;

            // Travel time of the front through the fluid at rest, ∫ds/c over the conduits (the lumped elements are
            // short); and the surge ρ·c·u at the pump, with the sound speed there.
            double travelTime = system.Network.Branches.Sum(branch => Enumerable.Range(0, branch.IntervalCount)
                .Sum(j => (branch.Abscissa[j + 1] - branch.Abscissa[j]) * 0.5 * (1.0 / branch.SoundSpeed[j] + 1.0 / branch.SoundSpeed[j + 1])));
            ConduitBranch pipe = system.Network.Branches[0];
            double surge = pipe.SoundSpeed[0] * massRate / pipe.Area;
            double arrival = double.NaN;
            double firstStepRise = double.NaN;
            while (system.Network.Time < 30.0)
            {
                system.Network.Advance(0.01);
                if (double.IsNaN(firstStepRise))
                    firstStepRise = system.PumpNode.Pressure - initialSpp;
                if (double.IsNaN(arrival) && system.BitLink.MassRate > 0.05 * massRate)
                    arrival = system.Network.Time;
            }
            double pumped = system.PumpNode.CumulativeExternalMass;
            double delivered = system.BitLink.CumulativeMass;
            double residual = system.Network.Mass - initialMass - (pumped - delivered);
            TestContext.Out.WriteLine($"SPP rise in the first step {firstStepRise / 1e5:F2} bar (ρ·c·u = {surge / 1e5:F2} bar); bit flow arrives after {arrival:F3} s (Σ L/c = {travelTime:F3} s); pumped {pumped:F2} kg, through the bit {delivered:F2} kg, compressed {system.Network.Mass - initialMass:F3} kg, residual {residual:G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(firstStepRise, Is.EqualTo(surge).Within(0.05 * surge), "the SPP responds at once, by ρ·c·u");
                Assert.That(arrival, Is.InRange(0.97 * travelTime, 1.1 * travelTime), "the bit flow starts after L/c");
                Assert.That(pumped - delivered, Is.GreaterThan(0.0), "the string holds the compressed fluid");
                Assert.That(Math.Abs(residual), Is.LessThan(Math.Min(1.7, 1e-5 * initialMass)), "pumped minus delivered equals the compression of the string, within 1 L and 10⁻⁵ of the inventory");
            });
        }

        [TestCase(0.0, TestName = "PumpStopStaysWithinTheJoukowskyBound(instant)")]
        [TestCase(2.0, TestName = "PumpStopStaysWithinTheJoukowskyBound(2 s ramp)")]
        public void PumpStopStaysWithinTheJoukowskyBound(double rampDuration)
        {
            // A back pressure of 100 bar keeps the string full: column separation is another test.
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.01);
            const double flowRate = 0.025;
            double massRate = MassRate(models, flowRate);
            double bitPressure = HydrostaticAnnulusPressureAtBit(models) + 1e7;
            CirculationSystem system = HydraulicFixtures.StringInterior(models, MassRateBoundaryCondition.Closure(massRate, 0.0, rampDuration), new PressureBoundaryCondition(bitPressure));
            CirculationSystem rest = HydraulicFixtures.StringInterior(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(bitPressure));
            rest.InitializeAtRest(0.0);
            system.InitializeSteadyState(massRate, 0.0);

            // Between the flowing and the final static state the pressure changes by the whole frictional
            // pressure, slowly. The surge is the overshoot beyond that envelope, bounded by ρ·c·Δu.
            var initial = system.Network.Branches.Select(branch => branch.Pressure.ToArray()).ToArray();
            var final = rest.Network.Branches.Select(branch => branch.Pressure.ToArray()).ToArray();
            double bound = system.Network.Branches.Max(branch => Enumerable.Range(0, branch.IntervalCount + 1).Max(i => branch.Density[i] * branch.SoundSpeed[i] * Math.Abs(branch.Velocity[i])));
            double worst = 0.0;
            while (system.Network.Time < 20.0)
            {
                system.Network.Advance(0.01);
                for (int b = 0; b < initial.Length; b++)
                {
                    ConduitBranch branch = system.Network.Branches[b];
                    for (int i = 0; i <= branch.IntervalCount; i++)
                    {
                        double high = Math.Max(initial[b][i], final[b][i]), low = Math.Min(initial[b][i], final[b][i]);
                        worst = Math.Max(worst, Math.Max(branch.Pressure[i] - high, low - branch.Pressure[i]));
                    }
                }
            }
            TestContext.Out.WriteLine($"stop over {rampDuration} s: largest overshoot beyond the flowing and static states {worst / 1e5:F2} bar, Joukowsky bound ρ·c·u_max = {bound / 1e5:F2} bar");
            Assert.That(worst, Is.LessThanOrEqualTo(bound));
        }

        // ----------------------------------------------------------------------------------------------
        // Lumped elements
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void LumpedElementsReproduceTheirOwnPressureLossLaws()
        {
            var (system, massRate) = SteadyString(0.01, 0.025, 20.0);
            double density = 0.5 * (system.BitInletNode.Density + system.BitOutletNode.Density);
            double flowRate = massRate / density;
            double area = HydraulicFixtures.BitTotalFlowArea;
            double nozzle = density * flowRate * flowRate / (2.0 * 0.95 * 0.95 * area * area);
            double bitDrop = system.BitInletNode.Pressure - system.BitOutletNode.Pressure;

            HydraulicLink tools = system.Network.Links.Single(link => link.Element is SeriesElement);
            var series = (SeriesElement)tools.Element;
            var tool = (ToolPressureLoss)series.Elements.Single(element => element is ToolPressureLoss);
            double toolDensity = 0.5 * (tools.Node1.Density + tools.Node2.Density);
            double head = toolDensity * G * tools.VerticalDepthChange;
            double measured = tools.Node1.Pressure + head - tools.Node2.Pressure;
            var context = new LumpedElementContext { Pressure1 = tools.Node1.Pressure, Pressure2 = tools.Node2.Pressure, Density = toolDensity, Temperature = tools.Node1.Temperature };
            double law = series.PressureLoss(massRate, context).PressureLoss;
            double mwdOnly = tool.PressureLoss(massRate, context).PressureLoss;
            double toolFlowRate = massRate / toolDensity;
            TestContext.Out.WriteLine($"bit: {bitDrop / 1e5:F3} bar, ρQ²/(2C_d²A²) = {nozzle / 1e5:F3} bar; MWD and stabiliser: {measured / 1e5:F4} bar, law {law / 1e5:F4} bar, of which MWD C·Q² = {mwdOnly / 1e5:F4} bar");
            Assert.Multiple(() =>
            {
                Assert.That(bitDrop, Is.EqualTo(nozzle).Within(1e-4 * nozzle), "orifice law, eq. (96)");
                Assert.That(measured, Is.EqualTo(law).Within(1e-4 * law), "series of the MWD law and the stabiliser friction");
                Assert.That(mwdOnly, Is.EqualTo(1.20e9 * toolFlowRate * toolFlowRate - (1.20e9 - 1.35e9) * 0.02 * 0.02).Within(1e-4 * mwdOnly), "MWD: C_low·Q_t² + C_high·(Q² − Q_t²)");
            });
        }

        [Test]
        public void OrificeLawAndItsInverseAgree()
        {
            var orifice = new Orifice(HydraulicFixtures.BitTotalFlowArea);
            var context = new LumpedElementContext { Pressure1 = 3e7, Pressure2 = 2.5e7, Density = 1500.0, Temperature = 350.0 };
            LumpedElementFlow flow = orifice.Evaluate(context);
            double textbook = 0.95 * HydraulicFixtures.BitTotalFlowArea * Math.Sqrt(2.0 * 1500.0 * 5e6);
            ResistanceLoss back = orifice.PressureLoss(flow.MassRate, context);
            Assert.Multiple(() =>
            {
                Assert.That(flow.MassRate, Is.EqualTo(textbook).Within(1e-6 * textbook), "C_d·A·√(2ρΔp) at nozzle velocities");
                Assert.That(back.PressureLoss, Is.EqualTo(5e6).Within(1e-6), "R(ṁ(Δp)) = Δp");
                Assert.That(flow.MassRateDerivativePressure1, Is.EqualTo(1.0 / back.Derivative).Within(1e-12 / back.Derivative));
            });
        }

        [Test]
        public void ToolLossIsContinuousAtTheThresholdFlowRate()
        {
            var tool = new ToolPressureLoss(1.35e9, 1.2e9, 0.02);
            var context = new LumpedElementContext { Pressure1 = 2e7, Pressure2 = 2e7, Density = 1500.0, Temperature = 330.0 };
            double below = tool.PressureLoss(1500.0 * 0.02 * (1 - 1e-9), context).PressureLoss;
            double above = tool.PressureLoss(1500.0 * 0.02 * (1 + 1e-9), context).PressureLoss;
            Assert.Multiple(() =>
            {
                Assert.That(above, Is.EqualTo(below).Within(1e-6 * below));
                Assert.That(tool.PressureLoss(1500.0 * 0.01, context).PressureLoss, Is.EqualTo(1.35e9 * 1e-4).Within(1e-3 * 1.35e5), "C_low·Q² below the threshold");
                Assert.That(tool.PressureLoss(-1500.0 * 0.01, context).PressureLoss, Is.EqualTo(-1.35e9 * 1e-4).Within(1e-3 * 1.35e5), "odd in the flow");
            });
        }

        [Test]
        public void ToolLossKeepsAPositiveSlopeWhateverTheThreshold()
        {
            const double density = 1500.0;
            var context = new LumpedElementContext { Pressure1 = 2e7, Pressure2 = 2e7, Density = density, Temperature = 330.0 };
            // The smallest slope dR/dṁ that the regularisation allows: min(C_low, C_high)·Q_ε/ρ
            double minimumSlope = 1.2e9 * ToolPressureLoss.DefaultRegularizationFlowRate / density;
            Assert.Multiple(() =>
            {
                foreach (double threshold in new[] { 0.0, 1e-6, 0.02 })
                {
                    var tool = new ToolPressureLoss(1.35e9, 1.2e9, threshold);
                    foreach (double flowRate in new[] { 1e-7, 1e-5, 1e-3, 0.03 })
                        Assert.That(tool.PressureLoss(density * flowRate, context).Derivative, Is.GreaterThanOrEqualTo(minimumSlope * (1.0 - 1e-12)), $"slope at Q = {flowRate} m³/s, Q_t = {threshold} m³/s");
                    // A loss of 1 Pa, in the nearly linear part of the law, is inverted to the mass rate that gives it
                    LumpedElementFlow flow = tool.Evaluate(new LumpedElementContext { Pressure1 = 2e7 + 1.0, Pressure2 = 2e7, Density = density, Temperature = 330.0 });
                    Assert.That(tool.PressureLoss(flow.MassRate, context).PressureLoss, Is.EqualTo(1.0).Within(1e-6), $"R(ṁ(Δp)) = Δp for Q_t = {threshold} m³/s");
                }
            });
        }

        [Test]
        public void ToolLossNeedsAPositiveConstantAboveItsThreshold()
        {
            Assert.Multiple(() =>
            {
                Assert.Throws<ArgumentOutOfRangeException>(() => new ToolPressureLoss(1.35e9, 0.0, 0.02), "a law flat above the threshold has no inverse");
                Assert.DoesNotThrow(() => new ToolPressureLoss(1.35e9, null, 0.02), "a missing C_high means C_low above the threshold too");
            });
        }

        [Test]
        public void ConduitFrictionElementIsTheFrictionOfItsCrossSection()
        {
            const double length = 9.5, diameter = 0.0714, mu = 0.5, density = 1500.0, velocity = 1.0;
            var element = new ConduitFrictionElement(FlowGeometry.Pipe, diameter, 0.0, length, 4.6e-5, new NewtonianWallFriction(), new ConstantRheologyProvider(new NewtonianRheology(mu)));
            double massRate = density * 0.25 * Math.PI * diameter * diameter * velocity;
            var context = new LumpedElementContext { Pressure1 = 2e7, Pressure2 = 2e7, Density = density, Temperature = 330.0 };
            Assert.That(element.PressureLoss(massRate, context).PressureLoss, Is.EqualTo(32.0 * mu * velocity * length / (diameter * diameter)).Within(1e-9), "Hagen–Poiseuille, Re = 214");
        }

        [Test]
        public void RestrictionLossCoefficientIsContractionPlusExpansion()
        {
            Assert.Multiple(() =>
            {
                Assert.That(DrillStringHydraulicGeometry.RestrictionLossCoefficient(1.0), Is.EqualTo(0.0));
                Assert.That(DrillStringHydraulicGeometry.RestrictionLossCoefficient(1.3), Is.EqualTo(0.0), "a wider joint adds no loss");
                Assert.That(DrillStringHydraulicGeometry.RestrictionLossCoefficient(0.5), Is.EqualTo((0.25 + 0.25) / 0.25).Within(1e-12));
            });
        }
    }
}
