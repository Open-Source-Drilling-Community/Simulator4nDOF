using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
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
    /// Stage 3 of the integration plan: the first network, the U-tube. String interior, bit nozzles, annulus to
    /// the wellhead and open hole below the bit, with a Newtonian fluid, the polynomial PVT and the geothermal
    /// temperature of the realistic well.
    /// </summary>
    public class UTubeTests
    {
        private const double Atmospheric = HydraulicConventions.AtmosphericPressure;

        /// <summary>Time step of the tests that follow slow physics for minutes: the grid scales with it.</summary>
        private const double SlowStep = 0.02;

        private static double MassRate(HydraulicSubModels models, double flowRate) =>
            HydraulicConventions.MassRateFromSuctionFlowRate(flowRate, models.LiquidPvt, HydraulicFixtures.SurfaceTemperature);

        private static double MaximumSpeed(CirculationSystem system)
        {
            double maximum = system.Network.Branches.Max(branch => branch.Velocity.Max(Math.Abs));
            foreach (PathSegment segment in system.StringPath.Concat(system.AnnulusPath).Where(s => s.Link != null))
                maximum = Math.Max(maximum, Math.Abs(segment.VelocityAt(0.5 * (segment.TopDepth + segment.BottomDepth))));
            return maximum;
        }

        [Test]
        public void TopologyIsTheUTubeOfThePlan()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            CirculationSystem system = HydraulicFixtures.UTube(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(Atmospheric));
            Assert.Multiple(() =>
            {
                Assert.That(system.BitOutletNode.Ends.Select(e => e.Branch.Name).Count(name => name.StartsWith("annulus")), Is.LessThanOrEqualTo(1), "N2 joins the annulus");
                Assert.That(system.OpenHole, Is.Not.Null, "100 m of open hole is a conduit");
                Assert.That(system.HoleBottomNode!.BoundaryCondition, Is.TypeOf<ClosedEndBoundaryCondition>());
                Assert.That(system.OutletNode.BoundaryCondition, Is.TypeOf<PressureBoundaryCondition>());
                Assert.That(system.OutletDepth, Is.EqualTo(0.0));
                Assert.That(system.AnnulusPath.Count(s => s.Branch != null && s.Branch.Geometry.CrossSection == FlowGeometry.Annulus), Is.GreaterThan(2), "cased and open-hole annulus around the drill pipe, heavy-weight pipe and collars");
                Assert.That(system.AnnulusNodes.Any(node => Math.Abs(node.VerticalDepth - HydraulicFixtures.VerticalDepthAt()(2500.0)) < 1e-6), "a node at the 9⅝-in. shoe");
                Assert.That(system.Network.Clusters.Count, Is.GreaterThan(0));
            });
        }

        [Test]
        public void StaticUTubeHasEqualPressuresAcrossTheBitAndNoFlow()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            CirculationSystem system = HydraulicFixtures.UTube(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(Atmospheric));
            system.InitializeAtRest(0.0);
            var march = new SteadyStateMarch(models.LiquidPvt, models.Thermal, 1.0);
            double reference = march.AtRest(FlowPath.Upward(HydraulicFixtures.VerticalDepthAt(), HydraulicFixtures.BitDepth, 0.0), new[] { 0.0 }, Atmospheric, FlowPathEnd.Outlet).Pressure[0];
            double initialBhp = system.BitOutletNode.Pressure;
            for (int k = 0; k < 2000; k++)
                system.Network.Advance(0.01);
            double speed = MaximumSpeed(system);
            double across = system.BitInletNode.Pressure - system.BitOutletNode.Pressure;
            TestContext.Out.WriteLine($"BHP {system.BitOutletNode.Pressure / 1e5:F4} bar (reference {reference / 1e5:F4} bar), p₁ − p₂ = {across:G3} Pa, max |u| = {speed:G3} m/s after 20 s, SPP {system.PumpNode.Pressure / 1e5:F4} bar");
            Assert.Multiple(() =>
            {
                Assert.That(initialBhp, Is.EqualTo(reference).Within(1e-6 * reference), "BHP is the stage 0 reference");
                Assert.That(Math.Abs(across), Is.LessThan(1.0), "equal pressures on both sides of the bit");
                Assert.That(speed, Is.LessThan(1e-5), "no flow");
                Assert.That(system.PumpNode.Pressure, Is.EqualTo(Atmospheric).Within(10.0), "one fluid: the string balances the annulus");
            });
        }

        [Test]
        public void SteadyCirculationMatchesTheMarchAndGivesTheEcd()
        {
            const double flowRate = 0.03;
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.01);
            double massRate = MassRate(models, flowRate);
            CirculationSystem system = HydraulicFixtures.UTube(models, new MassRateBoundaryCondition(massRate), new PressureBoundaryCondition(Atmospheric));
            system.InitializeAtRest(0.0);
            double staticBhp = system.BitOutletNode.Pressure, staticSpp = system.PumpNode.Pressure;
            system.InitializeSteadyState(massRate, 0.0);
            double marchedBhp = system.BitOutletNode.Pressure, marchedSpp = system.PumpNode.Pressure;
            for (int k = 0; k < 3000; k++)
                system.Network.Advance(0.01);
            double bhp = system.BitOutletNode.Pressure, spp = system.PumpNode.Pressure;
            double tvd = HydraulicFixtures.VerticalDepthAt()(HydraulicFixtures.BitDepth);
            double ecd = HydraulicConventions.EquivalentCirculatingDensity(bhp, tvd);
            double staticEcd = HydraulicConventions.EquivalentCirculatingDensity(staticBhp, tvd);
            double outflow = -system.OutletNode.ExternalMassRate;
            TestContext.Out.WriteLine($"SPP {spp / 1e5:F3} bar (march {marchedSpp / 1e5:F3}), BHP {bhp / 1e5:F3} bar (march {marchedBhp / 1e5:F3}, static {staticBhp / 1e5:F3}); ECD {ecd:F2} kg/m³ against {staticEcd:F2} kg/m³ at rest; outflow {outflow:F3} kg/s for {massRate:F3} kg/s in");
            Assert.Multiple(() =>
            {
                Assert.That(Math.Abs(spp - marchedSpp), Is.LessThan(0.005 * (marchedSpp - staticSpp)), "SPP equals the march within 0.5 % of its frictional part");
                Assert.That(Math.Abs(bhp - marchedBhp), Is.LessThan(0.005 * (marchedBhp - staticBhp)), "BHP equals the march within 0.5 % of the annular friction");
                Assert.That(marchedBhp - staticBhp, Is.GreaterThan(1e5), "annular friction raises the BHP");
                Assert.That(ecd, Is.EqualTo((bhp - Atmospheric) / (Constants.GravitationalAcceleration * tvd)).Within(1e-9));
                Assert.That(ecd, Is.GreaterThan(staticEcd), "the ECD exceeds the static mud weight");
                Assert.That(outflow, Is.EqualTo(massRate).Within(1e-4 * massRate), "steady: outflow equals inflow");
            });
        }

        [Test]
        public void PumpStartAndStopCloseThePitBalance()
        {
            // A 50-bar back pressure keeps the string full when the pump stops; column separation is another test.
            const double flowRate = 0.025, backPressure = 50e5;
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            double massRate = MassRate(models, flowRate);
            var pump = new MassRateBoundaryCondition(t => t < 60.0 ? massRate * Math.Min(1.0, t / 5.0) : massRate * Math.Max(0.0, 1.0 - (t - 60.0) / 5.0));
            CirculationSystem system = HydraulicFixtures.UTube(models, pump, new PressureBoundaryCondition(Atmospheric + backPressure), timeStep: SlowStep);
            system.InitializeAtRest(0.0);
            double initialMass = system.Network.Mass;
            double lag = double.NaN, compressedAtStop = double.NaN, outflowAtStop = double.NaN;
            while (system.Network.Time < 120.0)
            {
                system.Network.Advance(SlowStep);
                double outflow = -system.OutletNode.ExternalMassRate;
                if (double.IsNaN(lag) && outflow > 0.5 * massRate)
                    lag = system.Network.Time - 2.5;   // the inflow reached half its value at 2.5 s
                if (double.IsNaN(compressedAtStop) && system.Network.Time >= 60.0)
                {
                    compressedAtStop = system.Network.Mass - initialMass;
                    outflowAtStop = outflow;
                }
            }
            double pumped = system.PumpNode.CumulativeExternalMass;
            double returned = -system.OutletNode.CumulativeExternalMass;
            double pit = (returned - pumped) / models.LiquidPvt.Density(Atmospheric, HydraulicFixtures.SurfaceTemperature);
            double residual = system.Network.Mass - initialMass - (pumped - returned);
            TestContext.Out.WriteLine($"outflow reaches half the inflow {lag:F2} s after it; at the stop the well holds {compressedAtStop:F1} kg more (outflow {outflowAtStop:F2} kg/s); after 120 s: pumped {pumped:F1} kg, returned {returned:F1} kg, pit change {pit * 1000:F2} L, residual {residual:G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(lag, Is.GreaterThan(0.0), "outflow lags inflow");
                Assert.That(compressedAtStop, Is.GreaterThan(10.0), "circulating, the well holds compressed fluid");
                Assert.That(Math.Abs(residual), Is.LessThan(Math.Min(1.7, 1e-5 * initialMass)), "pit change equals the change of inventory, within 1 L and 10⁻⁵");
                Assert.That(Math.Abs(pit), Is.LessThan(0.05 * compressedAtStop / 1700.0), "after the stop the compressed fluid has returned to the pit");
            });
        }

        [Test]
        public void TrappedPressureIsReleasedThroughTheBit()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            CirculationSystem system = HydraulicFixtures.UTube(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(Atmospheric), timeStep: SlowStep);
            system.InitializeAtRest(0.0);
            double restSpp = system.PumpNode.Pressure;
            // Trap 50 bar in the string
            const double trapped = 50e5;
            foreach (ConduitBranch branch in system.StringPath.Where(s => s.Branch != null).Select(s => s.Branch!))
                branch.SetState(branch.Pressure.Select(p => p + trapped).ToArray(), new double[branch.IntervalCount + 1]);
            foreach (HydraulicNode node in system.StringNodes.Where(n => n.HoldsOwnPressure))
                node.InitializePressure(node.Pressure + trapped);
            system.Network.Synchronize(0.0);
            double initialMass = system.Network.Mass;
            // The release sends a rarefaction to the closed top, where the column separates for a while; the
            // string then rings slowly. Average the SPP over the last minute.
            double sum = 0.0;
            int samples = 0;
            double largestCavity = 0.0;
            while (system.Network.Time < 120.0)
            {
                system.Network.Advance(SlowStep);
                largestCavity = Math.Max(largestCavity, system.Network.Nodes.Sum(n => n.CavityVolume) + system.Network.Branches.Sum(b => b.CavityVolume));
                if (system.Network.Time > 60.0)
                {
                    sum += system.PumpNode.Pressure;
                    samples++;
                }
            }
            double mean = sum / samples;
            double released = -system.OutletNode.CumulativeExternalMass;
            double residual = system.Network.Mass - initialMass + released;
            TestContext.Out.WriteLine($"mean SPP over the last minute {mean / 1e5:F3} bar (at rest {restSpp / 1e5:F3} bar); largest separated volume {largestCavity * 1000:F1} L; released {released:F2} kg, residual {residual:G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(mean - restSpp, Is.LessThan(0.01 * trapped), "decays to hydrostatic balance");
                Assert.That(released, Is.GreaterThan(10.0), "the expansion leaves at the wellhead");
                Assert.That(Math.Abs(residual), Is.LessThan(Math.Min(1.7, 1e-5 * initialMass)), "network mass is conserved");
            });
        }

        [Test]
        public void ReverseFlowThroughTheBitWhenTheAnnulusPressureRises()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            const double step = 30e5;
            CirculationSystem system = HydraulicFixtures.UTube(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(t => Atmospheric + (t > 0.0 ? step : 0.0)), timeStep: SlowStep);
            system.InitializeAtRest(0.0);
            double restSpp = system.PumpNode.Pressure;
            double smallest = 0.0;
            // The string, closed at the top, rings at about 4L/c ≈ 13 s with little damping at these low
            // velocities: average the SPP over the last minute, several periods.
            double sum = 0.0;
            int samples = 0;
            while (system.Network.Time < 120.0)
            {
                system.Network.Advance(SlowStep);
                smallest = Math.Min(smallest, system.BitLink.MassRate);
                if (system.Network.Time > 60.0)
                {
                    sum += system.PumpNode.Pressure;
                    samples++;
                }
            }
            double mean = sum / samples;
            TestContext.Out.WriteLine($"smallest bit mass rate {smallest:F3} kg/s; mean SPP over the last minute {mean / 1e5:F3} bar, {(mean - restSpp) / 1e5:F3} bar above rest");
            Assert.Multiple(() =>
            {
                Assert.That(smallest, Is.LessThan(-1.0), "the fluid flows up through the nozzles (no float)");
                Assert.That(mean - restSpp, Is.EqualTo(step).Within(0.02 * step), "the string ends up at the annulus pressure");
            });
        }

        [Test]
        public void ClusterSolverConvergesInFewIterations()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.01);
            double massRate = MassRate(models, 0.03);
            CirculationSystem atRest = HydraulicFixtures.UTube(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(Atmospheric));
            atRest.InitializeAtRest(0.0);
            CirculationSystem flowing = HydraulicFixtures.UTube(models, MassRateBoundaryCondition.Ramp(massRate, 2.0), new PressureBoundaryCondition(Atmospheric));
            flowing.InitializeAtRest(0.0);
            int worstAtRest = 0, worstFlowing = 0;
            for (int k = 0; k < 1000; k++)
            {
                atRest.Network.Advance(0.01);
                flowing.Network.Advance(0.01);
                worstAtRest = Math.Max(worstAtRest, atRest.Network.Clusters.Max(c => c.LastIterationCount));
                worstFlowing = Math.Max(worstFlowing, flowing.Network.Clusters.Max(c => c.LastIterationCount));
            }
            TestContext.Out.WriteLine($"Newton iterations of the node clusters: at most {worstAtRest} at rest (Δp → 0 across the bit), {worstFlowing} during a pump start");
            Assert.Multiple(() =>
            {
                Assert.That(worstAtRest, Is.LessThanOrEqualTo(6));
                Assert.That(worstFlowing, Is.LessThanOrEqualTo(8));
            });
        }

        [Test]
        public void PumpNodeClusterNearAtmosphericPressureConvergesAtRest()
        {
            // Bit at 270 m, top of the string at 5 m. The BHA and the heavy-weight pipe fill the lowest 246 m and leave
            // 19 m of drill pipe at the top. At Δt = 0.01 s that is less than two grid intervals (about 18 m each), so
            // the passage becomes a lumped link. The pump node is then solved by Newton with the top of the next
            // string branch, at about 2 bar, and round-off there kept the pressure steps above the 10⁻¹³·p
            // tolerance. The solver gave up at t = 0 (a field case with the same layout).
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            DrillStringHydraulicGeometry drillString = DrillStringHydraulicGeometry.FromDrillString(HydraulicFixtures.DrillString(), 270.0, 5.0);
            CirculationSystem system = CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = drillString,
                Annulus = AnnulusHydraulicGeometry.Build(drillString, HydraulicFixtures.HoleDiameterAt, HydraulicFixtures.HoleSectionBottomDepths, 0.0),
                HoleDepth = 500.0,
                HoleDiameterAt = HydraulicFixtures.HoleDiameterAt,
                VerticalDepthAt = HydraulicFixtures.VerticalDepthAt(),
                SubModels = models,
                Grid = HydraulicFixtures.Grid(0.01),
                Pump = new MassRateBoundaryCondition(0.0),
                Outlet = new PressureBoundaryCondition(Atmospheric)
            });
            system.InitializeAtRest(0.0);
            Assert.That(system.Network.Clusters.Any(cluster => cluster.Nodes.Contains(system.PumpNode)), "the pump node is solved in a cluster");

            int worst = 0;
            for (int k = 0; k < 500; k++)
            {
                system.Network.Advance(0.01);
                worst = Math.Max(worst, system.Network.Clusters.Max(c => c.LastIterationCount));
            }
            Assert.Multiple(() =>
            {
                Assert.That(MaximumSpeed(system), Is.LessThan(1e-5), "at rest");
                Assert.That(worst, Is.LessThanOrEqualTo(6), "Newton iterations of the node clusters");
            });
        }

        [Test]
        public void ShortOpenHoleIsALumpedStorage()
        {
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            CirculationSystem system = HydraulicFixtures.UTube(models, new MassRateBoundaryCondition(0.0), new PressureBoundaryCondition(Atmospheric), holeDepth: HydraulicFixtures.BitDepth + 15.0);
            double volume = 0.25 * Math.PI * 0.2159 * 0.2159 * 15.0;
            system.InitializeAtRest(0.0);
            for (int k = 0; k < 500; k++)
                system.Network.Advance(0.01);
            Assert.Multiple(() =>
            {
                Assert.That(system.OpenHole, Is.Null);
                Assert.That(system.OpenHoleStorageVolume, Is.EqualTo(volume).Within(1e-9));
                Assert.That(system.BitOutletNode.EffectiveStorageVolume, Is.GreaterThanOrEqualTo(volume));
                Assert.That(MaximumSpeed(system), Is.LessThan(1e-5), "at rest");
            });
        }

        [Test]
        public void SeriesNodeBetweenIdenticalAnnularSectionsIsTransparent()
        {
            // Catches the sign problem of eq. (90)–(91): no reflection between identical sections.
            const double length = 1000.0, p0 = 2e7, dp = 1e5;
            var models = new HydraulicSubModels
            {
                LiquidPvt = new ConstantCompressibilityPvt(1500.0, p0, 1200.0),
                SoundSpeed = new PvtSoundSpeed(),
                Rheology = new ConstantRheologyProvider(new NewtonianRheology(1e-3)),
                PipeFriction = new FrictionlessWall(),
                AnnulusFriction = new FrictionlessWall(),
                Thermal = new UniformTemperature(330.0)
            };
            ConduitBranch Section(string name) => new(name, ConduitGeometry.Annulus(FlowPath.Straight(length, 0.0, 0.0), 0.2159, 0.127, 4.6e-5), 100, models);
            ConduitBranch lower = Section("lower"), upper = Section("upper");
            lower.SetState(Enumerable.Repeat(p0, 101).ToArray(), new double[101]);
            upper.SetState(Enumerable.Repeat(p0, 101).ToArray(), new double[101]);
            var inlet = new HydraulicNode("inlet", new PressureBoundaryCondition(p0 + dp)).Connect(lower, FlowPathEnd.Inlet);
            var junction = new HydraulicNode("shoe").Connect(lower, FlowPathEnd.Outlet).Connect(upper, FlowPathEnd.Inlet);
            var outlet = new HydraulicNode("outlet", new ClosedEndBoundaryCondition()).Connect(upper, FlowPathEnd.Outlet);
            var network = new HydraulicNetwork(new[] { lower, upper }, new[] { inlet, junction, outlet }, 1.0);
            while (network.Time < 1.6 * length / 1200.0)
                network.Step(network.MaximumStableTimeStep());
            Assert.Multiple(() =>
            {
                Assert.That((lower.Pressure[50] - p0) / dp, Is.EqualTo(1.0).Within(1e-3), "no reflected wave behind the junction");
                Assert.That((upper.Pressure[50] - p0) / dp, Is.EqualTo(1.0).Within(1e-3), "full transmission");
            });
        }
    }
}
