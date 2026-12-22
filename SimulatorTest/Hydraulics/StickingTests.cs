using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// A mud with a yield stress stands still while the pressure gradient is within its yield gradient 4τ_y/D_h (decision D18
    /// of the rheology plans; <c>ConduitBranch.Yield.cs</c>).
    /// </summary>
    public class StickingTests
    {
        private const double TauY = 6.0;
        private const double Length = 1000.0;
        private const double Diameter = 0.1;
        private const double OutletPressure = 20e5;
        /// <summary>4τ_y·L/D, the pressure difference that the pipe holds: 2.4 bar.</summary>
        private const double Held = 4.0 * TauY * Length / Diameter;

        private static readonly IRheologyModel Mud = new HerschelBulkleyRheology(TauY, 0.4, 0.65);

        private static HydraulicSubModels Models(IRheologyModel? rheology = null, bool holds = true)
        {
            var friction = new GeneralizedNewtonianWallFriction { HoldsYieldStress = holds };
            return new HydraulicSubModels
            {
                LiquidPvt = new ConstantCompressibilityPvt(1400.0, 1e5, 1200.0),
                SoundSpeed = new PvtSoundSpeed(),
                Rheology = new ConstantRheologyProvider(rheology ?? Mud),
                PipeFriction = friction,
                AnnulusFriction = friction,
                Thermal = new UniformTemperature(300.0)
            };
        }

        /// <summary>A horizontal pipe at rest, with a condition at each end; null closes the end.</summary>
        private static (HydraulicNetwork Network, ConduitBranch Branch, HydraulicNode Inlet) Pipe(HydraulicSubModels models, Func<double, IHydraulicBoundaryCondition?> inlet,
            IHydraulicBoundaryCondition? outlet, FrictionTreatment treatment = FrictionTreatment.ExplicitAtFoot, int intervals = 50)
        {
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(Length, 1000.0, 0.0), Diameter, 4.6e-5), intervals, models, treatment);
            branch.InitializeAtRest(OutletPressure, FlowPathEnd.Outlet);
            var inletNode = new HydraulicNode("inlet", inlet(branch.Pressure[0])).Connect(branch, FlowPathEnd.Inlet);
            var outletNode = new HydraulicNode("outlet", outlet).Connect(branch, FlowPathEnd.Outlet);
            return (new HydraulicNetwork(new[] { branch }, new[] { inletNode, outletNode }, 0.95), branch, inletNode);
        }

        private static void Advance(HydraulicNetwork network, double duration)
        {
            for (int k = 0; k < (int)Math.Round(duration / 0.1); k++)
                network.Advance(0.1);
        }

        private static double LargestVelocity(ConduitBranch branch) => branch.Velocity.Max(Math.Abs);

        [Test]
        public void YieldStressHoldsAStaticColumnUpTo4TauYLOverD([Values] FrictionTreatment treatment, [Values(1.0, -1.0)] double direction)
        {
            RampedBoundaryCondition? pressure = null;
            var (network, branch, inlet) = Pipe(Models(), rest => pressure = new RampedBoundaryCondition(HydraulicBoundaryKind.Pressure, rest, 5.0),
                new PressureBoundaryCondition(OutletPressure), treatment);
            double atRest = inlet.Pressure;
            // 95 % of what the mud holds: it stands still, and nothing creeps through
            pressure!.SetTarget(atRest + direction * 0.95 * Held, 0.0);
            Advance(network, 60.0);
            double velocity = LargestVelocity(branch), passed = branch.CumulativeOutletMass;
            Advance(network, 60.0);
            double crept = branch.CumulativeOutletMass - passed;
            // 105 %: it flows, with the friction of its steady velocity
            pressure.SetTarget(atRest + direction * 1.05 * Held, network.Time);
            Advance(network, 120.0);
            double flowing = branch.Velocity[25];
            double friction = 4.0 * new GeneralizedNewtonianWallFriction().Evaluate(new WallFrictionContext
            {
                Geometry = FlowGeometry.Pipe, BulkVelocity = Math.Abs(flowing), Density = branch.Density[25], OuterDiameter = Diameter, Roughness = 4.6e-5, Rheology = Mud
            }).OuterWall * Length / Diameter;
            TestContext.Out.WriteLine($"{treatment}, {direction}: at 95 % |u| ≤ {velocity:G3} m/s, {crept:G3} kg in 60 s; at 105 % u = {flowing:G4} m/s, friction {friction / Held:F4} of the yield pressure");
            Assert.Multiple(() =>
            {
                Assert.That(velocity, Is.LessThan(1e-9), "standing still");
                Assert.That(Math.Abs(crept), Is.LessThan(1e-6), "no creep");
                Assert.That(Math.Sign(flowing), Is.EqualTo(Math.Sign(direction)));
                Assert.That(friction, Is.EqualTo(1.05 * Held).Within(0.2).Percent, "steady flow above the yield pressure");
            });
        }

        [Test]
        public void ARegularisedYieldStressCreeps()
        {
            // The option kept for comparison
            RampedBoundaryCondition? pressure = null;
            var (network, branch, inlet) = Pipe(Models(holds: false), rest => pressure = new RampedBoundaryCondition(HydraulicBoundaryKind.Pressure, rest, 5.0),
                new PressureBoundaryCondition(OutletPressure));
            pressure!.SetTarget(inlet.Pressure + 0.5 * Held, 0.0);
            Advance(network, 60.0);
            Assert.That(branch.Velocity[25], Is.InRange(1e-3, 1e-2));
        }

        [Test]
        public void AnUnevenPressureProfileWithinTheYieldGradientStays()
        {
            // Closed ends, and a pressure that swings with up to 23 % of the yield gradient: without flow no pressure may change
            var (network, branch, _) = Pipe(Models(), _ => null, null);
            double[] pressures = branch.Pressure.ToArray();
            double swing = 0.9 * 4.0 * TauY / Diameter * Length / 50;
            for (int i = 0; i <= 50; i++)
                pressures[i] += swing * Math.Sin(2.0 * Math.PI * i / 25.0);
            branch.SetState(pressures, new double[51]);
            network.Synchronize(0.0);
            Advance(network, 60.0);
            double largest = branch.Pressure.Select((p, i) => Math.Abs(p - pressures[i])).Max();
            TestContext.Out.WriteLine($"Largest pressure change {largest:G3} Pa of a swing of {swing:G4} Pa, |u| ≤ {LargestVelocity(branch):G3} m/s");
            Assert.Multiple(() =>
            {
                Assert.That(largest, Is.LessThan(1e-3));
                Assert.That(LargestVelocity(branch), Is.LessThan(1e-9));
            });
        }

        [Test]
        public void APumpStopComesToRestWithoutChatter()
        {
            RampedBoundaryCondition? pump = null;
            var (network, branch, inlet) = Pipe(Models(), _ => pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, 0.0, 5.0),
                new PressureBoundaryCondition(OutletPressure));
            double atRest = inlet.Pressure;
            pump!.SetTarget(10.0, 0.0);
            Advance(network, 60.0);
            double flowing = inlet.Pressure - atRest;
            pump.SetTarget(0.0, network.Time);
            Advance(network, 60.0);
            // At rest, the sign of the velocity must not flip from step to step
            double largest = 0.0;
            double stopped = inlet.Pressure - atRest;
            for (int k = 0; k < 100; k++)
            {
                network.Advance(0.1);
                largest = Math.Max(largest, LargestVelocity(branch));
            }
            TestContext.Out.WriteLine($"Friction {flowing / 1e5:F3} bar flowing, {stopped / 1e5:F3} bar kept after the stop (the mud holds {Held / 1e5:F3} bar), |u| ≤ {largest:G3} m/s");
            Assert.Multiple(() =>
            {
                Assert.That(flowing, Is.GreaterThan(Held));
                // The inertia of the column can pull the pressure below that at rest before the mud sticks
                Assert.That(Math.Abs(stopped), Is.InRange(1.0, Held), "the mud keeps part of the pressure");
                Assert.That(inlet.Pressure - atRest, Is.EqualTo(stopped).Within(1.0), "and it stays");
                Assert.That(largest, Is.LessThan(1e-9), "at rest");
            });
        }

        [Test]
        public void APumpStartBreaksCirculationInTheWell()
        {
            // The U-tube of the realistic well, whose lumped passages hold the mud too: the pump pressure rises above the yield
            // pressure of the whole path before the mud flows out, and the well keeps a pressure within it after the stop
            HydraulicSubModels newtonian = HydraulicFixtures.SubModels(0.02);
            var friction = new GeneralizedNewtonianWallFriction();
            var models = new HydraulicSubModels
            {
                LiquidPvt = newtonian.LiquidPvt,
                SoundSpeed = newtonian.SoundSpeed,
                Rheology = new ConstantRheologyProvider(Mud),
                PipeFriction = friction,
                AnnulusFriction = friction,
                Thermal = newtonian.Thermal
            };
            const double step = 0.02, slow = 10.0;
            var pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, 0.0, 10.0);
            CirculationSystem well = HydraulicFixtures.UTube(models, pump, new PressureBoundaryCondition(MovingStringTests.BackPressure), timeStep: step);
            // The yield pressure of the path is the friction of a vanishing flow
            well.InitializeAtRest(0.0);
            double atRest = well.PumpNode.Pressure;
            well.InitializeSteadyState(1e-6, 0.0);
            double yieldPressure = well.PumpNode.Pressure - atRest;
            well.InitializeSteadyState(slow, 0.0);
            double slowPressure = well.PumpNode.Pressure - atRest;

            well.InitializeAtRest(0.0);
            pump.SetTarget(slow, 0.0);
            double firstReturns = double.NaN;
            for (int k = 0; k < 6000; k++)
            {
                well.Network.Advance(step);
                if (double.IsNaN(firstReturns) && -well.OutletNode.ExternalMassRate > 0.01 * slow)
                    firstReturns = well.PumpNode.Pressure - atRest;
            }
            double circulating = well.PumpNode.Pressure - atRest;
            double returns = -well.OutletNode.ExternalMassRate;
            pump.SetTarget(0.0, well.Network.Time);
            for (int k = 0; k < 5000; k++)
                well.Network.Advance(step);
            double stopped = well.PumpNode.Pressure - atRest;
            double largest = 0.0;
            for (int k = 0; k < 100; k++)
            {
                well.Network.Advance(step);
                largest = Math.Max(largest, well.Network.Branches.Max(LargestVelocity));
            }
            TestContext.Out.WriteLine($"Yield pressure of the path {yieldPressure / 1e5:F3} bar; returns start at {firstReturns / 1e5:F3} bar; circulating {circulating / 1e5:F3} bar (steady march {slowPressure / 1e5:F3}); after the stop {stopped / 1e5:F3} bar, |u| ≤ {largest:G3} m/s");
            Assert.Multiple(() =>
            {
                Assert.That(yieldPressure, Is.GreaterThan(1e5));
                Assert.That(firstReturns, Is.GreaterThan(0.99 * yieldPressure), "no returns below the yield pressure");
                Assert.That(returns, Is.EqualTo(slow).Within(1).Percent);
                Assert.That(circulating, Is.EqualTo(slowPressure).Within(1).Percent);
                Assert.That(stopped, Is.EqualTo(yieldPressure).Within(2).Percent, "the well bleeds down to the yield pressure and keeps it");
                Assert.That(largest, Is.LessThan(5e-3), "almost at rest: the last of the pressure bleeds off slowly");
            });
        }

        [Test]
        public void ALumpedPassageHasADeadBand()
        {
            ConduitFrictionElement Passage(IRheologyModel rheology) => new(FlowGeometry.Pipe, 0.0714, 0.0, 9.5, 4.6e-5,
                new GeneralizedNewtonianWallFriction(), new ConstantRheologyProvider(rheology));
            ConduitFrictionElement passage = Passage(Mud);
            var series = new SeriesElement(new ResistanceElement[] { passage, new Orifice(1e-3), Passage(new NewtonianRheology(0.02)) });
            var context = new LumpedElementContext { Pressure1 = 1e7, Pressure2 = 1e7, Density = 1400.0, Temperature = 300.0 };
            double held = 4.0 * TauY * 9.5 / 0.0714;
            Assert.Multiple(() =>
            {
                Assert.That(passage.YieldPressureLoss(context), Is.EqualTo(held).Within(1e-9).Percent);
                foreach (ResistanceElement element in new ResistanceElement[] { passage, series })
                    foreach (double sign in new[] { 1.0, -1.0 })
                    {
                        Assert.That(element.MassRate(sign * 0.999 * held, context, out _), Is.EqualTo(0.0));
                        // Continuous where it yields, and the inverse of the pressure loss above
                        Assert.That(Math.Abs(element.MassRate(sign * held * (1.0 + 1e-9), context, out _)), Is.LessThan(1e-3));
                        double flow = element.MassRate(sign * 1.5 * held, context, out double derivative);
                        Assert.That(Math.Sign(flow), Is.EqualTo(Math.Sign(sign)));
                        Assert.That(element.PressureLoss(flow, context).PressureLoss, Is.EqualTo(sign * 1.5 * held).Within(1e-9).Percent);
                        double difference = (element.MassRate(sign * 1.5 * held + 1.0, context, out _) - element.MassRate(sign * 1.5 * held - 1.0, context, out _)) / 2.0;
                        Assert.That(derivative, Is.EqualTo(difference).Within(0.1).Percent);
                    }
            });
        }

        [Test]
        public void TheStringFeelsTheStressThatHoldsTheMud()
        {
            // The wall stress of a stuck fluid is the share of the yield stress that acts, and joins the slipping one at ±1
            var segment = new FrictionSegment { CrossSection = FlowGeometry.Annulus, OuterDiameter = 0.2159, InnerDiameter = 0.127, Roughness = 4.6e-5, Length = 1.0 };
            var friction = new GeneralizedNewtonianWallFriction();
            double Inner(double velocity, double? share) =>
                ConduitFriction.WallStresses(segment, friction, NoAnnularCorrection.Instance, velocity, 1400.0, Mud, share).InnerWall;
            Assert.Multiple(() =>
            {
                Assert.That(Inner(0.0, 0.4), Is.EqualTo(0.4 * TauY).Within(1e-9));
                Assert.That(Inner(1e-15, -0.4), Is.EqualTo(-0.4 * TauY).Within(1e-9), "whatever the round-off of the velocity");
                Assert.That(Inner(0.5, 1.0), Is.EqualTo(Inner(0.5, null)).Within(1e-9));
            });
        }

        [Test]
        public void TheYieldStressHeatsTheMud()
        {
            // The heat of friction is the pressure loss times the flow, with the yield stress in it
            HydraulicSubModels models = Models();
            var heated = new HydraulicSubModels
            {
                LiquidPvt = models.LiquidPvt,
                SoundSpeed = models.SoundSpeed,
                Rheology = models.Rheology,
                PipeFriction = models.PipeFriction,
                AnnulusFriction = models.AnnulusFriction,
                Thermal = models.Thermal,
                HeatTransfer = new HeatTransferSettings()
            };
            var (network, branch, inlet) = Pipe(heated, _ => MassRateBoundaryCondition.Ramp(5.0, 2.0), new PressureBoundaryCondition(OutletPressure));
            Advance(network, 60.0);
            double before = network.HeatBalance!.DissipatedHeat;
            Advance(network, 10.0);
            double power = (network.HeatBalance.DissipatedHeat - before) / 10.0;
            double expected = (inlet.Pressure - OutletPressure) * 5.0 / branch.Density[25];
            Assert.Multiple(() =>
            {
                Assert.That(power, Is.EqualTo(expected).Within(1).Percent);
                Assert.That(Held, Is.GreaterThan(0.4 * (inlet.Pressure - OutletPressure)), "the yield stress is a large part of it");
            });
        }

        [TestCase(0.0)]
        [TestCase(40.0)]
        public void AStringThatStopsLeavesTheMudAtRest(double massRate)
        {
            // Run in 5 m and stop, pumps off or circulating: the mud ends at rest, or at the circulation it had, and the
            // inventory closes
            HydraulicSubModels newtonian = HydraulicFixtures.SubModels(0.02);
            var friction = new GeneralizedNewtonianWallFriction();
            var models = new HydraulicSubModels
            {
                LiquidPvt = newtonian.LiquidPvt,
                SoundSpeed = newtonian.SoundSpeed,
                Rheology = new ConstantRheologyProvider(Mud),
                PipeFriction = friction,
                AnnulusFriction = friction,
                Thermal = newtonian.Thermal
            };
            MovingStringTests.Motion motion = time => time < 20.0 ? MovingStringTests.DownAndUp(5.0, 20.0)(time) : (5.0, 0.0, 0.0);
            var well = new MovingStringTests.MovingWell(models, massRate, motion, topOfString: -30.0, checkValve: true, outletPressure: MovingStringTests.BackPressure, timeStep: 0.02);
            for (int k = 0; k < 4000; k++)
                well.Advance(0.02);
            double returns = -well.System.OutletNode.ExternalMassRate;
            double residual = well.InventoryResidual;
            TestContext.Out.WriteLine($"{massRate} kg/s: returns {returns:G4} kg/s, inventory residual {residual:G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(returns, Is.EqualTo(massRate).Within(massRate > 0.0 ? 0.01 * massRate : 1e-3));
                // 1.3 and 1.6 kg, the first-order error of the scheme; with the regularised stress 4.2 and 1.6 kg
                Assert.That(Math.Abs(residual), Is.LessThan(2.0));
            });
        }
    }
}
