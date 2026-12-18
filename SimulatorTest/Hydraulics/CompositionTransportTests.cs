using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Numerics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts;
using Configuration = NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.Configuration;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 11 of the integration plan: several liquids in the well, carried as batches without slip. The mixture laws,
    /// the batch store, a front around the whole well, a heavy pill that U-tubes, the events of a moving string, and the
    /// simulator's interface.
    /// </summary>
    [TestFixture]
    public class CompositionTransportTests
    {
        /// <summary>The pill is this much denser than the mud, with the same compressibility relative to its density.</summary>
        private const double PillFactor = 1.25;

        /// <summary>The default PVT law scaled by a factor: ρ, ∂ρ/∂p and ∂ρ/∂T all scale with it.</summary>
        private static PolynomialPvtCoefficients Scaled(double factor)
        {
            PolynomialPvtCoefficients c = PolynomialPvtCoefficients.Default;
            return new PolynomialPvtCoefficients(factor * c.A, factor * c.B, factor * c.C, factor * c.D, factor * c.E, factor * c.F);
        }

        /// <summary>The fixture's mud and a heavy pill of the same viscosity.</summary>
        private static HydraulicSubModels TwoFluids(double viscosity = 0.02)
        {
            HydraulicSubModels mud = HydraulicFixtures.SubModels(viscosity);
            return new HydraulicSubModels
            {
                LiquidPvt = mud.LiquidPvt,
                SoundSpeed = mud.SoundSpeed,
                Rheology = mud.Rheology,
                PipeFriction = mud.PipeFriction,
                AnnulusFriction = mud.AnnulusFriction,
                Thermal = mud.Thermal,
                AdditionalFluids = new[] { new HydraulicFluid("pill", new PolynomialPvt(Scaled(PillFactor)), mud.Rheology) }
            };
        }

        private static readonly double[] Mud = { 1.0, 0.0 };
        private static readonly double[] Pill = { 0.0, 1.0 };

        /// <summary>A short vertical-ish well for the transport tests: the fixture's string with its bit at 600 m in an 8½-in. hole.</summary>
        private const double ShortBitDepth = 600.0;

        private static CirculationSystem ShortWell(HydraulicSubModels subModels, IHydraulicBoundaryCondition pump, double timeStep, double holeDepth = ShortBitDepth + 10.0)
        {
            DrillStringHydraulicGeometry drillString = DrillStringHydraulicGeometry.FromDrillString(HydraulicFixtures.DrillString(), ShortBitDepth, 0.0);
            static double Hole(double depth) => 0.2159;
            return CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = drillString,
                Annulus = AnnulusHydraulicGeometry.Build(drillString, Hole, new[] { 1e4 }, 0.0),
                HoleDepth = holeDepth,
                HoleDiameterAt = Hole,
                VerticalDepthAt = HydraulicFixtures.VerticalDepthAt(),
                SubModels = subModels,
                Grid = HydraulicFixtures.Grid(timeStep),
                Pump = pump,
                Outlet = new PressureBoundaryCondition(HydraulicConventions.AtmosphericPressure)
            });
        }

        /// <summary>Mass of a fluid in the network, less what it held at the start, what was pumped in and plus what returned [kg].</summary>
        private static double Residual(CirculationSystem system, int fluid, double initial) =>
            system.Network.FluidMass(fluid) - initial - system.PumpNode.CumulativeExternalFluidMass(fluid) - system.OutletNode.CumulativeExternalFluidMass(fluid);

        // ------------------------------------------------------------------------------------------------
        // Mixture laws and the batch store
        // ------------------------------------------------------------------------------------------------

        /// <summary>The contract of every liquid PVT law, for a mixture of the mud and the pill.</summary>
        public class MixturePvtContractTests : LiquidPvtModelContract
        {
            protected override ILiquidPvtModel CreateModel() => new MixturePvt(TwoFluids().Fluids, new[] { 0.3, 0.7 });
        }

        [Test]
        public void MixtureAddsTheSpecificVolumesAndGivesWoodsSoundSpeed()
        {
            FluidSet fluids = TwoFluids().Fluids;
            const double p = 2e7, t = 330.0;
            LiquidPvtState mud = fluids.Pvt(0).Evaluate(p, t), pill = fluids.Pvt(1).Evaluate(p, t);
            double[] w = { 0.4, 0.6 };
            LiquidPvtState mixture = fluids.Evaluate(p, t, w);
            double alphaMud = w[0] / mud.Density / (w[0] / mud.Density + w[1] / pill.Density);
            double wood = 1.0 / (alphaMud / (mud.Density * (1.0 / mud.DensityPressureDerivative)) + (1.0 - alphaMud) / (pill.Density * (1.0 / pill.DensityPressureDerivative)));
            double c = 1.0 / Math.Sqrt(mixture.DensityPressureDerivative);
            Assert.Multiple(() =>
            {
                Assert.That(1.0 / mixture.Density, Is.EqualTo(w[0] / mud.Density + w[1] / pill.Density).Within(1e-15));
                Assert.That(mixture.Density, Is.EqualTo(alphaMud * mud.Density + (1.0 - alphaMud) * pill.Density).Within(1e-9 * mixture.Density), "eq. (18), ρ = Σ α_k·ρ_k");
                Assert.That(mixture.Density * c * c, Is.EqualTo(wood).Within(1e-9 * wood), "Wood: 1/(ρc²) = Σ α_k/(ρ_k c_k²)");
                Assert.That(fluids.Evaluate(p, t, Pill), Is.EqualTo(pill), "a pure composition is its fluid's law");
                Assert.That(fluids.VolumeFraction(p, t, w, 0), Is.EqualTo(alphaMud).Within(1e-12));
            });
        }

        [Test]
        public void BatchQueueKeepsEveryFluidAndMergesEqualNeighbours()
        {
            var queue = new BatchQueue(2);
            queue.Push(atInlet: true, 10.0, Mud);
            queue.Push(atInlet: true, 3.0, Pill);
            queue.Push(atInlet: true, 2.0, Pill);
            queue.Push(atInlet: false, 1.0, Mud);
            var taken = new double[2];
            double popped = queue.Pop(atInlet: false, 11.5, taken);
            var masses = new double[2];
            queue.AddComponentMasses(masses);
            Assert.Multiple(() =>
            {
                Assert.That(popped, Is.EqualTo(11.5));
                Assert.That(taken[0], Is.EqualTo(11.0 / 11.5).Within(1e-15), "all the mud and half a kilogram of the pill");
                Assert.That(queue.Count, Is.EqualTo(1), "two pill batches pushed one after the other are one batch");
                Assert.That(masses[0], Is.EqualTo(0.0));
                Assert.That(masses[1], Is.EqualTo(4.5).Within(1e-14));
            });
            for (int k = 0; k < 200; k++)
                queue.Push(atInlet: k % 2 == 0, 1.0 + k, k % 3 == 0 ? Mud : Pill);
            Array.Clear(masses);
            queue.AddComponentMasses(masses);
            double before = masses[0] + masses[1];
            queue.Compact();
            var after = new double[2];
            queue.AddComponentMasses(after);
            Assert.Multiple(() =>
            {
                Assert.That(queue.Count, Is.LessThanOrEqualTo(BatchQueue.MaximumCount));
                Assert.That(after[0], Is.EqualTo(masses[0]).Within(1e-12 * before), "compacting mixes, it does not lose mass");
                Assert.That(after[1], Is.EqualTo(masses[1]).Within(1e-12 * before));
            });
        }

        // ------------------------------------------------------------------------------------------------
        // Transport in the network
        // ------------------------------------------------------------------------------------------------

        [Test]
        public void AnUnusedSecondFluidChangesNothing()
        {
            // A pump start in the fixture's U-tube with the mud alone, and with a pill that is never pumped: the same state, bit
            // for bit, since a pure composition evaluates its fluid's own laws
            CirculationSystem Run(HydraulicSubModels models)
            {
                var pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, 0.0, 2.0);
                CirculationSystem system = HydraulicFixtures.UTube(models, pump, new PressureBoundaryCondition(1e5));
                system.InitializeAtRest(0.0);
                pump.SetTarget(30.0, 0.0);
                system.Network.Advance(3.0);
                return system;
            }
            CirculationSystem one = Run(HydraulicFixtures.SubModels(0.02));
            CirculationSystem two = Run(TwoFluids());
            Assert.Multiple(() =>
            {
                Assert.That(two.Network.FluidCount, Is.EqualTo(2));
                for (int b = 0; b < one.Network.Branches.Count; b++)
                {
                    Assert.That(two.Network.Branches[b].Pressure, Is.EqualTo(one.Network.Branches[b].Pressure), $"pressures of {one.Network.Branches[b].Name}");
                    Assert.That(two.Network.Branches[b].Velocity, Is.EqualTo(one.Network.Branches[b].Velocity), $"velocities of {one.Network.Branches[b].Name}");
                }
                Assert.That(two.Network.Mass, Is.EqualTo(one.Network.Mass));
                Assert.That(two.Network.FluidMass(1), Is.EqualTo(0.0));
                Assert.That(two.Network.FluidMass(0), Is.EqualTo(one.Network.Mass).Within(2e-3 * one.PumpNode.CumulativeExternalMass), "the batches hold the mass of the pressure field, to its discretisation error");
            });
        }

        [Test]
        public void APillCirculatedAroundTheWellStaysSharpAndKeepsItsMass()
        {
            // 2 m³ of pill pumped at 40 L/s into the short well, followed by mud until it has all returned: the fronts stay
            // sharp, the pill takes the volume of the well to come back, and each fluid balances
            HydraulicSubModels models = TwoFluids();
            const double step = 0.02, flowRate = 0.04, pillVolume = 2.0;
            double massRate = models.LiquidPvt.Density(1e5, HydraulicFixtures.SurfaceTemperature) * flowRate;
            // The pump keeps its volumetric rate while it takes the pill: its mass rate steps with the suction density
            double pillRate = models.Fluids.Pvt(1).Density(1e5, HydraulicFixtures.SurfaceTemperature) * flowRate;
            var pump = new RampedBoundaryCondition(HydraulicBoundaryKind.MassRate, massRate, 0.0);
            CirculationSystem system = ShortWell(models, pump, step);
            system.InitializeSteadyState(massRate, 0.0);
            double initialMud = system.Network.FluidMass(0);
            double conduitVolume = system.Network.Branches.Where(b => !ReferenceEquals(b, system.OpenHole)).Sum(b => b.Volume);
            system.PumpNode.SetExternalComposition(Pill);
            pump.SetTarget(pillRate, 0.0);
            double pillTime = pillVolume / flowRate;
            double time = 0.0, arrival = double.NaN;
            double mixedLength = 0.0;
            int steps = (int)Math.Round(1.6 * conduitVolume / flowRate / step);
            for (int k = 0; k < steps; k++)
            {
                if (time < pillTime - 1e-9 && time + step >= pillTime - 1e-9)
                {
                    // After this step, back to mud
                    system.Network.Step(step);
                    time += step;
                    system.PumpNode.SetExternalComposition(Mud);
                    pump.SetTarget(massRate, time);
                }
                else
                {
                    system.Network.Step(step);
                    time += step;
                }
                if (double.IsNaN(arrival) && -system.OutletNode.CumulativeExternalFluidMass(1) > 1e-6 * pillRate * pillTime)
                    arrival = time;
                // The fronts are sharp: the length of well holding a mixture (between 1 and 99 % of pill)
                double mixed = 0.0;
                foreach (ConduitBranch branch in system.Network.Branches)
                {
                    foreach (var (from, to, fractions) in branch.CompositionLayout)
                    {
                        if (fractions[1] > 0.01 && fractions[1] < 0.99)
                            mixed += to - from;
                    }
                }
                mixedLength = Math.Max(mixedLength, mixed);
            }
            double pumpedPill = system.PumpNode.CumulativeExternalFluidMass(1);
            double returnedPill = -system.OutletNode.CumulativeExternalFluidMass(1);
            double expected = conduitVolume / flowRate;
            TestContext.Out.WriteLine($"volume of the conduits {conduitVolume:F3} m³; pill pumped {pumpedPill:F2} kg, returned {returnedPill:F2} kg, left in the well {system.Network.FluidMass(1):G4} kg; " +
                $"first returns of pill at {arrival:F1} s (volume / rate {expected:F1} s); residuals mud {Residual(system, 0, initialMud):G3} kg, pill {Residual(system, 1, 0.0):G3} kg; longest mixed zone {mixedLength:F3} m");
            Assert.Multiple(() =>
            {
                Assert.That(pumpedPill, Is.EqualTo(pillRate * pillTime).Within(1e-4 * pumpedPill), "the pump took the pill for 50 s");
                Assert.That(Math.Abs(Residual(system, 1, 0.0)), Is.LessThan(1e-9 * pumpedPill), "the pill balances");
                Assert.That(Math.Abs(Residual(system, 0, initialMud)), Is.LessThan(1e-9 * initialMud), "the mud balances");
                Assert.That(returnedPill, Is.EqualTo(pumpedPill).Within(1e-3 * pumpedPill), "the pill came back whole");
                Assert.That(arrival, Is.EqualTo(expected).Within(0.02 * expected), "it took the volume of the well to come back");
                // A node mixes one step of flow when a front crosses it, some centimetres of well; with the two fronts and the
                // eleven nodes of the path, about a metre in all, where an Eulerian upwind scheme would smear each front over
                // tens of metres
                Assert.That(mixedLength, Is.LessThan(2.0), "the fronts stay sharp");
            });
        }

        [Test]
        public void AHeavyPillUTubesToHydrostaticBalance()
        {
            // 150 m of heavy pill placed in the drill pipe of the short well at rest: it falls, the top of the string goes to
            // the vapour pressure, mud leaves at the outlet and part of the pill passes the bit, overshoots and swings back, until
            // the two columns balance (some 550 s)
            HydraulicSubModels models = TwoFluids(viscosity: 0.05);
            const double step = 0.02, duration = 600.0;
            var pump = new MassRateBoundaryCondition(0.0);
            CirculationSystem system = ShortWell(models, pump, step);
            system.InitializeAtRest(0.0);
            ConduitBranch pipe = system.StringPath[0].Branch!;
            double top = 200.0, bottom = 350.0;
            pipe.SetCompositionLayout(new[] { (top - system.StringPath[0].TopDepth, bottom - system.StringPath[0].TopDepth, Pill) });
            system.Network.Synchronize(0.0);
            double initialPill = system.Network.FluidMass(1), initialMud = system.Network.FluidMass(0);
            double g = Constants.GravitationalAcceleration;
            Func<double, double> tvd = HydraulicFixtures.VerticalDepthAt();
            double Column(Func<double, double> density, double from, double to)
            {
                // ∫ρ·g·dz along MD, midpoint rule on 0.25 m
                double sum = 0.0;
                int n = (int)Math.Ceiling((to - from) / 0.25);
                for (int i = 0; i < n; i++)
                {
                    double a = from + i * (to - from) / n, b = from + (i + 1) * (to - from) / n;
                    sum += density(0.5 * (a + b)) * g * (tvd(b) - tvd(a));
                }
                return sum;
            }
            double bit = system.BitDepth;
            double imbalance = Column(system.StringDensityAt, 0.0, bit) - Column(system.AnnulusDensityAt, 0.0, bit);
            for (int k = 0; k < (int)Math.Round(duration / step); k++)
                system.Network.Step(step);
            double stringSide = system.PumpNode.Pressure + Column(system.StringDensityAt, 0.0, bit);
            double annulusSide = system.OutletNode.Pressure + Column(system.AnnulusDensityAt, 0.0, bit);
            double pillInAnnulus = 0.0;
            for (double md = 0.5; md < bit; md += 1.0)
                pillInAnnulus += system.AnnulusMassFractionAt(md, 1);
            TestContext.Out.WriteLine($"initial imbalance of the columns {imbalance / 1e5:F2} bar; after {duration} s: top of string {system.PumpNode.Pressure / 1e5:F4} bar (cavity {system.PumpNode.CavityVolume * 1e3:F1} L), " +
                $"bit flow {system.BitLink.MassRate:G3} kg/s, N1 − N2 {(system.BitInletNode.Pressure - system.BitOutletNode.Pressure) / 1e5:F4} bar, columns string {stringSide / 1e5:F3} bar, annulus {annulusSide / 1e5:F3} bar, " +
                $"pill in the annulus over {pillInAnnulus:F1} m; residuals mud {Residual(system, 0, initialMud):G3} kg, pill {Residual(system, 1, initialPill):G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(imbalance, Is.GreaterThan(5e5), "the pill drives the U-tube");
                Assert.That(system.PumpNode.CavityVolume, Is.GreaterThan(0.0), "the string has drained at its top");
                Assert.That(pillInAnnulus, Is.GreaterThan(10.0), "part of the pill has passed the bit");
                Assert.That(Math.Abs(system.BitLink.MassRate), Is.LessThan(0.02), "at rest");
                // The columns are integrated over the fluids where the batches place them; the model holds a lumped element (the
                // jar, the bit sub) at the mean density of its two nodes, as it carries no batches, so a front next to one is
                // placed to within the element: some hundredths of a bar here, while N1 − N2 is nil
                Assert.That(stringSide, Is.EqualTo(annulusSide).Within(0.1e5), "the two columns balance, with the densities of the fluids where they are");
                Assert.That(system.BitInletNode.Pressure, Is.EqualTo(system.BitOutletNode.Pressure).Within(0.05e5));
                Assert.That(system.BitOutletNode.Pressure, Is.EqualTo(annulusSide).Within(0.1e5), "the pressure field is the hydrostatic column of the fluids");
                Assert.That(Math.Abs(Residual(system, 1, initialPill)), Is.LessThan(1e-9 * initialPill), "the pill balances");
                Assert.That(Math.Abs(Residual(system, 0, initialMud)), Is.LessThan(1e-9 * initialMud), "the mud balances");
            });
        }

        // ------------------------------------------------------------------------------------------------
        // Events of a moving string
        // ------------------------------------------------------------------------------------------------

        /// <summary>Puts pill between two MDs of a path (string or annulus); one piece per conduit, the rest of each conduit mud.</summary>
        private static void PlacePill(IReadOnlyList<PathSegment> path, double from, double to)
        {
            foreach (PathSegment segment in path)
            {
                double a = Math.Max(from, segment.TopDepth), b = Math.Min(to, segment.BottomDepth);
                if (segment.Branch == null || !(b > a))
                    continue;
                // Abscissa from the inlet: down the string, up the annulus
                (double s1, double s2) = segment.Downward ? (a - segment.TopDepth, b - segment.TopDepth) : (segment.BottomDepth - b, segment.BottomDepth - a);
                segment.Branch.SetCompositionLayout(new[] { (s1, s2, Pill) });
            }
        }

        /// <summary>Mass-fraction-weighted mean MD of the pill over [from, to] of a path, and the length it fills [m].</summary>
        private static (double Centre, double Length) PillExtent(Func<double, int, double> fractionAt, double from, double to)
        {
            double sum = 0.0, moment = 0.0;
            for (double md = from + 0.125; md < to; md += 0.25)
            {
                double f = fractionAt(md, 1);
                sum += 0.25 * f;
                moment += 0.25 * f * md;
            }
            return (moment / sum, sum);
        }

        [Test]
        public void APillNearTheBitFollowsTheTrippingString()
        {
            // Pill in the string and the annulus near the bit, pumps off; the string goes down 30 m and back up, so that
            // the bit crosses grid points both ways and the wellbore is rebuilt around it. Every rebuild carries the layout
            // over: the pill neither appears nor vanishes, and it is back where it was.
            HydraulicSubModels models = TwoFluids();
            const double step = 0.02, distance = 30.0, leg = 60.0, rest = 20.0;
            var well = new MovingStringTests.MovingWell(models, 0.0, MovingStringTests.DownAndUp(distance, leg), topOfString: -30.0,
                holeDepth: 4100.0, outletPressure: 3.0 * MovingStringTests.BackPressure, timeStep: step);
            CirculationSystem system = well.System;
            double bit = system.BitDepth;
            PlacePill(system.StringPath, bit - 120.0, bit - 40.0);
            PlacePill(system.AnnulusPath, bit - 80.0, bit - 20.0);
            system.Network.Synchronize(0.0);
            double initialPill = system.Network.FluidMass(1), initialMud = system.Network.FluidMass(0);
            var stringBefore = PillExtent(system.StringMassFractionAt, bit - 200.0, bit);
            var annulusBefore = PillExtent(system.AnnulusMassFractionAt, bit - 200.0, bit);
            int steps = (int)Math.Round((2.0 * leg + rest) / step);
            for (int k = 0; k < steps; k++)
                well.Advance(step);
            var stringAfter = PillExtent(system.StringMassFractionAt, bit - 200.0, bit);
            var annulusAfter = PillExtent(system.AnnulusMassFractionAt, bit - 200.0, bit);
            int crossings = system.Events.Count(e => e.Kind == RemappingEventKind.BitCrossing);
            double Booked(int k, double initial) => system.Network.FluidMass(k) - initial - system.PumpNode.CumulativeExternalFluidMass(k)
                - system.OutletNode.CumulativeExternalFluidMass(k) - system.EventFluidMass(k);
            TestContext.Out.WriteLine($"pill {initialPill:F2} kg; bit crossings {crossings}; Σ ΔM_e pill {system.EventFluidMass(1):G4} kg, mud {system.EventFluidMass(0):G4} kg; " +
                $"string pill at {stringBefore.Centre:F2} m over {stringBefore.Length:F2} m → {stringAfter.Centre:F2} m over {stringAfter.Length:F2} m; " +
                $"annulus pill at {annulusBefore.Centre:F2} m over {annulusBefore.Length:F2} m → {annulusAfter.Centre:F2} m over {annulusAfter.Length:F2} m; " +
                $"balances mud {Booked(0, initialMud):G3} kg, pill {Booked(1, initialPill):G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(crossings, Is.GreaterThanOrEqualTo(2), "down and up");
                Assert.That(Math.Abs(Booked(1, initialPill)), Is.LessThan(1e-9 * initialPill), "the pill balances, the events booked");
                Assert.That(Math.Abs(Booked(0, initialMud)), Is.LessThan(1e-9 * initialMud), "the mud balances, the events booked");
                Assert.That(Math.Abs(system.EventFluidMass(1)), Is.LessThan(1e-3 * initialPill), "a rebuild moves the pill, it does not make or lose it");
                Assert.That(system.OutletNode.CumulativeExternalFluidMass(1), Is.EqualTo(0.0), "no pill reached the outlet");
                Assert.That(stringAfter.Centre, Is.EqualTo(stringBefore.Centre).Within(1.0), "the pill in the string is back where it was");
                Assert.That(annulusAfter.Centre, Is.EqualTo(annulusBefore.Centre).Within(1.0), "the pill in the annulus is back where it was");
                Assert.That(stringAfter.Length, Is.EqualTo(stringBefore.Length).Within(1.0));
                Assert.That(annulusAfter.Length, Is.EqualTo(annulusBefore.Length).Within(1.0));
            });
        }

        [Test]
        public void ANewStandAddedWhilePumpingThePillHoldsThePill()
        {
            // Circulating, the pump switches to the pill; a few seconds later the mechanics adds a 9.5 m stand at the top:
            // the new stand is filled with the fluid being pumped, booked as pill taken from the pit
            HydraulicSubModels models = TwoFluids();
            const double massRate = 30.0, length = 9.5;
            var well = new MovingStringTests.MovingWell(models, massRate, MovingStringTests.AtRest, topOfString: -30.0);
            CirculationSystem system = well.System;
            double initialMud = system.Network.FluidMass(0);
            system.PumpNode.SetExternalComposition(Pill);
            for (int k = 0; k < 200; k++)
                well.Advance(MovingStringTests.Step);
            double oldTop = system.StringTopDepth;
            double pumpedLength = system.PumpNode.CumulativeExternalFluidMass(1) / (models.Fluids.Pvt(1).Density(system.PumpNode.Pressure, system.PumpNode.Temperature) * system.StringPath[0].Area);
            well.AddElement(length);
            double newTop = system.StringTopDepth;
            double inStand = system.StringMassFractionAt(newTop + 0.5 * length, 1);
            double belowStand = system.StringMassFractionAt(oldTop + 0.5 * pumpedLength, 1);
            double mudBelow = system.StringMassFractionAt(oldTop + pumpedLength + 5.0, 1);
            for (int k = 0; k < 100; k++)
                well.Advance(MovingStringTests.Step);
            double Booked(int k, double initial) => system.Network.FluidMass(k) - initial - system.PumpNode.CumulativeExternalFluidMass(k)
                - system.OutletNode.CumulativeExternalFluidMass(k) - system.EventFluidMass(k);
            TestContext.Out.WriteLine($"top {oldTop:F2} → {newTop:F2} m; pill pumped over {pumpedLength:F2} m of pipe; stand {system.StringElementMass:F3} kg, of which pill {system.StringElementFluidMass(1):F3} kg; " +
                $"pill fraction in the stand {inStand:G4}, below it {belowStand:G4}, further down {mudBelow:G4}; balances mud {Booked(0, initialMud):G3} kg, pill {Booked(1, 0.0):G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(newTop, Is.EqualTo(oldTop - length).Within(1e-6));
                // The stand joins the pill pumped before it, whose batches carry the round-off of the node mixing
                Assert.That(inStand, Is.EqualTo(1.0).Within(1e-9), "the new stand holds the fluid being pumped");
                Assert.That(belowStand, Is.EqualTo(1.0).Within(1e-9), "the pill already pumped stays under it");
                Assert.That(mudBelow, Is.EqualTo(0.0), "and the mud under the pill");
                // The event books the change of the whole content, as StringElementMass does with one fluid: the stand, and the
                // fluid already in the string evaluated again at the pressures after the event (some grams of mud)
                Assert.That(system.StringElementFluidMass(1), Is.EqualTo(system.StringElementMass).Within(1e-3 * system.StringElementMass), "the stand was filled with pill from the pit");
                Assert.That(Math.Abs(system.StringElementFluidMass(0)), Is.LessThan(1e-3 * system.StringElementMass));
                Assert.That(Math.Abs(Booked(1, 0.0)), Is.LessThan(1e-9 * system.PumpNode.CumulativeExternalFluidMass(1)), "the pill balances");
                Assert.That(Math.Abs(Booked(0, initialMud)), Is.LessThan(1e-9 * initialMud), "the mud balances");
            });
        }

        // ------------------------------------------------------------------------------------------------
        // The simulator's interface
        // ------------------------------------------------------------------------------------------------

        [Test]
        public void TheSimulatorPumpsASecondFluidOfItsConfiguration()
        {
            // The configuration declares a heavy pill with its own PVT law; the hydraulic model circulates the mud, then
            // the pumps take the pill at the same volumetric rate
            static GaussianDrillingProperty Value(double mean) => new() { GaussianValue = new GaussianDistribution { Mean = mean } };
            PolynomialPvtCoefficients pill = Scaled(PillFactor);
            const double flowRate = 0.02, step = 0.01;
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled, flowRate);
            configuration.HydraulicAdditionalFluids = new List<DrillingFluidDescription>
            {
                new() { FluidPVTParameters = new FluidPVTParameters { A0 = Value(pill.A), B0 = Value(pill.B), C0 = Value(pill.C), D0 = Value(pill.D), E0 = Value(pill.E), F0 = Value(pill.F) } }
            };
            var parameters = new SimulationParameters(configuration);
            var model = new HydraulicModel(configuration, parameters.Trajectory, parameters.Wellbore);
            for (int k = 0; k < 100; k++)
                model.Advance(step);
            double mudRate = model.FlowRateIn;
            model.SetPumpedFluid(1);
            for (int k = 0; k < 300; k++)
                model.Advance(step);
            double pillRate = model.FlowRateIn;
            TestContext.Out.WriteLine($"fluids {model.FluidCount}, suction densities {model.FluidSuctionDensity(0):F1} and {model.FluidSuctionDensity(1):F1} kg/m³; Q in {mudRate * 1e3:F3} L/s with the mud, " +
                $"{pillRate * 1e3:F3} L/s with the pill; pill pumped {model.PumpedFluidMass(1):F2} kg, in the well {model.FluidMassInWell(1):F2} kg; " +
                $"residuals mud {model.FluidInventoryResidual(0):G3} kg, pill {model.FluidInventoryResidual(1):G3} kg; failure {model.FailureMessage ?? "none"}");
            Assert.Multiple(() =>
            {
                Assert.That(model.FailureMessage, Is.Null);
                Assert.That(model.FluidCount, Is.EqualTo(2));
                Assert.That(model.FluidSuctionDensity(1), Is.EqualTo(PillFactor * model.FluidSuctionDensity(0)).Within(1e-12 * model.FluidSuctionDensity(1)), "the pill's own PVT law");
                Assert.That(mudRate, Is.EqualTo(flowRate).Within(1e-3 * flowRate));
                Assert.That(pillRate, Is.EqualTo(flowRate).Within(1e-3 * flowRate), "the same volumetric rate with the pill");
                Assert.That(model.PumpedFluidMass(1), Is.EqualTo(model.FluidSuctionDensity(1) * flowRate * 3.0).Within(1e-3 * model.PumpedFluidMass(1)), "3 s of pill at its suction density");
                Assert.That(model.FluidMassInWell(1), Is.EqualTo(model.PumpedFluidMass(1)).Within(1e-9 * model.PumpedFluidMass(1)), "all of it still in the well");
                Assert.That(Math.Abs(model.FluidInventoryResidual(1)), Is.LessThan(1e-9 * model.PumpedFluidMass(1)));
                Assert.That(Math.Abs(model.FluidInventoryResidual(0)), Is.LessThan(1e-9 * model.FluidMassInWell(0)));
            });
        }
    }
}
