using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using ConduitFrictionMethod = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFrictionMethod;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 6 of the integration plan (derivation note D2): the string moves. Its interior follows the pipe, the
    /// annulus and the open hole are one grid fixed in MD whose interval volumes change with the string inside them.
    /// </summary>
    public class MovingStringTests
    {
        internal const double Step = 0.01;

        /// <summary>Outlet pressure that keeps a string top 30 m above the outlet above atmospheric pressure at rest [Pa].</summary>
        internal const double BackPressure = 10e5;

        /// <summary>Lateral nodes every 30 m (or less) from the top of the string to the bit, as the mechanics places them.</summary>
        private static double[] LateralReferences(DrillStringHydraulicGeometry drillString, double spacing = 30.0)
        {
            int elements = (int)Math.Ceiling((drillString.BitDepth - drillString.TopDepth) / spacing);
            return Enumerable.Range(0, elements + 1)
                .Select(k => k == elements ? drillString.BitDepth : drillString.TopDepth + k * (drillString.BitDepth - drillString.TopDepth) / elements)
                .ToArray();
        }

        /// <summary>A rigid motion of the string: displacement, velocity and acceleration at a time.</summary>
        internal delegate (double Displacement, double Velocity, double Acceleration) Motion(double time);

        /// <summary>
        /// Rotation and lateral position of the whole string at a time (stage 7): angular velocity [rad/s] and lateral
        /// displacement of the pipe axis from the hole axis [m].
        /// </summary>
        internal delegate (double AngularVelocity, double X, double Y) Lateral(double time);

        /// <summary>Velocity rising smoothly (C¹) from 0 to <paramref name="speed"/> over <paramref name="rampTime"/>, then constant.</summary>
        internal static Motion SmoothStart(double speed, double rampTime) => time =>
        {
            if (time <= 0.0)
                return (0.0, 0.0, 0.0);
            if (time < rampTime)
            {
                // v = V·(3σ² − 2σ³), σ = t/T
                double s = time / rampTime;
                double v = speed * (3.0 * s * s - 2.0 * s * s * s);
                double a = speed * (6.0 * s - 6.0 * s * s) / rampTime;
                double x = speed * rampTime * (s * s * s - 0.5 * s * s * s * s);
                return (x, v, a);
            }
            return (speed * rampTime * 0.5 + speed * (time - rampTime), speed, 0.0);
        };

        /// <summary>Down by <paramref name="distance"/> and back up, each way with a smooth velocity bump of duration <paramref name="leg"/>.</summary>
        internal static Motion DownAndUp(double distance, double leg) => time =>
        {
            // One leg: x = D·(σ − sin(2πσ)/(2π)), v = D/T·(1 − cos 2πσ), a = 2πD/T²·sin 2πσ
            double t = Math.Clamp(time, 0.0, 2.0 * leg);
            double sign = t <= leg ? 1.0 : -1.0;
            double s = (t <= leg ? t : t - leg) / leg;
            double x = distance * (s - Math.Sin(2.0 * Math.PI * s) / (2.0 * Math.PI));
            double v = distance / leg * (1.0 - Math.Cos(2.0 * Math.PI * s));
            double a = 2.0 * Math.PI * distance / (leg * leg) * Math.Sin(2.0 * Math.PI * s);
            if (time >= 2.0 * leg)
                return (0.0, 0.0, 0.0);
            return t <= leg ? (x, v, a) : (distance - x, -v, -a);
        };

        internal static Motion AtRest => _ => (0.0, 0.0, 0.0);

        /// <summary>The U-tube of the realistic well with a string that moves (coupling mode OneWay).</summary>
        internal sealed class MovingWell
        {
            public MovingWell(HydraulicSubModels subModels, double massRate, Motion motion, double topOfString = 0.0, double holeDepth = HydraulicFixtures.HoleDepth,
                bool checkValve = false, double timeStep = Step, bool drilling = false, double outletPressure = HydraulicConventions.AtmosphericPressure,
                Lateral? lateral = null)
            {
                Motion = motion;
                LateralMotion = lateral;
                Drilling = drilling;
                StringGeometry = DrillStringHydraulicGeometry.FromDrillString(HydraulicFixtures.DrillString(), HydraulicFixtures.BitDepth, topOfString);
                References = LateralReferences(StringGeometry);
                InitialHoleDepth = holeDepth;
                Pump = new MassRateBoundaryCondition(massRate);
                System = CirculationSystem.Build(new CirculationSystemDefinition
                {
                    String = StringGeometry,
                    Annulus = AnnulusHydraulicGeometry.Build(StringGeometry, HydraulicFixtures.HoleDiameterAt, HydraulicFixtures.HoleSectionBottomDepths, 0.0),
                    HoleDepth = holeDepth,
                    HoleDiameterAt = HydraulicFixtures.HoleDiameterAt,
                    HoleSectionBottomDepths = HydraulicFixtures.HoleSectionBottomDepths,
                    VerticalDepthAt = HydraulicFixtures.VerticalDepthAt(),
                    SubModels = subModels,
                    Grid = HydraulicFixtures.Grid(timeStep),
                    Pump = Pump,
                    Outlet = new PressureBoundaryCondition(outletPressure),
                    Kinematics = State(0.0),
                    BitCheckValve = checkValve
                });
                System.InitializeSteadyState(massRate, 0.0);
                InitialMass = System.Network.Mass;
                InitialStringVolume = System.StringClosedVolumeInWell;
            }

            public Motion Motion { get; }
            public Lateral? LateralMotion { get; }
            public bool Drilling { get; }
            public DrillStringHydraulicGeometry StringGeometry { get; }
            public double[] References { get; private set; }
            public double InitialHoleDepth { get; }
            public double Shift { get; private set; }
            public MassRateBoundaryCondition Pump { get; }
            public CirculationSystem System { get; }
            public double InitialMass { get; }
            public double InitialStringVolume { get; }

            public MechanicalToHydraulic State(double time)
            {
                var (x, v, a) = Motion(time);
                double displacement = x - Shift;
                double bit = References[^1] + displacement;
                double hole = Drilling ? Math.Max(InitialHoleDepth, bit) : InitialHoleDepth;
                if (LateralMotion == null)
                    return MechanicalToHydraulic.Rigid(time, References, displacement, v, a, hole);
                var (spin, lateralX, lateralY) = LateralMotion(time);
                return MechanicalToHydraulic.Rigid(time, References, displacement, v, a, hole, angularVelocity: spin, lateralDisplacementX: lateralX, lateralDisplacementY: lateralY);
            }

            /// <summary>One outer step of <paramref name="duration"/>.</summary>
            public int Advance(double duration) => System.Advance(State(System.Network.Time + duration));

            /// <summary>The mechanics adds an element of <paramref name="length"/> at the top, as Solver.AddNewLumpedElement does.</summary>
            public void AddElement(double length)
            {
                // New top node at the old top reference; the others move down by the length
                var shifted = new double[References.Length + 1];
                shifted[0] = References[0];
                for (int k = 0; k < References.Length; k++)
                    shifted[k + 1] = References[k] + length;
                References = shifted;
                Shift += length;
                System.AddStringElement(State(System.Network.Time), length);
            }

            /// <summary>M − M⁰ − ∫(ṁ_pump + ṁ_outlet)dt − Σ ΔM_e [kg].</summary>
            public double InventoryResidual =>
                System.Network.Mass - InitialMass - System.PumpNode.CumulativeExternalMass - System.OutletNode.CumulativeExternalMass - System.EventMass;
        }

        [Test]
        public void StringAtRestKeepsItsState()
        {
            // Hydrostatic, then steady circulation: with the string at rest the moving geometry changes nothing
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            foreach (double massRate in new[] { 0.0, 30.0 })
            {
                var well = new MovingWell(models, massRate, AtRest);
                double spp = well.System.PumpNode.Pressure, bhp = well.System.BitOutletNode.Pressure, mid = well.System.AnnulusPressureAt(2000.0);
                for (int k = 0; k < 100; k++)
                    well.Advance(Step);
                TestContext.Out.WriteLine($"ṁ {massRate} kg/s: SPP {spp / 1e5:F4} → {well.System.PumpNode.Pressure / 1e5:F4} bar, BHP {bhp / 1e5:F4} → {well.System.BitOutletNode.Pressure / 1e5:F4} bar, annulus at 2000 m {mid / 1e5:F4} → {well.System.AnnulusPressureAt(2000.0) / 1e5:F4} bar, outlet {well.System.OutletNode.ExternalMassRate:G4} kg/s, residual {well.InventoryResidual:G4} kg, events {well.System.Events.Count}");
                Assert.Multiple(() =>
                {
                    Assert.That(well.System.Events, Is.Empty);
                    Assert.That(well.System.BitOutletNode.Pressure, Is.EqualTo(bhp).Within(2e-4 * bhp), "BHP");
                    Assert.That(well.System.PumpNode.Pressure, Is.EqualTo(spp).Within(2e-3 * spp), "SPP");
                    Assert.That(-well.System.OutletNode.ExternalMassRate, Is.EqualTo(massRate).Within(0.01 * massRate + 1e-3), "returns");
                    Assert.That(Math.Abs(well.InventoryResidual), Is.LessThan(1e-6 * well.InitialMass), "inventory");
                });
            }
        }

        [Test]
        public void StringAtRestCirculatesLikeTheStaticLayout()
        {
            // The wellbore grid of a moving string against the annulus of stage 3, both at rest and circulating
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            const double massRate = 30.0;
            var well = new MovingWell(models, massRate, AtRest);
            CirculationSystem reference = HydraulicFixtures.UTube(models, new MassRateBoundaryCondition(massRate), new PressureBoundaryCondition(HydraulicConventions.AtmosphericPressure));
            reference.InitializeSteadyState(massRate, 0.0);
            for (int k = 0; k < 100; k++)
            {
                well.Advance(Step);
                reference.Network.Advance(Step);
            }
            double depth = 3000.0;
            TestContext.Out.WriteLine($"SPP {well.System.PumpNode.Pressure / 1e5:F4} bar (static {reference.PumpNode.Pressure / 1e5:F4}), annulus at {depth} m {well.System.AnnulusPressureAt(depth) / 1e5:F4} bar (static {reference.AnnulusPressureAt(depth) / 1e5:F4}), N2 at {well.System.BottomholeNodeDepth:F1} m");
            Assert.Multiple(() =>
            {
                Assert.That(well.System.PumpNode.Pressure, Is.EqualTo(reference.PumpNode.Pressure).Within(0.005 * reference.PumpNode.Pressure), "SPP");
                Assert.That(well.System.AnnulusPressureAt(depth), Is.EqualTo(reference.AnnulusPressureAt(depth)).Within(0.002 * reference.AnnulusPressureAt(depth)), "annulus pressure");
            });
        }

        [TestCase(false)]
        [TestCase(true)]
        public void RunningInDisplacesTheClosedVolumeOfTheString(bool floatValve)
        {
            // Pumps off, the string run in at 0.5 m/s with its top 30 m above the outlet: the returns carry the
            // closed volume of the string that enters the well, ρ·v·A_closed at the outlet. The liquid column above
            // the outlet needs a back pressure to stay above atmospheric pressure at the top of the string.
            // The displacement happens where the closed area of the string changes (bit, BHA), so the returns
            // settle once the pressure waves have rung down: averaged over 40 to 60 s, on a coarser grid.
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            const double speed = 0.5, step = 0.02;
            var well = new MovingWell(models, 0.0, SmoothStart(speed, 1.0), topOfString: -30.0, checkValve: floatValve, outletPressure: BackPressure, timeStep: step);
            double returns = 0.0;
            const int steps = 3000, averaged = 1000;
            for (int k = 0; k < steps; k++)
            {
                well.Advance(step);
                if (k >= steps - averaged)
                    returns -= step * well.System.OutletNode.ExternalMassRate;
            }
            returns /= averaged * step;
            double density = well.System.OutletNode.Density;
            StringComponentSection atOutlet = well.StringGeometry.Components.First(c => c.TopDepth <= 0.0 && c.BottomDepth > 0.0);
            double expected = density * speed * atOutlet.DisplacementArea;
            // Mass displaced so far, for the scale of the inventory residual
            double displaced = density * (well.System.StringClosedVolumeInWell - well.InitialStringVolume);
            TestContext.Out.WriteLine($"float valve {floatValve}: returns {returns:F3} kg/s (ρ·v·A_closed {expected:F3} kg/s), displaced {displaced:F1} kg, returned {-well.System.OutletNode.CumulativeExternalMass:F1} kg, residual {well.InventoryResidual:F3} kg, bit crossings {well.System.Events.Count(e => e.Kind == RemappingEventKind.BitCrossing)}, BHP {well.System.BitOutletNode.Pressure / 1e5:F3} bar, bit Δp {(well.System.BitInletNode.Pressure - well.System.BitOutletNode.Pressure) / 1e5:F3} bar");
            Assert.Multiple(() =>
            {
                Assert.That(returns, Is.EqualTo(expected).Within(0.03 * expected), "returns");
                Assert.That(well.System.Events.Count(e => e.Kind == RemappingEventKind.BitCrossing), Is.GreaterThanOrEqualTo(1), "the bit crossed a grid point");
                // The scheme does not conserve the trapezoidal inventory exactly where waves cross area jumps (the
                // stage 3 layout shows the same drift in a pump start-up): bounded relative to the mass displaced
                Assert.That(Math.Abs(well.InventoryResidual), Is.LessThan(0.01 * displaced), "inventory");
            });
        }

        /// <summary>The wall friction at the velocity relative to the perimeter-weighted mean wall velocity, the rule used before.</summary>
        private sealed class MeanWallVelocityFriction(IWallFrictionModel friction) : IWallFrictionModel
        {
            public WallShearStresses Evaluate(in WallFrictionContext context)
            {
                double mean = (context.InnerDiameter * context.InnerWallVelocity + context.OuterDiameter * context.OuterWallVelocity) / (context.InnerDiameter + context.OuterDiameter);
                // The fluid sticks at that velocity too
                return friction.Evaluate(context with { BulkVelocity = context.BulkVelocity - mean, InnerWallVelocity = 0.0, OuterWallVelocity = 0.0 }) with { YieldVelocity = mean };
            }
        }

        [TestCase("yield-stress mud", 0.0, 0.5)]
        [TestCase("thin mud", 40.0, 1.0)]
        public void RunningInRaisesTheBottomHolePressureOfANonNewtonianMud(string mud, double massRate, double speed)
        {
            // A string with a float valve run in at a constant speed, pumps off or circulating. The surge is the rise of the
            // bottom-hole pressure from the steady state of the string at rest, averaged over 20 to 30 s
            IRheologyModel rheology = mud == "thin mud" ? new HerschelBulkleyRheology(0.5, 0.02, 0.8) : new HerschelBulkleyRheology(5.0, 0.3, 0.65);
            HydraulicSubModels newtonian = HydraulicFixtures.SubModels(0.02);
            const double step = 0.02;
            double Surge(IWallFrictionModel annulusFriction, double velocity)
            {
                var models = new HydraulicSubModels
                {
                    LiquidPvt = newtonian.LiquidPvt,
                    SoundSpeed = newtonian.SoundSpeed,
                    Rheology = new ConstantRheologyProvider(rheology),
                    PipeFriction = new GeneralizedNewtonianWallFriction(),
                    AnnulusFriction = annulusFriction,
                    Thermal = newtonian.Thermal
                };
                var well = new MovingWell(models, massRate, SmoothStart(velocity, 1.0), topOfString: -30.0, checkValve: true, outletPressure: BackPressure, timeStep: step);
                double initial = well.System.BitOutletNode.Pressure, mean = 0.0;
                const int steps = 1500, averaged = 500;
                for (int k = 0; k < steps; k++)
                {
                    well.Advance(step);
                    if (k >= steps - averaged)
                        mean += well.System.BitOutletNode.Pressure / averaged;
                }
                return mean - initial;
            }
            double still = Surge(new GeneralizedNewtonianWallFriction(), 0.0);
            double surge = Surge(new GeneralizedNewtonianWallFriction(), speed);
            double before = Surge(new MeanWallVelocityFriction(new GeneralizedNewtonianWallFriction()), speed);
            TestContext.Out.WriteLine($"{mud}, {massRate} kg/s, run in at {speed} m/s: surge {surge / 1e5:F3} bar, with the mean wall velocity {before / 1e5:F3} bar ({100.0 * (surge / before - 1.0):F1} %); string at rest {still / 1e5:F3} bar");
            Assert.Multiple(() =>
            {
                Assert.That(double.IsFinite(surge), "the hydraulics stays finite");
                Assert.That(Math.Abs(still), Is.LessThan(0.05 * surge), "no drift with the string at rest");
                Assert.That(surge, Is.GreaterThan(before), "more drag than at the mean wall velocity");
                Assert.That(surge, Is.LessThan(1.6 * before), "within the ratio of the wall friction");
            });
        }

        [TestCase(HydraulicRheologyModel.RobertsonStiff)]
        [TestCase(HydraulicRheologyModel.Quemada)]
        public void TheFittedLawsOfOneMudGiveTheSameCirculationAndSurge(HydraulicRheologyModel law)
        {
            // The whole well with the laws fitted to the flow curves of a Herschel–Bulkley mud: circulating at 40 kg/s, then
            // running in at 0.5 m/s. The pressures are those of the Herschel–Bulkley fit within the misfit of the laws
            HydraulicSubModels newtonian = HydraulicFixtures.SubModels(0.02);
            const double step = 0.02;
            (double Circulation, double Surge) Run(HydraulicRheologyModel fitted)
            {
                // With the laminar flow curve, which ApparentPowerLaw does not use
                var friction = new GeneralizedNewtonianWallFriction { Method = ConduitFrictionMethod.ReedPilehvari };
                var models = new HydraulicSubModels
                {
                    LiquidPvt = newtonian.LiquidPvt,
                    SoundSpeed = newtonian.SoundSpeed,
                    Rheology = RheologyProviderFromFits.FromFlowCurve(NonNewtonianFrictionTests.MudFlowCurve(), fitted),
                    PipeFriction = friction,
                    AnnulusFriction = friction,
                    Thermal = newtonian.Thermal
                };
                double BottomHolePressure(double massRate, double speed)
                {
                    var well = new MovingWell(models, massRate, SmoothStart(speed, 1.0), topOfString: -30.0, checkValve: true, outletPressure: BackPressure, timeStep: step);
                    double mean = 0.0;
                    const int steps = 1500, averaged = 500;
                    for (int k = 0; k < steps; k++)
                    {
                        well.Advance(step);
                        if (k >= steps - averaged)
                            mean += well.System.BitOutletNode.Pressure / averaged;
                    }
                    return mean;
                }
                double circulating = BottomHolePressure(40.0, 0.0);
                return (circulating, BottomHolePressure(40.0, 0.5) - circulating);
            }
            var expected = Run(HydraulicRheologyModel.HerschelBulkley);
            var actual = Run(law);
            TestContext.Out.WriteLine($"{law}: bottom-hole pressure circulating {actual.Circulation / 1e5:F2} bar, surge {actual.Surge / 1e5:F3} bar; Herschel–Bulkley {expected.Circulation / 1e5:F2} bar, {expected.Surge / 1e5:F3} bar");
            Assert.Multiple(() =>
            {
                Assert.That(expected.Surge, Is.GreaterThan(0.0));
                Assert.That(actual.Circulation, Is.EqualTo(expected.Circulation).Within(1).Percent);
                Assert.That(actual.Surge, Is.EqualTo(expected.Surge).Within(10).Percent);
            });
        }

        [Test]
        public void TrippingCycleReturnsThePit()
        {
            // Down 30 m and back up (at up to 1 m/s), then 40 s at rest: the bit crosses grid points both ways, and
            // the pit is back where it started. The well then rings in a slow U-tube mode (period about 20 s), so
            // the pit and the pressure are averaged over the last 20 s. The top of the string is closed (pumps
            // off): swab and the acceleration of the pipe lower its pressure, which a back pressure of 30 bar keeps
            // above the vapour pressure.
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            const double step = 0.02, distance = 30.0, leg = 60.0, rest = 40.0, averaged = 20.0;
            var well = new MovingWell(models, 0.0, DownAndUp(distance, leg), topOfString: -30.0, holeDepth: 4100.0, outletPressure: 3.0 * BackPressure, timeStep: step);
            const double depth = 3000.0;
            double initialPressure = well.System.AnnulusPressureAt(depth);
            int startPoint = well.System.BitGridPoint, deepest = startPoint;
            double separated = 0.0, pit = 0.0, pressure = 0.0;
            int steps = (int)Math.Round((2.0 * leg + rest) / step), last = (int)Math.Round(averaged / step);
            for (int k = 0; k < steps; k++)
            {
                well.Advance(step);
                deepest = Math.Max(deepest, well.System.BitGridPoint);
                separated = Math.Max(separated, well.System.Network.Branches.Sum(b => b.CavityVolume) + well.System.Network.Nodes.Sum(n => n.CavityVolume));
                if (k >= steps - last)
                {
                    pit += (-well.System.OutletNode.CumulativeExternalMass - well.System.PumpNode.CumulativeExternalMass) / last;
                    pressure += well.System.AnnulusPressureAt(depth) / last;
                }
            }
            double density = well.System.OutletNode.Density;
            pit /= density;
            // Volume the string displaces at the outlet on each leg
            StringComponentSection atOutlet = well.StringGeometry.Components.First(c => c.TopDepth <= 0.0 && c.BottomDepth > 0.0);
            double legVolume = distance * atOutlet.DisplacementArea;
            int crossings = well.System.Events.Count(e => e.Kind == RemappingEventKind.BitCrossing);
            TestContext.Out.WriteLine($"N2 from point {startPoint} to {deepest} and back to {well.System.BitGridPoint}; bit crossings {crossings} (Σ ΔM_e {well.System.EventMass:G4} kg); annulus at {depth} m {initialPressure / 1e5:F3} → {pressure / 1e5:F3} bar; pit {pit * 1000:F3} L (one leg displaces {legVolume * 1000:F1} L); residual {well.InventoryResidual:G4} kg; largest cavity {separated * 1000:F3} L");
            Assert.Multiple(() =>
            {
                Assert.That(deepest, Is.GreaterThan(startPoint), "the bit crossed grid points");
                Assert.That(crossings, Is.GreaterThanOrEqualTo(2), "down and up");
                Assert.That(Math.Abs(well.System.EventMass), Is.LessThan(1e-6 * well.InitialMass), "the bit crossings keep the inventory");
                Assert.That(separated, Is.EqualTo(0.0), "no column separation");
                Assert.That(Math.Abs(pit), Is.LessThan(0.02 * legVolume), "the pit is back where it started");
                Assert.That(pressure, Is.EqualTo(initialPressure).Within(0.3e5), "the annulus pressure is back");
                // The scheme does not conserve the trapezoidal inventory exactly where waves cross area jumps: bounded
                // relative to the mass displaced over both legs; the pit carries this residual once the well settles
                Assert.That(Math.Abs(well.InventoryResidual), Is.LessThan(0.01 * density * 2.0 * legVolume), "inventory");
            });
        }

        [Test]
        public void DrillingAppendsGridPointsBelowTheBit()
        {
            // Bit on bottom, drilling at 1 m/s (fast, to cross grid points in a short test) while circulating
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            var well = new MovingWell(models, 30.0, SmoothStart(1.0, 1.0), holeDepth: HydraulicFixtures.BitDepth, drilling: true);
            int points = well.System.WellboreDepth.Count;
            for (int k = 0; k < 4000; k++)
                well.Advance(Step);
            TestContext.Out.WriteLine($"bit {well.System.BitDepth:F2} m, last grid point {well.System.WellboreDepth[^1]:F2} m ({points} → {well.System.WellboreDepth.Count} points), N2 at {well.System.BottomholeNodeDepth:F2} m, open hole {(well.System.OpenHole == null ? "lumped" : "conduit")}, events {well.System.Events.Count}, residual {well.InventoryResidual:G4} kg, BHP {well.System.BitOutletNode.Pressure / 1e5:F3} bar");
            Assert.Multiple(() =>
            {
                Assert.That(well.System.WellboreDepth.Count, Is.GreaterThan(points));
                Assert.That(well.System.WellboreDepth[^1], Is.LessThanOrEqualTo(well.System.BitDepth + 1e-9));
                Assert.That(well.System.BitDepth - well.System.WellboreDepth[^1], Is.LessThan(well.System.WellboreDepth[^1] - well.System.WellboreDepth[^2] + 1e-9));
                Assert.That(well.System.OpenHole, Is.Null, "on bottom, the open hole is lumped");
                Assert.That(Math.Abs(well.InventoryResidual), Is.LessThan(1e-3 * well.System.PumpNode.CumulativeExternalMass), "inventory, against the mass pumped");
            });
        }

        [Test]
        public void NewStandLengthensTheTopOfTheString()
        {
            // The mechanics adds a 9.5 m element at the top while circulating
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            const double massRate = 30.0;
            var well = new MovingWell(models, massRate, AtRest, topOfString: -30.0);
            for (int k = 0; k < 20; k++)
                well.Advance(Step);
            double spp = well.System.PumpNode.Pressure, top = well.System.StringTopDepth, bhp = well.System.BitOutletNode.Pressure;
            ConduitBranch topConduit = well.System.StringPath[0].Branch!;
            // Steady pressure gradient at the top of the string (gravity less friction), which the new part continues
            double gradient = (topConduit.Pressure[1] - topConduit.Pressure[0]) / (topConduit.Abscissa[1] - topConduit.Abscissa[0]);
            well.AddElement(9.5);
            double sppAfter = well.System.PumpNode.Pressure;
            double fill = well.System.StringElementMass;
            for (int k = 0; k < 100; k++)
                well.Advance(Step);
            double density = well.System.PumpNode.Density;
            double head = density * Constants.GravitationalAcceleration * 9.5;
            TestContext.Out.WriteLine($"top {top:F2} → {well.System.StringTopDepth:F2} m, SPP {spp / 1e5:F4} → {sppAfter / 1e5:F4} → {well.System.PumpNode.Pressure / 1e5:F4} bar (ρ·g·L {head / 1e5:F4} bar, steady gradient × L {gradient * 9.5 / 1e5:F4} bar), fill {fill:F3} kg (ρ·A·L {density * topConduit.Area * 9.5:F3} kg), BHP {bhp / 1e5:F4} → {well.System.BitOutletNode.Pressure / 1e5:F4} bar, residual {well.InventoryResidual:G4} kg");
            Assert.Multiple(() =>
            {
                Assert.That(well.System.StringTopDepth, Is.EqualTo(top - 9.5).Within(1e-6));
                Assert.That(fill, Is.EqualTo(density * topConduit.Area * 9.5).Within(0.01 * density * topConduit.Area * 9.5), "the new stand is filled from the pit");
                Assert.That(spp - sppAfter, Is.EqualTo(gradient * 9.5).Within(0.01 * gradient * 9.5), "the pump is 9.5 m higher, at the steady gradient");
                Assert.That(spp - sppAfter, Is.LessThan(head), "friction takes part of the head");
                Assert.That(Math.Abs(well.System.PumpNode.Pressure - sppAfter), Is.LessThan(1e-3 * sppAfter), "no transient after the event");
                Assert.That(well.System.BitOutletNode.Pressure, Is.EqualTo(bhp).Within(1e-3 * bhp), "BHP");
                Assert.That(Math.Abs(well.InventoryResidual), Is.LessThan(1e-6 * well.InitialMass), "inventory");
            });
        }

        [Test]
        public void CheckValveStopsReverseFlow()
        {
            var orifice = new Orifice(HydraulicFixtures.BitTotalFlowArea);
            const double density = 1700.0;
            var valve = new CheckValve(orifice, density * orifice.Area * orifice.RegularizationVelocity);
            LumpedElementContext Context(double dp) => new() { Pressure1 = 2e7 + dp, Pressure2 = 2e7, Density = density, Temperature = 330.0 };
            double forward = valve.Evaluate(Context(5e5)).MassRate;
            double open = orifice.Evaluate(Context(5e5)).MassRate;
            double reverse = valve.Evaluate(Context(-5e5)).MassRate;
            double atZero = valve.Evaluate(Context(0.0)).MassRate;
            Assert.Multiple(() =>
            {
                Assert.That(forward, Is.EqualTo(open).Within(1e-9 * open), "forward: the nozzles alone");
                Assert.That(reverse, Is.LessThan(0.0));
                Assert.That(-reverse, Is.LessThan(1e-2 * open), "reverse: closed");
                Assert.That(Math.Abs(atZero), Is.LessThan(1e-12));
                // Δp(ṁ) increases through zero
                double previous = double.NegativeInfinity;
                for (double m = -2.0; m <= 2.0; m += 0.01)
                {
                    double loss = valve.PressureLoss(m, Context(0.0)).PressureLoss;
                    Assert.That(loss, Is.GreaterThan(previous));
                    previous = loss;
                }
            });
        }

        [Test]
        public void CaptureKeepsTheReferencesOfAddedElementsConsistent()
        {
            // The mechanics adds an element at the top; the captured reference positions still increase from the
            // top, are the same as before for the old nodes (shifted by the added length), and keep every MD
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.OneWay);
            var parameters = new SimulationParameters(configuration);
            var state = new State(in parameters);
            MechanicalToHydraulic before = MechanicalToHydraulic.Capture(state, parameters, 0.0);
            var (added, length) = parameters.AddNewElement();
            state.AddNewLumpedElement(added, length);
            MechanicalToHydraulic after = MechanicalToHydraulic.Capture(state, parameters, 0.0);
            int shift = after.NodeCount - before.NodeCount;
            Assert.Multiple(() =>
            {
                Assert.That(added, Is.GreaterThan(0));
                Assert.That(shift, Is.EqualTo(added));
                Assert.That(before.ReferenceDepth, Is.EqualTo(parameters.Drillstring.RelativeNodeDepth.Skip(shift).Select(r => r - length).ToArray()).Within(1e-9), "as built: RelativeNodeDepth");
                for (int k = 0; k < before.NodeCount; k++)
                {
                    Assert.That(after.ReferenceDepth[k + shift], Is.EqualTo(before.ReferenceDepth[k] + length).Within(1e-9));
                    Assert.That(after.MeasuredDepth[k + shift], Is.EqualTo(before.MeasuredDepth[k]).Within(1e-9));
                }
                Assert.That(after.ReferenceDepth[shift] - after.ReferenceDepth[0], Is.EqualTo(length).Within(1e-9), "the new element above the old top");
            });
        }

        [Test, Explicit, Category("Slow")]
        public void OneWayFollowsANewElementAddedByTheMechanics()
        {
            // The top drive runs the string in until the mechanics adds an element at the top (Solver.AddNewLumpedElement);
            // the hydraulics lengthens its top conduit and goes on without a failure
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.OneWay);
            var parameters = new SimulationParameters(configuration);
            var solver = new Solver(parameters, in configuration);
            HydraulicModel model = solver.Hydraulics!;
            double topElement = parameters.Drillstring.AxialElementLength[0];
            double top = model.Circulation.StringTopDepth;
            int steps = 0;
            Output output = null!;
            var watch = System.Diagnostics.Stopwatch.StartNew();
            while (!model.Circulation.Events.Any(e => e.Kind == RemappingEventKind.NewStringElement) && steps < 20000)
            {
                (_, output, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = 2.0, FlowRate = 0.0 });
                steps++;
                if (!output.SimulationHealthy || model.HasFailed)
                    break;
            }
            for (int k = 0; k < 100 && output.SimulationHealthy; k++)
                (_, output, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = 2.0, FlowRate = 0.0 });
            RemappingEvent? added = model.Circulation.Events.Where(e => e.Kind == RemappingEventKind.NewStringElement).Select(e => (RemappingEvent?)e).FirstOrDefault();
            TestContext.Out.WriteLine($"top element {topElement:F2} m; {steps} steps ({watch.Elapsed.TotalSeconds:F0} s); top of string {top:F2} → {model.Circulation.StringTopDepth:F2} m; event {added?.Time:F2} s, ΔM_e {added?.MassChange:F2} kg; new-element mass {model.Circulation.StringElementMass:F2} kg; pit {model.PitVolumeChange * 1000:F2} L; residual {model.InventoryResidual:F3} kg; failure {model.FailureMessage ?? "none"}; mechanics healthy {output.SimulationHealthy}");
            Assert.Multiple(() =>
            {
                Assert.That(output.SimulationHealthy);
                Assert.That(model.FailureMessage, Is.Null);
                Assert.That(added, Is.Not.Null, "the mechanics added an element");
                // The new element lies mostly below the outlet (the fixture's string top starts 25 m inside the
                // well), so its closed volume displaces more annulus mud than its interior holds: ΔM_e can be
                // negative. It is the only mass booked to the pit besides the boundary flows.
                Assert.That(model.Circulation.StringElementMass, Is.EqualTo(added!.Value.MassChange));
                Assert.That(Math.Abs(model.InventoryResidual), Is.LessThan(1e-3 * (Math.Abs(model.Circulation.OutletNode.CumulativeExternalMass) + Math.Abs(added.Value.MassChange))), "inventory");
            });
        }

        [TestCase(HydraulicAnnularCorrection.None)]
        [TestCase(HydraulicAnnularCorrection.EccentricityAndRotation)]
        public void OneWayLeavesTheMechanicsUnchanged(HydraulicAnnularCorrection correction)
        {
            // The same second with the hydraulics off and following the string, whose rotation and lateral position
            // also enter the annular friction when the correction of stage 7 is selected
            static SetPoints Schedule(int step) => new() { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = 0.0, FlowRate = step < 30 ? 0.0 : 0.03 };
            (Solver Solver, Output Output, State State) Run(HydraulicCouplingMode mode)
            {
                Configuration configuration = HydraulicFixtures.Configuration(mode);
                configuration.HydraulicAnnularCorrection = correction;
                var parameters = new SimulationParameters(configuration);
                var solver = new Solver(parameters, in configuration);
                State state = null!;
                Output output = null!;
                for (int k = 0; k < 100; k++)
                    (state, output, _) = solver.OuterStep(Schedule(k));
                return (solver, output, state);
            }
            var off = Run(HydraulicCouplingMode.Off);
            var oneWay = Run(HydraulicCouplingMode.OneWay);
            HydraulicModel model = oneWay.Solver.Hydraulics!;
            TestContext.Out.WriteLine($"OneWay, {correction}: t {model.Time:F3} s, SPP {model.TopOfStringPressure / 1e5:F3} bar, BHP {model.BottomholePressure / 1e5:F3} bar, flow in {model.FlowRateIn * 60000:F1} L/min, out {model.FlowRateOut * 60000:F1} L/min, residual {model.InventoryResidual:G4} kg, failure {model.FailureMessage ?? "none"}");
            foreach (string warning in model.Warnings)
                TestContext.Out.WriteLine(warning);
            Assert.Multiple(() =>
            {
                Assert.That(off.Output.SimulationHealthy && oneWay.Output.SimulationHealthy);
                Assert.That(model.FailureMessage, Is.Null);
                Assert.That(model.SubModels.AnnularCorrection, correction == HydraulicAnnularCorrection.None ? Is.InstanceOf<NoAnnularCorrection>() : Is.InstanceOf<EccentricityRotationCorrection>());
                Assert.That(model.Time, Is.EqualTo(100 * 0.01).Within(1e-9));
                Assert.That(model.Circulation.HasMovingString);
                Assert.That(oneWay.State.ZDisplacement.ToArray(), Is.EqualTo(off.State.ZDisplacement.ToArray()), "axial displacements");
                Assert.That(oneWay.State.AngularVelocity.ToArray(), Is.EqualTo(off.State.AngularVelocity.ToArray()), "angular velocities");
                Assert.That(oneWay.Output.TensionProfile.ToArray(), Is.EqualTo(off.Output.TensionProfile.ToArray()), "tension profile");
                Assert.That(Math.Abs(model.InventoryResidual), Is.LessThan(1e-6 * model.Mass), "inventory");
            });
        }
    }
}
