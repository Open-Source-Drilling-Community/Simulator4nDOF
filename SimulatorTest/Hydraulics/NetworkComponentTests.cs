using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using Configuration = NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.Configuration;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 10 of the integration plan: network components as lumped elements, boundary nodes and links. One test per
    /// component, and a mass balance of the network with all of them.
    /// </summary>
    [TestFixture]
    public class NetworkComponentTests
    {
        private const double FlowRate = 0.02;

        private static HydraulicModel Model(double flowRate, Action<Configuration>? configure = null)
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled, flowRate);
            configure?.Invoke(configuration);
            var parameters = new SimulationParameters(configuration);
            return new HydraulicModel(configuration, parameters.Trajectory, parameters.Wellbore);
        }

        private static void Run(HydraulicModel model, double duration)
        {
            for (int k = 0; k < (int)Math.Round(duration / 0.01); k++)
                model.Advance(0.01);
            Assert.That(model.FailureMessage, Is.Null);
        }

        [Test]
        public void FloatValveOpensAtItsCrackingPressure()
        {
            // Below p_c the valve passes less than its regularisation rate; above it, the flow of the nozzles under the
            // pressure difference in excess of p_c; reverse flow stays blocked
            var orifice = new Orifice(HydraulicFixtures.BitTotalFlowArea);
            const double density = 1700.0, cracking = 5e5;
            double closing = density * orifice.Area * orifice.RegularizationVelocity;
            var valve = new CheckValve(orifice, closing, CheckValve.DefaultReverseResistanceFactor, cracking);
            LumpedElementContext Context(double difference) => new() { Pressure1 = 3e7 + difference, Pressure2 = 3e7, Density = density, Temperature = 330.0 };
            double below = valve.Evaluate(Context(0.8 * cracking)).MassRate;
            double above = valve.Evaluate(Context(cracking + 1e6)).MassRate;
            double nozzles = orifice.Evaluate(Context(1e6)).MassRate;
            double reverse = valve.Evaluate(Context(-1e6)).MassRate;
            TestContext.Out.WriteLine($"ṁ at 0.8·p_c {below:G3} kg/s (ṁ_s {closing:G3}); at p_c + 10 bar {above:F3} kg/s (nozzles at 10 bar {nozzles:F3}); reverse at 10 bar {reverse:G3} kg/s");
            Assert.Multiple(() =>
            {
                Assert.That(below, Is.GreaterThan(0.0).And.LessThan(closing), "closed below the cracking pressure");
                Assert.That(above, Is.EqualTo(nozzles).Within(1e-9 * nozzles), "open above it: the nozzles see Δp − p_c");
                Assert.That(Math.Abs(reverse), Is.LessThan(1e-3 * nozzles), "reverse flow blocked");
                LumpedElementFlow flow = valve.Evaluate(Context(cracking + 1e6));
                double h = 10.0;
                double numerical = (valve.Evaluate(Context(cracking + 1e6 + h)).MassRate - valve.Evaluate(Context(cracking + 1e6 - h)).MassRate) / (2.0 * h);
                Assert.That(flow.MassRateDerivativePressure1, Is.EqualTo(numerical).Within(1e-5 * numerical), "∂ṁ/∂p₁ when open");
            });
        }

        [Test]
        public void FloatValveCrackingPressureAddsToTheCirculatingPressure()
        {
            HydraulicModel open = Model(FlowRate, configuration => configuration.HydraulicBitFloatValve = true);
            HydraulicModel cracking = Model(FlowRate, configuration =>
            {
                configuration.HydraulicBitFloatValve = true;
                configuration.HydraulicFloatValveCrackingPressure = 1e6;
            });
            Run(open, 1.0);
            Run(cracking, 1.0);
            // The bit carries the cracking pressure; the SPP a little less, as the mud in the string, compressed by it, weighs
            // more (0.27 bar for 10 bar when written)
            double rise = cracking.TopOfStringPressure - open.TopOfStringPressure;
            double bitRise = cracking.BitPressureDrop - open.BitPressureDrop;
            TestContext.Out.WriteLine($"SPP {open.TopOfStringPressure / 1e5:F3} → {cracking.TopOfStringPressure / 1e5:F3} bar, bit Δp {open.BitPressureDrop / 1e5:F3} → {cracking.BitPressureDrop / 1e5:F3} bar, BHP {open.BottomholePressure / 1e5:F3} → {cracking.BottomholePressure / 1e5:F3} bar");
            Assert.Multiple(() =>
            {
                Assert.That(bitRise, Is.EqualTo(1e6).Within(2e3), "the bit carries the cracking pressure");
                Assert.That(rise, Is.LessThan(bitRise).And.GreaterThan(0.95 * bitRise), "and the SPP, less the added weight of the mud in the string");
                Assert.That(cracking.BottomholePressure, Is.EqualTo(open.BottomholePressure).Within(1e2), "BHP");
            });
        }

        [Test]
        public void SurfaceLinesAddTheirLossBetweenThePumpAndTheString()
        {
            // Δp = C·Q² between the standpipe and the top of the string; the string itself is unchanged
            const double constant = 2e9;
            HydraulicModel without = Model(FlowRate);
            HydraulicModel with = Model(FlowRate, configuration =>
            {
                configuration.HydraulicSurfaceLineConstant = constant;
                configuration.HydraulicSurfaceLineVolume = 0.2;
            });
            Run(without, 1.0);
            Run(with, 1.0);
            HydraulicLink line = with.Circulation.SurfaceLineLink!;
            double q = line.MassRate / with.Circulation.PumpNode.Density;
            double loss = with.StandpipePressure - with.TopOfStringPressure;
            TestContext.Out.WriteLine($"standpipe {with.StandpipePressure / 1e5:F3} bar, top of string {with.TopOfStringPressure / 1e5:F3} bar (without lines {without.TopOfStringPressure / 1e5:F3}), C·Q² {constant * q * q / 1e5:F3} bar, residual {with.InventoryResidual:G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(loss, Is.EqualTo(constant * q * q).Within(0.005 * loss), "C·Q²");
                Assert.That(with.TopOfStringPressure, Is.EqualTo(without.TopOfStringPressure).Within(1e3), "top of the string");
                Assert.That(without.StandpipePressure, Is.EqualTo(without.TopOfStringPressure), "without lines the pump is at the top of the string");
                Assert.That(Math.Abs(with.InventoryResidual), Is.LessThan(1e-3), "inventory [kg]");
            });
        }

        [Test]
        public void MpdChokeHoldsBackPressureWithTheBackPressurePump()
        {
            // Pumps off, the back-pressure pump circulates 5 L/s through the choke: the annulus outlet sits above the outlet
            // pressure by the choke's orifice law, and the BHP with it.
            const double area = 1.5e-4, bpp = 0.005;
            HydraulicModel open = Model(0.0);
            HydraulicModel choked = Model(0.0, configuration =>
            {
                configuration.HydraulicChokeArea = area;
                configuration.HydraulicBackPressurePumpRate = bpp;
            });
            Run(open, 1.0);
            Run(choked, 1.0);
            double outlet = choked.Circulation.OutletNode.Pressure;
            double density = 0.5 * (choked.Circulation.AnnulusOutletNode.Density + choked.Circulation.OutletNode.Density);
            double massRate = choked.Circulation.ChokeLink!.MassRate;
            double expected = Math.Pow(massRate / (Orifice.DefaultDischargeCoefficient * area), 2) / (2.0 * density);
            double backPressure = choked.AnnulusOutletPressure - outlet;
            TestContext.Out.WriteLine($"back pressure {backPressure / 1e5:F3} bar (orifice law {expected / 1e5:F3}), BHP {open.BottomholePressure / 1e5:F3} → {choked.BottomholePressure / 1e5:F3} bar, returns {choked.FlowRateOut * 1e3:F4} L/s, BPP {choked.BackPressurePumpRate * 1e3:F3} L/s");
            Assert.Multiple(() =>
            {
                Assert.That(backPressure, Is.EqualTo(expected).Within(0.01 * expected), "choke law");
                // The BHP rises a little more than the back pressure, as the mud in the annulus, compressed by it, weighs more
                // (0.24 bar for 10.7 bar when written)
                Assert.That(choked.BottomholePressure - open.BottomholePressure, Is.GreaterThan(backPressure).And.LessThan(1.05 * backPressure), "the BHP carries the back pressure");
                Assert.That(Math.Abs(choked.FlowRateOut), Is.LessThan(1e-5), "no returns from the well [m³/s]");
                Assert.That(choked.BackPressurePumpRate, Is.EqualTo(bpp).Within(1e-9));
            });
            // Closing the choke to half its area: the back pressure rises at once, then on as the back-pressure pump
            // compresses the annulus (towards four times the first, over tens of seconds), and the choke follows its law
            // at the new area all along
            choked.Choke!.Area = 0.5 * area;
            Run(choked, 1.0);
            double closed = choked.AnnulusOutletPressure - choked.Circulation.OutletNode.Pressure;
            double closedDensity = 0.5 * (choked.Circulation.AnnulusOutletNode.Density + choked.Circulation.OutletNode.Density);
            double closedMassRate = choked.Circulation.ChokeLink!.MassRate;
            double closedExpected = Math.Pow(closedMassRate / (Orifice.DefaultDischargeCoefficient * 0.5 * area), 2) / (2.0 * closedDensity);
            TestContext.Out.WriteLine($"half the area after 1 s: back pressure {closed / 1e5:F3} bar (orifice law {closedExpected / 1e5:F3}), choke {closedMassRate:F3} kg/s, residual {choked.InventoryResidual:G3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(closed, Is.EqualTo(closedExpected).Within(0.01 * closedExpected), "choke law at half the area");
                Assert.That(closed, Is.GreaterThan(backPressure).And.LessThan(4.0 * backPressure), "on its way to four times the back pressure");
            });
        }

        [Test]
        public void BearingLeakBypassesTheNozzles()
        {
            // A motor at the no-load speed of the flow with a bearing leak: the leak and the nozzles share the flow in the
            // ratio of their areas (both orifices under the same pressure difference)
            const double leakArea = 5e-5;
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            DrillStringHydraulicGeometry drillString = HydraulicFixtures.StringGeometry();
            var mechanics = new MudMotor();
            MotorCharacteristics law = MotorCharacteristics.FromTorqueCurve(mechanics.V_motor, mechanics.omega0_motor, mechanics.T_max_motor, mechanics.alpha_motor);
            double density = models.LiquidPvt.Density(1e5, HydraulicFixtures.SurfaceTemperature);
            double massRate = density * FlowRate;
            CirculationSystem system = CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = drillString,
                Annulus = AnnulusHydraulicGeometry.Build(drillString, HydraulicFixtures.HoleDiameterAt, HydraulicFixtures.HoleSectionBottomDepths, 0.0),
                HoleDepth = HydraulicFixtures.HoleDepth,
                HoleDiameterAt = HydraulicFixtures.HoleDiameterAt,
                VerticalDepthAt = HydraulicFixtures.VerticalDepthAt(),
                SubModels = models,
                Grid = HydraulicFixtures.Grid(),
                Pump = new MassRateBoundaryCondition(massRate),
                Outlet = new PressureBoundaryCondition(1e5),
                Motor = law,
                MotorBearingLeakArea = leakArea
            });
            // The no-load speed is that of the flow at the bit, where the mud is lighter than at surface (by 1.7 % here, which
            // the stiff motor would take up with a leakage under 23 bar): turn the rotor faster by the leakage until none is left
            system.Motor!.RelativeSpeed = FlowRate / law.Displacement;
            for (int pass = 0; pass < 3; pass++)
            {
                system.InitializeSteadyState(massRate, 0.0);
                system.Motor.RelativeSpeed += law.Leakage(system.MotorPressureDrop).Flow / law.Displacement;
            }
            system.InitializeSteadyState(massRate, 0.0);
            system.Network.Advance(1.0);
            double total = system.BitLink.MassRate;
            double nozzles = system.BitNozzleMassRate;
            double share = drillString.BitTotalFlowArea / (drillString.BitTotalFlowArea + leakArea);
            TestContext.Out.WriteLine($"through the motor {total:F3} kg/s, nozzles {nozzles:F3} kg/s ({nozzles / total:F4}, area share {share:F4}), motor Δp {system.MotorPressureDrop / 1e5:F3} bar");
            Assert.Multiple(() =>
            {
                Assert.That(nozzles / total, Is.EqualTo(share).Within(1e-4), "the nozzles take their share of the flow");
                Assert.That(Math.Abs(system.MotorPressureDrop), Is.LessThan(0.05 * law.ReferencePressureDrop), "no load");
            });
        }

        [Test]
        public void NetworkWithAllComponentsConservesMass()
        {
            // Float valve with a cracking pressure, surface lines, MPD choke and back-pressure pump through a pump start, a
            // ramp of the back-pressure pump and a choke change: the mass in the network changes by what the boundaries let
            // in and out. The network without them misses that balance by about 1e-3 of the mass pumped in a pump start (the
            // time integration of the compressed mud, before stage 10), more with the pressure the choke adds; the components
            // add no loss of their own (the steady tests above balance to a gram)
            HydraulicModel plain = Model(0.0, configuration => configuration.HydraulicPumpRampTime = 2.0);
            HydraulicModel model = Model(0.0, configuration =>
            {
                configuration.HydraulicBitFloatValve = true;
                configuration.HydraulicFloatValveCrackingPressure = 5e5;
                configuration.HydraulicSurfaceLineConstant = 2e9;
                configuration.HydraulicSurfaceLineVolume = 0.2;
                configuration.HydraulicChokeArea = 2e-4;
                configuration.HydraulicBackPressurePumpRate = 0.005;
                configuration.HydraulicPumpRampTime = 2.0;
            });
            model.SetBoundaryConditions(FlowRate, 0.0);
            plain.SetBoundaryConditions(FlowRate, 0.0);
            Run(model, 5.0);
            Run(plain, 5.0);
            model.SetBackPressurePumpRate(0.0);
            model.Choke!.Area = 1e-4;
            Run(model, 10.0);
            Run(plain, 10.0);
            double pumped = model.Circulation.PumpNode.CumulativeExternalMass + model.Circulation.BackPressurePumpNode!.CumulativeExternalMass;
            TestContext.Out.WriteLine($"after 15 s: SPP {model.StandpipePressure / 1e5:F2} bar, back pressure {(model.AnnulusOutletPressure - model.Circulation.OutletNode.Pressure) / 1e5:F2} bar, returns {model.FlowRateOut * 1e3:F2} L/s, pumped {pumped:F1} kg, pit {model.PitVolumeChange * 1e3:F2} L, residual {model.InventoryResidual:G3} kg (without the components {plain.InventoryResidual:G3} kg)");
            Assert.That(Math.Abs(model.InventoryResidual - plain.InventoryResidual), Is.LessThan(1e-3 * pumped), "inventory, against that of the network without the components");
        }

        [Test]
        public void TwoWayRunsWithTheComponentsAroundTheMovingString()
        {
            // The moving wellbore of modes OneWay and TwoWay with the MPD choke, the back-pressure pump, the surface lines
            // and the mud motor with its bearing leak. The inventory is compared with that of the same run with the motor
            // alone, which has a residual of its own (the time integration of the moving wellbore, before stage 10)
            (Output output, HydraulicModel model) Run(bool components)
            {
                Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.TwoWay, FlowRate);
                configuration.UseMudMotor = true;
                if (components)
                {
                    configuration.MudMotorBearingLeakArea = 5e-5;
                    configuration.HydraulicSurfaceLineConstant = 2e9;
                    configuration.HydraulicChokeArea = 6e-4;
                    configuration.HydraulicBackPressurePumpRate = 0.005;
                    configuration.HydraulicBitFloatValve = true;
                    configuration.HydraulicFloatValveCrackingPressure = 3e5;
                }
                var parameters = new SimulationParameters(configuration);
                var solver = new Solver(parameters, in configuration);
                Output last = null!;
                for (int k = 0; k < 100; k++)
                    (_, last, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 10.0, FlowRate = FlowRate });
                return (last, solver.Hydraulics!);
            }
            (Output output, HydraulicModel model) = Run(true);
            HydraulicModel motorAlone = Run(false).model;
            TestContext.Out.WriteLine($"SPP {model.StandpipePressure / 1e5:F2} bar, top of string {model.TopOfStringPressure / 1e5:F2} bar, back pressure {(model.AnnulusOutletPressure - model.Circulation.OutletNode.Pressure) / 1e5:F2} bar, motor Δp {model.MotorPressureDrop / 1e5:F2} bar, residual {model.InventoryResidual:G3} kg (motor alone {motorAlone.InventoryResidual:G3} kg)");
            Assert.Multiple(() =>
            {
                Assert.That(output.SimulationHealthy);
                Assert.That(model.FailureMessage, Is.Null);
                Assert.That(model.AnnulusOutletPressure - model.Circulation.OutletNode.Pressure, Is.GreaterThan(1e5), "the choke holds back pressure");
                Assert.That(Math.Abs(model.InventoryResidual - motorAlone.InventoryResidual), Is.LessThan(1e-4 * model.Circulation.PumpNode.CumulativeExternalMass), "inventory, against that of the motor alone");
            });
        }
    }
}
