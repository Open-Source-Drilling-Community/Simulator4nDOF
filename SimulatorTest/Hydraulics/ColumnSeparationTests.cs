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
    /// Column separation (discrete vapour cavity model). Not a stage of the plan, but needed as soon as the
    /// pumps stop in a well open to the atmosphere: the mud in the string keeps flowing out of the bit, the
    /// pressure at the closed top falls to the vapour pressure, and the column separates ("free fall").
    /// </summary>
    public class ColumnSeparationTests
    {
        private const double Atmospheric = HydraulicConventions.AtmosphericPressure;

        private static double TotalCavityVolume(CirculationSystem system) =>
            system.Network.Branches.Sum(b => b.CavityVolume) + system.Network.Nodes.Sum(n => n.CavityVolume);

        [Test]
        public void ClosedPipeDrainingThroughAValveSeparatesAndConservesMass()
        {
            // A horizontal pipe closed at the inlet, flowing into a reservoir at 1 bar, stops when its own
            // inertia empties the inlet region: the pressure there falls to the vapour pressure.
            const double length = 1000.0, c = 1200.0, p0 = 1.5e5, u0 = 1.0;
            var models = new HydraulicSubModels
            {
                LiquidPvt = new ConstantCompressibilityPvt(1000.0, p0, c),
                SoundSpeed = new PvtSoundSpeed(),
                Rheology = new ConstantRheologyProvider(new NewtonianRheology(1e-3)),
                PipeFriction = new NewtonianWallFriction(),
                AnnulusFriction = new NewtonianWallFriction(),
                Thermal = new UniformTemperature(300.0)
            };
            var branch = new ConduitBranch("pipe", ConduitGeometry.Pipe(FlowPath.Straight(length, 0.0, 0.0), 0.1, 4.6e-5), 100, models);
            branch.SetState(Enumerable.Repeat(p0, 101).ToArray(), Enumerable.Repeat(u0, 101).ToArray());
            double massRate = branch.Density[0] * branch.Area * u0;
            var inlet = new HydraulicNode("closed inlet", MassRateBoundaryCondition.Closure(massRate, 0.0, 0.0)).Connect(branch, FlowPathEnd.Inlet);
            var outlet = new HydraulicNode("reservoir", new PressureBoundaryCondition(p0)).Connect(branch, FlowPathEnd.Outlet);
            var network = new HydraulicNetwork(new[] { branch }, new[] { inlet, outlet }, 1.0);
            double initialMass = network.Mass;
            double largestCavity = 0.0, lowest = double.MaxValue;
            while (network.Time < 10.0)
            {
                network.Step(network.MaximumStableTimeStep());
                largestCavity = Math.Max(largestCavity, inlet.CavityVolume + branch.CavityVolume);
                lowest = Math.Min(lowest, inlet.Pressure);
            }
            double residual = network.Mass - initialMass - (inlet.CumulativeExternalMass + outlet.CumulativeExternalMass);
            TestContext.Out.WriteLine($"lowest inlet pressure {lowest:F1} Pa, largest cavity {largestCavity * 1000:F2} L, residual {residual:G3} kg of {initialMass:F0} kg");
            Assert.Multiple(() =>
            {
                Assert.That(lowest, Is.EqualTo(models.VapourPressure).Within(1e-9), "the pressure stops at the vapour pressure");
                Assert.That(largestCavity, Is.GreaterThan(0.0), "the column separates");
                Assert.That(Math.Abs(residual), Is.LessThan(1e-5 * initialMass), "liquid mass, cavities included, is conserved");
            });
        }

        [Test]
        public void MudFreeFallsAfterThePumpsStopAndRefillsWhenTheyRestart()
        {
            const double flowRate = 0.025;
            HydraulicSubModels models = HydraulicFixtures.SubModels(0.02);
            double massRate = HydraulicConventions.MassRateFromSuctionFlowRate(flowRate, models.LiquidPvt, HydraulicFixtures.SurfaceTemperature);
            // Circulating, pumps off at 10 s over 2 s, on again at 90 s over 2 s
            var pump = new MassRateBoundaryCondition(t =>
                t < 10.0 ? massRate :
                t < 12.0 ? massRate * (12.0 - t) / 2.0 :
                t < 90.0 ? 0.0 :
                massRate * Math.Min(1.0, (t - 90.0) / 2.0));
            // Minutes of slow physics: a step of 0.02 s, the grid scaling with it
            CirculationSystem system = HydraulicFixtures.UTube(models, pump, new PressureBoundaryCondition(Atmospheric), timeStep: 0.02);
            system.InitializeSteadyState(massRate, 0.0);
            double initialMass = system.Network.Mass;
            double circulatingSpp = system.PumpNode.Pressure;
            double largestCavity = 0.0, cavityBeforeRestart = double.NaN, refilledAt = double.NaN;
            double lowestSpp = double.MaxValue;
            while (system.Network.Time < 150.0)
            {
                system.Network.Advance(0.02);
                double time = system.Network.Time;
                if (time > 12.0 && time < 90.0)
                {
                    lowestSpp = Math.Min(lowestSpp, system.PumpNode.Pressure);
                    largestCavity = Math.Max(largestCavity, TotalCavityVolume(system));
                }
                if (double.IsNaN(cavityBeforeRestart) && time >= 89.98)
                    cavityBeforeRestart = TotalCavityVolume(system);
                if (time > 90.0 && double.IsNaN(refilledAt) && TotalCavityVolume(system) == 0.0)
                    refilledAt = time;
            }
            double residual = system.Network.Mass - initialMass - (system.PumpNode.CumulativeExternalMass + system.OutletNode.CumulativeExternalMass);
            TestContext.Out.WriteLine($"SPP circulating {circulatingSpp / 1e5:F2} bar, lowest after the stop {lowestSpp:F0} Pa abs; largest separated volume {largestCavity * 1000:F1} L, {cavityBeforeRestart * 1000:F2} L left before the restart; refilled {refilledAt - 90.0:F2} s after the restart; SPP after 150 s {system.PumpNode.Pressure / 1e5:F2} bar; residual {residual:G3} kg");
            Assert.Multiple(() =>
            {
                // With the same mud in the string and the annulus the static U-tube balances with the string top
                // at atmospheric pressure, so the separation is the overshoot of the falling column: it forms, then
                // refills as the U-tube settles.
                Assert.That(lowestSpp, Is.EqualTo(models.VapourPressure).Within(1.0), "the SPP falls to the vapour pressure: the column separates at the top");
                Assert.That(largestCavity, Is.GreaterThan(1e-3), "the mud free-falls: more than a litre separates");
                Assert.That(cavityBeforeRestart, Is.LessThan(largestCavity), "the separated volume refills as the U-tube settles");
                Assert.That(refilledAt - 90.0, Is.LessThan(10.0), "the restarted pump refills what is left");
                Assert.That(system.PumpNode.Pressure, Is.EqualTo(circulatingSpp).Within(0.01 * circulatingSpp), "circulation recovers");
                Assert.That(Math.Abs(residual), Is.LessThan(Math.Min(1.7, 1e-5 * initialMass)), "liquid inventory, cavities included, is conserved");
            });
        }
    }
}
