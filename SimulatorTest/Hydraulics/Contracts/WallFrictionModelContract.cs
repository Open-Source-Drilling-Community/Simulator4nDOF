using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using ConduitFrictionMethod = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFrictionMethod;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>Contract of <see cref="IWallFrictionModel"/>, for a pipe and an annulus.</summary>
    public abstract class WallFrictionModelContract
    {
        protected abstract IWallFrictionModel CreateModel();

        /// <summary>Rheology used in the contexts; Newtonian unless a fixture needs another one.</summary>
        protected virtual IRheologyModel Rheology => new NewtonianRheology(0.02);

        private WallFrictionContext Context(FlowGeometry geometry, double bulkVelocity, double innerWallVelocity = 0.0, double outerWallVelocity = 0.0) => new()
        {
            Geometry = geometry,
            BulkVelocity = bulkVelocity,
            InnerWallVelocity = innerWallVelocity,
            OuterWallVelocity = outerWallVelocity,
            Density = 1400.0,
            OuterDiameter = geometry == FlowGeometry.Pipe ? 0.1086 : 0.2159,
            InnerDiameter = geometry == FlowGeometry.Pipe ? 0.0 : 0.127,
            Roughness = 4.6e-5,
            Rheology = Rheology
        };

        private static readonly FlowGeometry[] Geometries = { FlowGeometry.Pipe, FlowGeometry.Annulus };

        /// <summary>Bulk velocities from 1e-4 to 10 m/s, logarithmically spaced, across all regimes.</summary>
        private static double[] Speeds() => Enumerable.Range(0, 101).Select(i => Math.Pow(10.0, -4.0 + 0.05 * i)).ToArray();

        [Test]
        public void StressesChangeSignWhenAllVelocitiesChangeSign()
        {
            IWallFrictionModel model = CreateModel();
            var cases = new (double Bulk, double Inner, double Outer)[] { (0.5, 0.0, 0.0), (2.0, 0.3, 0.0), (-1.0, 0.5, 0.0), (3.0, 0.0, 1.0), (0.01, -0.2, 0.0) };
            Assert.Multiple(() =>
            {
                foreach (FlowGeometry geometry in Geometries)
                    foreach (var (bulk, inner, outer) in cases)
                    {
                        WallShearStresses forward = model.Evaluate(Context(geometry, bulk, inner, outer));
                        WallShearStresses reverse = model.Evaluate(Context(geometry, -bulk, -inner, -outer));
                        Assert.That(reverse.InnerWall, Is.EqualTo(-forward.InnerWall).Within(1e-12 + 1e-12 * Math.Abs(forward.InnerWall)), $"{geometry}, inner wall");
                        Assert.That(reverse.OuterWall, Is.EqualTo(-forward.OuterWall).Within(1e-12 + 1e-12 * Math.Abs(forward.OuterWall)), $"{geometry}, outer wall");
                    }
            });
        }

        [Test]
        public void NoStressWhenTheWallsMoveWithTheFluid()
        {
            IWallFrictionModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (FlowGeometry geometry in Geometries)
                    foreach (double u in new[] { -2.0, 0.0, 0.1, 1.5 })
                    {
                        WallShearStresses stresses = model.Evaluate(Context(geometry, u, u, u));
                        Assert.That(stresses.InnerWall, Is.EqualTo(0.0).Within(1e-9), $"{geometry}, u = {u}");
                        Assert.That(stresses.OuterWall, Is.EqualTo(0.0).Within(1e-9), $"{geometry}, u = {u}");
                    }
            });
        }

        [Test]
        public void StationaryWallsOpposeTheFlowWithANonDecreasingStress()
        {
            IWallFrictionModel model = CreateModel();
            double[] speeds = Speeds();
            Assert.Multiple(() =>
            {
                foreach (FlowGeometry geometry in Geometries)
                {
                    WallShearStresses previous = model.Evaluate(Context(geometry, 0.0));
                    foreach (double u in speeds)
                    {
                        WallShearStresses current = model.Evaluate(Context(geometry, u));
                        Assert.That(current.OuterWall, Is.GreaterThanOrEqualTo(previous.OuterWall), $"{geometry}, outer wall at u = {u:G4}");
                        Assert.That(current.InnerWall, Is.GreaterThanOrEqualTo(previous.InnerWall), $"{geometry}, inner wall at u = {u:G4}");
                        previous = current;
                    }
                }
            });
        }

        [Test]
        public void StressesAreContinuousInTheBulkVelocity()
        {
            IWallFrictionModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (FlowGeometry geometry in Geometries)
                    foreach (double u in Speeds())
                    {
                        WallShearStresses here = model.Evaluate(Context(geometry, u));
                        WallShearStresses nudged = model.Evaluate(Context(geometry, u * (1.0 + 1e-7)));
                        Assert.That(nudged.OuterWall, Is.EqualTo(here.OuterWall).Within(1e-5 * Math.Abs(here.OuterWall) + 1e-12), $"{geometry}, outer wall at u = {u:G4}");
                        Assert.That(nudged.InnerWall, Is.EqualTo(here.InnerWall).Within(1e-5 * Math.Abs(here.InnerWall) + 1e-12), $"{geometry}, inner wall at u = {u:G4}");
                    }
            });
        }
    }

    public class FrictionlessWallContract : WallFrictionModelContract
    {
        protected override IWallFrictionModel CreateModel() => new FrictionlessWall();
    }

    public class NewtonianWallFrictionContract : WallFrictionModelContract
    {
        protected override IWallFrictionModel CreateModel() => new NewtonianWallFriction();
    }

    /// <summary><see cref="GeneralizedNewtonianWallFriction"/> with each rheology it accepts and each friction method.</summary>
    [TestFixture("Newtonian", ConduitFrictionMethod.ReedPilehvari)]
    [TestFixture("Bingham", ConduitFrictionMethod.ReedPilehvari)]
    [TestFixture("PowerLaw", ConduitFrictionMethod.ReedPilehvari)]
    [TestFixture("HerschelBulkley", ConduitFrictionMethod.ReedPilehvari)]
    [TestFixture("Quemada", ConduitFrictionMethod.ReedPilehvari)]
    [TestFixture("RobertsonStiff", ConduitFrictionMethod.ReedPilehvari)]
    [TestFixture("Fits", ConduitFrictionMethod.ReedPilehvari)]
    [TestFixture("Newtonian", ConduitFrictionMethod.HydraulicDiameter)]
    [TestFixture("Bingham", ConduitFrictionMethod.HydraulicDiameter)]
    [TestFixture("PowerLaw", ConduitFrictionMethod.HydraulicDiameter)]
    [TestFixture("HerschelBulkley", ConduitFrictionMethod.HydraulicDiameter)]
    [TestFixture("Quemada", ConduitFrictionMethod.HydraulicDiameter)]
    [TestFixture("RobertsonStiff", ConduitFrictionMethod.HydraulicDiameter)]
    [TestFixture("Fits", ConduitFrictionMethod.HydraulicDiameter)]
    [TestFixture("Newtonian", ConduitFrictionMethod.ApparentPowerLaw)]
    [TestFixture("Bingham", ConduitFrictionMethod.ApparentPowerLaw)]
    [TestFixture("PowerLaw", ConduitFrictionMethod.ApparentPowerLaw)]
    [TestFixture("HerschelBulkley", ConduitFrictionMethod.ApparentPowerLaw)]
    [TestFixture("Quemada", ConduitFrictionMethod.ApparentPowerLaw)]
    [TestFixture("RobertsonStiff", ConduitFrictionMethod.ApparentPowerLaw)]
    [TestFixture("Fits", ConduitFrictionMethod.ApparentPowerLaw)]
    public class GeneralizedNewtonianWallFrictionContract : WallFrictionModelContract
    {
        private readonly IRheologyModel rheology;
        private readonly ConduitFrictionMethod method;

        public GeneralizedNewtonianWallFrictionContract(string rheologyName, ConduitFrictionMethod method)
        {
            this.method = method;
            rheology = rheologyName switch
            {
                "Newtonian" => new NewtonianRheology(0.02),
                "Bingham" => new BinghamRheology(8.0, 0.025),
                "PowerLaw" => new PowerLawRheology(0.5, 0.55),
                "HerschelBulkley" => new HerschelBulkleyRheology(5.0, 0.3, 0.65),
                "Quemada" => new QuemadaRheology(0.01, 20.0, 0.8, 0.2),
                "RobertsonStiff" => new RobertsonStiffRheology(0.4, 0.55, 30.0),
                _ => NonNewtonianFrictionTests.MudFits().At(2e7, 330.0)
            };
        }

        protected override IRheologyModel Rheology => rheology;

        protected override IWallFrictionModel CreateModel() => new GeneralizedNewtonianWallFriction { Method = method };
    }
}
