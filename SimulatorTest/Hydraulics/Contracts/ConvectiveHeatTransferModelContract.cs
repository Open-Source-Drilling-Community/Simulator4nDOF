using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>Contract of <see cref="IConvectiveHeatTransferModel"/> (stage 12).</summary>
    public abstract class ConvectiveHeatTransferModelContract
    {
        protected abstract IConvectiveHeatTransferModel CreateModel();

        private static readonly double[] Velocities = { 0.0, 1e-4, 0.01, 0.1, 0.3, 1.0, 3.0, 8.0 };

        private static readonly IRheologyModel[] Rheologies =
        {
            new NewtonianRheology(0.001),
            new NewtonianRheology(0.03),
            new PowerLawRheology(0.4, 0.6)
        };

        private static ConvectionContext Context(FlowGeometry geometry, double velocity, IRheologyModel rheology) => new()
        {
            Geometry = geometry,
            BulkVelocity = velocity,
            Density = 1300.0,
            OuterDiameter = geometry == FlowGeometry.Annulus ? 0.2159 : 0.1086,
            InnerDiameter = geometry == FlowGeometry.Annulus ? 0.127 : 0.0,
            Rheology = rheology,
            SpecificHeatCapacity = 2000.0,
            ThermalConductivity = 0.8
        };

        private static IEnumerable<(FlowGeometry Geometry, double Velocity, IRheologyModel Rheology)> Cases()
        {
            foreach (FlowGeometry geometry in new[] { FlowGeometry.Pipe, FlowGeometry.Annulus })
                foreach (double velocity in Velocities)
                    foreach (IRheologyModel rheology in Rheologies)
                        yield return (geometry, velocity, rheology);
        }

        [Test]
        public void CoefficientsArePositiveAndFiniteEvenAtRest()
        {
            IConvectiveHeatTransferModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (var (geometry, velocity, rheology) in Cases())
                {
                    (double inner, double outer) = model.FilmCoefficients(Context(geometry, velocity, rheology));
                    Assert.That(outer, Is.GreaterThan(0.0).And.LessThan(1e6), $"outer wall, {geometry}, u = {velocity}");
                    if (geometry == FlowGeometry.Annulus)
                        Assert.That(inner, Is.GreaterThan(0.0).And.LessThan(1e6), $"inner wall, {geometry}, u = {velocity}");
                }
            });
        }

        [Test]
        public void CoefficientsAreEvenInTheVelocity()
        {
            IConvectiveHeatTransferModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (var (geometry, velocity, rheology) in Cases())
                {
                    var forward = model.FilmCoefficients(Context(geometry, velocity, rheology));
                    var backward = model.FilmCoefficients(Context(geometry, -velocity, rheology));
                    Assert.That(backward.OuterWall, Is.EqualTo(forward.OuterWall), $"{geometry}, u = {velocity}");
                    Assert.That(backward.InnerWall, Is.EqualTo(forward.InnerWall), $"{geometry}, u = {velocity}");
                }
            });
        }

        [Test]
        public void CoefficientsAreContinuousInTheVelocity()
        {
            // Fine steps of the velocity from rest to 8 m/s, through the laminar, transitional and turbulent regimes: no
            // step of 0.1 % changes a coefficient by more than a few per cent (the transition to turbulence is steep but continuous)
            IConvectiveHeatTransferModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (FlowGeometry geometry in new[] { FlowGeometry.Pipe, FlowGeometry.Annulus })
                    foreach (IRheologyModel rheology in Rheologies)
                    {
                        var previous = model.FilmCoefficients(Context(geometry, 0.0, rheology));
                        for (double velocity = 0.002; velocity <= 8.0; velocity *= 1.001)
                        {
                            var current = model.FilmCoefficients(Context(geometry, velocity, rheology));
                            Assert.That(current.OuterWall, Is.EqualTo(previous.OuterWall).Within(0.05 * previous.OuterWall), $"{geometry}, u = {velocity}");
                            if (geometry == FlowGeometry.Annulus)
                                Assert.That(current.InnerWall, Is.EqualTo(previous.InnerWall).Within(0.05 * previous.InnerWall), $"{geometry}, u = {velocity}");
                            previous = current;
                        }
                    }
            });
        }
    }

    public class GnielinskiConvectionContract : ConvectiveHeatTransferModelContract
    {
        protected override IConvectiveHeatTransferModel CreateModel() => new GnielinskiConvection();
    }

    public class ConstantFilmCoefficientsContract : ConvectiveHeatTransferModelContract
    {
        protected override IConvectiveHeatTransferModel CreateModel() => new ConstantFilmCoefficients(800.0, 500.0);
    }
}
