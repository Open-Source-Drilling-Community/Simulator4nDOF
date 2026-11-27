using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>Contract of <see cref="IThermalModel"/>.</summary>
    public abstract class ThermalModelContract
    {
        protected abstract IThermalModel CreateModel();

        private static readonly double[] VerticalDepths = { 0.0, 500.0, 2500.0, 6000.0 };
        private static readonly double[] Gradients = { -1.0, -0.3, 0.0, 0.7, 1.0 };
        private static readonly double[] Times = { 0.0, 60.0, 7200.0 };

        private static ThermalContext Context(double z, double gradient, double time) =>
            new() { VerticalDepth = z, VerticalDepthGradient = gradient, Time = time };

        [Test]
        public void TemperatureIsAnAbsoluteTemperatureInKelvin()
        {
            IThermalModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (double z in VerticalDepths)
                    foreach (double m in Gradients)
                        foreach (double t in Times)
                        {
                            double temperature = model.Evaluate(Context(z, m, t)).Temperature;
                            Assert.That(temperature, Is.InRange(200.0, 800.0), $"T at z = {z} m, dz/ds = {m}, t = {t} s");
                        }
            });
        }

        [Test]
        public void AbscissaDerivativeAgreesWithFiniteDifferencesAlongAStraightPath()
        {
            IThermalModel model = CreateModel();
            const double ds = 0.1;
            Assert.Multiple(() =>
            {
                foreach (double z in VerticalDepths.Where(z => z > 0.0))
                    foreach (double m in Gradients)
                        foreach (double t in Times)
                        {
                            double expected = (model.Evaluate(Context(z + m * ds, m, t)).Temperature - model.Evaluate(Context(z - m * ds, m, t)).Temperature) / (2.0 * ds);
                            Assert.That(model.Evaluate(Context(z, m, t)).AbscissaDerivative, Is.EqualTo(expected).Within(1e-6 * Math.Abs(expected) + 1e-9));
                        }
            });
        }

        [Test]
        public void TimeDerivativeAgreesWithFiniteDifferences()
        {
            IThermalModel model = CreateModel();
            const double dt = 0.1;
            Assert.Multiple(() =>
            {
                foreach (double z in VerticalDepths)
                    foreach (double t in Times.Where(t => t > 0.0))
                    {
                        double expected = (model.Evaluate(Context(z, 1.0, t + dt)).Temperature - model.Evaluate(Context(z, 1.0, t - dt)).Temperature) / (2.0 * dt);
                        Assert.That(model.Evaluate(Context(z, 1.0, t)).TimeDerivative, Is.EqualTo(expected).Within(1e-6 * Math.Abs(expected) + 1e-9));
                    }
            });
        }
    }

    public class UniformTemperatureContract : ThermalModelContract
    {
        protected override IThermalModel CreateModel() => new UniformTemperature(320.0);
    }

    /// <summary>The test-only linear geothermal field also satisfies the contract.</summary>
    public class LinearGeothermalTemperatureContract : ThermalModelContract
    {
        protected override IThermalModel CreateModel() => new LinearGeothermalTemperature(283.15, 0.03);
    }

    /// <summary>Frozen geothermal field through three points with different gradients; the sampled depths avoid the kinks.</summary>
    public class FrozenGeothermalTemperatureContract : ThermalModelContract
    {
        protected override IThermalModel CreateModel() =>
            new FrozenGeothermalTemperature(new[] { (0.0, 280.0), (1500.0, 317.5), (3000.0, 362.5) });
    }

    /// <summary>The same field given in degrees Celsius, as some data sets are, is read in kelvin.</summary>
    public class FrozenGeothermalTemperatureFromCelsiusContract : ThermalModelContract
    {
        protected override IThermalModel CreateModel() => FrozenGeothermalTemperature.FromGeothermalProperties(
            new ModelShared.GeothermalProperties
            {
                GeothermalDataList = new List<ModelShared.GeothermalData>
                {
                    new() { VerticalDepth = 0.0, Temperature = 6.85, TemperatureGradient = 0.025 },
                    new() { VerticalDepth = 3000.0, Temperature = 89.35, TemperatureGradient = 0.03 },
                }
            }, 300.0);
    }
}
