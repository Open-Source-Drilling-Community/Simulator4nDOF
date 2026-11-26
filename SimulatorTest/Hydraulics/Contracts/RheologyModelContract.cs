using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>Contract of <see cref="IRheologyModel"/>.</summary>
    public abstract class RheologyModelContract
    {
        protected abstract IRheologyModel CreateModel();

        /// <summary>Shear rates from 1e-3 to 1e4 1/s, logarithmically spaced.</summary>
        private static double[] ShearRates() =>
            Enumerable.Range(0, 141).Select(i => Math.Pow(10.0, -3.0 + 0.05 * i)).ToArray();

        [Test]
        public void YieldStressIsNonNegative()
        {
            Assert.That(CreateModel().YieldStress, Is.GreaterThanOrEqualTo(0.0));
        }

        [Test]
        public void ShearStressIsContinuousAndNonDecreasing()
        {
            IRheologyModel model = CreateModel();
            double[] rates = ShearRates();
            Assert.Multiple(() =>
            {
                for (int i = 0; i < rates.Length; i++)
                {
                    double tau = model.ShearStress(rates[i]);
                    double tauNudged = model.ShearStress(rates[i] * (1.0 + 1e-7));
                    Assert.That(tauNudged, Is.EqualTo(tau).Within(1e-5 * Math.Abs(tau) + 1e-12), $"jump at γ̇ = {rates[i]:G4} 1/s");
                    if (i > 0)
                        Assert.That(tau, Is.GreaterThanOrEqualTo(model.ShearStress(rates[i - 1])), $"decrease at γ̇ = {rates[i]:G4} 1/s");
                }
            });
        }

        [Test]
        public void ShearStressAtVanishingShearRateIsTheYieldStress()
        {
            IRheologyModel model = CreateModel();
            Assert.That(model.ShearStress(1e-12), Is.EqualTo(model.YieldStress).Within(1e-3 * Math.Max(1.0, model.YieldStress)));
        }

        [Test]
        public void ApparentViscosityIsPositiveAndConsistentWithTheShearStress()
        {
            IRheologyModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (double rate in ShearRates())
                {
                    double eta = model.ApparentViscosity(rate);
                    Assert.That(eta, Is.GreaterThan(0.0), $"η at γ̇ = {rate:G4} 1/s");
                    Assert.That(eta * rate, Is.EqualTo(model.ShearStress(rate)).Within(1e-9 * Math.Abs(model.ShearStress(rate)) + 1e-15));
                }
            });
        }
    }

    /// <summary>Contract of <see cref="IRheologyProvider"/>.</summary>
    public abstract class RheologyProviderContract
    {
        protected abstract IRheologyProvider CreateProvider();

        private static readonly double[] Pressures = { 1e5, 5e7, 1.5e8 };
        private static readonly double[] Temperatures = { 273.15, 350.0, 450.0 };

        [Test]
        public void ProvidesARheologyOverTheOperatingRange()
        {
            IRheologyProvider provider = CreateProvider();
            Assert.Multiple(() =>
            {
                foreach (double p in Pressures)
                    foreach (double t in Temperatures)
                    {
                        IRheologyModel model = provider.At(p, t);
                        Assert.That(model, Is.Not.Null);
                        Assert.That(model.ApparentViscosity(100.0), Is.GreaterThan(0.0));
                    }
            });
        }

        [Test]
        public void IsDeterministic()
        {
            IRheologyProvider provider = CreateProvider();
            Assert.Multiple(() =>
            {
                foreach (double p in Pressures)
                    foreach (double t in Temperatures)
                        Assert.That(provider.At(p, t).ShearStress(170.0), Is.EqualTo(provider.At(p, t).ShearStress(170.0)));
            });
        }
    }

    public class NewtonianRheologyContract : RheologyModelContract
    {
        protected override IRheologyModel CreateModel() => new NewtonianRheology(0.02);
    }

    public class ConstantRheologyProviderContract : RheologyProviderContract
    {
        protected override IRheologyProvider CreateProvider() => new ConstantRheologyProvider(new NewtonianRheology(0.02));
    }
}
