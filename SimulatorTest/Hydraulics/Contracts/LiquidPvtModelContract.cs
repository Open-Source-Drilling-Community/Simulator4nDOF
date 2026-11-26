using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>
    /// Contract of <see cref="ILiquidPvtModel"/>. Every implementation gets a derived fixture.
    /// </summary>
    public abstract class LiquidPvtModelContract
    {
        protected abstract ILiquidPvtModel CreateModel();

        private static IEnumerable<double> Grid(double min, double max, int count) =>
            Enumerable.Range(0, count).Select(i => min + (max - min) * i / (count - 1));

        /// <summary>Points of the validity range, edges and corners included.</summary>
        private static IEnumerable<(double Pressure, double Temperature)> RangePoints(PvtValidityRange range) =>
            from p in Grid(range.MinimumPressure, range.MaximumPressure, 9)
            from t in Grid(range.MinimumTemperature, range.MaximumTemperature, 9)
            select (p, t);

        /// <summary>Points beyond the validity range, where the law must stay usable.</summary>
        private static IEnumerable<(double Pressure, double Temperature)> ExteriorPoints(PvtValidityRange range)
        {
            double dp = range.MaximumPressure - range.MinimumPressure;
            double dt = range.MaximumTemperature - range.MinimumTemperature;
            foreach (double p in new[] { range.MinimumPressure - 0.1 * dp, range.MaximumPressure + 0.5 * dp, range.MaximumPressure + 2.0 * dp })
                foreach (double t in new[] { range.MinimumTemperature - 0.2 * dt, 0.5 * (range.MinimumTemperature + range.MaximumTemperature), range.MaximumTemperature + 0.5 * dt })
                    yield return (p, t);
        }

        [Test]
        public void DensityIsPositiveAndFiniteOverTheValidityRange()
        {
            ILiquidPvtModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (var (p, t) in RangePoints(model.ValidityRange))
                {
                    double rho = model.Density(p, t);
                    Assert.That(double.IsFinite(rho) && rho > 0.0, $"ρ({p:G4} Pa, {t:G4} K) = {rho}");
                }
            });
        }

        [Test]
        public void EvaluateReturnsTheSameDensity()
        {
            ILiquidPvtModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (var (p, t) in RangePoints(model.ValidityRange).Concat(ExteriorPoints(model.ValidityRange)))
                    Assert.That(model.Evaluate(p, t).Density, Is.EqualTo(model.Density(p, t)), $"at ({p:G4} Pa, {t:G4} K)");
            });
        }

        [Test]
        public void DensityIncreasesWithPressureInsideAndOutsideTheValidityRange()
        {
            ILiquidPvtModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (var (p, t) in RangePoints(model.ValidityRange).Concat(ExteriorPoints(model.ValidityRange)))
                {
                    double rhoP = model.Evaluate(p, t).DensityPressureDerivative;
                    Assert.That(double.IsFinite(rhoP) && rhoP > 0.0, $"∂ρ/∂p({p:G4} Pa, {t:G4} K) = {rhoP}");
                }
            });
        }

        [Test]
        public void DerivativesAgreeWithFiniteDifferences()
        {
            ILiquidPvtModel model = CreateModel();
            PvtValidityRange range = model.ValidityRange;
            double dp = 1e-6 * (range.MaximumPressure - range.MinimumPressure);
            const double dt = 1e-2;
            Assert.Multiple(() =>
            {
                foreach (var (p, t) in RangePoints(range).Concat(ExteriorPoints(range)))
                {
                    LiquidPvtState state = model.Evaluate(p, t);
                    double rhoP = (model.Density(p + dp, t) - model.Density(p - dp, t)) / (2.0 * dp);
                    double rhoT = (model.Density(p, t + dt) - model.Density(p, t - dt)) / (2.0 * dt);
                    Assert.That(state.DensityPressureDerivative, Is.EqualTo(rhoP).Within(1e-5 * Math.Abs(rhoP) + 1e-12), $"∂ρ/∂p at ({p:G4} Pa, {t:G4} K)");
                    Assert.That(state.DensityTemperatureDerivative, Is.EqualTo(rhoT).Within(1e-5 * Math.Abs(rhoT) + 1e-8), $"∂ρ/∂T at ({p:G4} Pa, {t:G4} K)");
                }
            });
        }
    }

    public class ConstantCompressibilityPvtContract : LiquidPvtModelContract
    {
        protected override ILiquidPvtModel CreateModel() => new ConstantCompressibilityPvt(1200.0, 1e5, 1400.0);
    }

    public class PolynomialPvtDefaultContract : LiquidPvtModelContract
    {
        // The default coefficients reach the guard at high temperature and pressure inside the nominal range.
        protected override ILiquidPvtModel CreateModel() => new PolynomialPvt(PolynomialPvtCoefficients.Default);
    }

    public class PolynomialPvtBadRegressionContract : LiquidPvtModelContract
    {
        // A regression whose compressibility turns negative at low temperature and at high pressure:
        // the guard has to carry most of the range.
        protected override ILiquidPvtModel CreateModel() =>
            new PolynomialPvt(new PolynomialPvtCoefficients(1900.0, -0.8, -2.5e-6, 8.0e-9, 1.0e-14, -8.0e-17));
    }
}
