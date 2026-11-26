using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>Contract of <see cref="ISoundSpeedModel"/>.</summary>
    public abstract class SoundSpeedModelContract
    {
        protected abstract ISoundSpeedModel CreateModel();

        private static readonly double[] Densities = { 800.0, 1500.0, 2300.0 };
        private static readonly double[] DensityPressureDerivatives = { 1.2e-7, 2.0e-7, 4.4e-7, 1.0e-6, 1.0e-5 };

        private static SoundSpeedContext Context(double density, double densityPressureDerivative) =>
            new() { Density = density, DensityPressureDerivative = densityPressureDerivative };

        [Test]
        public void SoundSpeedIsPositiveAndFinite()
        {
            ISoundSpeedModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (double rho in Densities)
                    foreach (double rhoP in DensityPressureDerivatives)
                    {
                        double c = model.SoundSpeed(Context(rho, rhoP));
                        Assert.That(double.IsFinite(c) && c > 0.0, $"c = {c} for ρ = {rho}, ∂ρ/∂p = {rhoP}");
                    }
            });
        }

        [Test]
        public void SoundSpeedNeverExceedsThatOfTheLiquidAlone()
        {
            ISoundSpeedModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (double rho in Densities)
                    foreach (double rhoP in DensityPressureDerivatives)
                        Assert.That(model.SoundSpeed(Context(rho, rhoP)), Is.LessThanOrEqualTo(1.0 / Math.Sqrt(rhoP) * (1.0 + 1e-12)));
            });
        }

        [Test]
        public void SoundSpeedDecreasesWhenTheLiquidIsMoreCompressible()
        {
            ISoundSpeedModel model = CreateModel();
            Assert.Multiple(() =>
            {
                foreach (double rho in Densities)
                    for (int i = 1; i < DensityPressureDerivatives.Length; i++)
                        Assert.That(model.SoundSpeed(Context(rho, DensityPressureDerivatives[i])),
                            Is.LessThanOrEqualTo(model.SoundSpeed(Context(rho, DensityPressureDerivatives[i - 1]))));
            });
        }
    }

    public class PvtSoundSpeedContract : SoundSpeedModelContract
    {
        protected override ISoundSpeedModel CreateModel() => new PvtSoundSpeed();
    }
}
