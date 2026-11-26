using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>Contract of <see cref="ILumpedHydraulicElement"/>.</summary>
    public abstract class LumpedHydraulicElementContract
    {
        protected abstract ILumpedHydraulicElement CreateElement();

        /// <summary>True when the element gives ṁ(p₁, p₂) = −ṁ(p₂, p₁).</summary>
        protected virtual bool IsSymmetric => true;

        /// <summary>True for an element without a pressure source (pump, motor driven by its rotor).</summary>
        protected virtual bool IsPassive => true;

        private const double ReferencePressure = 2.0e7;

        private static readonly double[] PressureDifferences =
            { -1e6, -1e4, -100.0, -1.0, -1e-3, 0.0, 1e-3, 1.0, 100.0, 1e4, 1e6 };

        private static LumpedElementContext Context(double p1, double p2) =>
            new() { Pressure1 = p1, Pressure2 = p2, Density = 1400.0, Temperature = 330.0 };

        [Test]
        public void InertanceAndStorageAreNonNegative()
        {
            ILumpedHydraulicElement element = CreateElement();
            Assert.That(element.Inertance, Is.GreaterThanOrEqualTo(0.0));
            Assert.That(element.StorageVolume, Is.GreaterThanOrEqualTo(0.0));
        }

        [Test]
        public void PassiveElementCarriesNoFlowWithoutAPressureDifference()
        {
            if (!IsPassive) Assert.Ignore("Not a passive element.");
            ILumpedHydraulicElement element = CreateElement();
            Assert.That(element.Evaluate(Context(ReferencePressure, ReferencePressure)).MassRate, Is.EqualTo(0.0).Within(1e-12));
        }

        [Test]
        public void PassiveElementFlowsFromHighToLowPressure()
        {
            if (!IsPassive) Assert.Ignore("Not a passive element.");
            ILumpedHydraulicElement element = CreateElement();
            Assert.Multiple(() =>
            {
                foreach (double dp in PressureDifferences)
                {
                    LumpedElementFlow flow = element.Evaluate(Context(ReferencePressure + dp, ReferencePressure));
                    Assert.That(Math.Sign(flow.MassRate), Is.EqualTo(Math.Sign(dp)), $"Δp = {dp}");
                    Assert.That(flow.MassRateDerivativePressure1, Is.GreaterThanOrEqualTo(0.0), $"∂ṁ/∂p₁ at Δp = {dp}");
                    Assert.That(flow.MassRateDerivativePressure2, Is.LessThanOrEqualTo(0.0), $"∂ṁ/∂p₂ at Δp = {dp}");
                }
            });
        }

        [Test]
        public void SymmetricElementIsOddInThePressureDifference()
        {
            if (!IsSymmetric) Assert.Ignore("Not a symmetric element.");
            ILumpedHydraulicElement element = CreateElement();
            Assert.Multiple(() =>
            {
                foreach (double dp in PressureDifferences)
                {
                    double forward = element.Evaluate(Context(ReferencePressure + dp, ReferencePressure)).MassRate;
                    double reverse = element.Evaluate(Context(ReferencePressure, ReferencePressure + dp)).MassRate;
                    Assert.That(reverse, Is.EqualTo(-forward).Within(1e-12 * Math.Abs(forward) + 1e-15), $"Δp = {dp}");
                }
            });
        }

        [Test]
        public void MassRateIsContinuousAcrossZeroPressureDifference()
        {
            ILumpedHydraulicElement element = CreateElement();
            double atZero = element.Evaluate(Context(ReferencePressure, ReferencePressure)).MassRate;
            double scale = Math.Abs(element.Evaluate(Context(ReferencePressure + 1e4, ReferencePressure)).MassRate) + 1e-12;
            Assert.Multiple(() =>
            {
                foreach (double dp in new[] { 1e-6, -1e-6, 1e-3, -1e-3 })
                    Assert.That(element.Evaluate(Context(ReferencePressure + dp, ReferencePressure)).MassRate, Is.EqualTo(atZero).Within(1e-3 * scale), $"Δp = {dp}");
            });
        }

        [Test]
        public void DerivativesAgreeWithFiniteDifferences()
        {
            ILumpedHydraulicElement element = CreateElement();
            Assert.Multiple(() =>
            {
                foreach (double dp in PressureDifferences)
                {
                    double p1 = ReferencePressure + dp;
                    double p2 = ReferencePressure;
                    double h = Math.Max(1e-3, 1e-6 * Math.Abs(dp));
                    LumpedElementFlow flow = element.Evaluate(Context(p1, p2));
                    double d1 = (element.Evaluate(Context(p1 + h, p2)).MassRate - element.Evaluate(Context(p1 - h, p2)).MassRate) / (2.0 * h);
                    double d2 = (element.Evaluate(Context(p1, p2 + h)).MassRate - element.Evaluate(Context(p1, p2 - h)).MassRate) / (2.0 * h);
                    Assert.That(flow.MassRateDerivativePressure1, Is.EqualTo(d1).Within(1e-4 * Math.Abs(d1) + 1e-12), $"∂ṁ/∂p₁ at Δp = {dp}");
                    Assert.That(flow.MassRateDerivativePressure2, Is.EqualTo(d2).Within(1e-4 * Math.Abs(d2) + 1e-12), $"∂ṁ/∂p₂ at Δp = {dp}");
                }
            });
        }
    }

    public class LinearResistanceElementContract : LumpedHydraulicElementContract
    {
        protected override ILumpedHydraulicElement CreateElement() => new LinearResistanceElement(5.0e8);
    }
}
