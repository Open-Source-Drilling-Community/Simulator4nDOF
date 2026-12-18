using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using ConduitFrictionMethod = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFrictionMethod;
using ConduitShape = OSDC.DotnetLibraries.Drilling.Rheology.ConduitShape;
using PackageFriction = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>Contract of <see cref="IAnnularFlowCorrection"/> (stage 7 of the integration plan).</summary>
    public abstract class AnnularFlowCorrectionContract
    {
        protected abstract IAnnularFlowCorrection CreateCorrection();

        private const double Density = 1300.0;

        /// <summary>
        /// The inputs a friction law would give for a fluid of viscosity <paramref name="viscosity"/> and flow-behaviour
        /// index <paramref name="index"/> at the bulk velocity <paramref name="velocity"/>, with the friction method
        /// <see cref="WallFrictionMethod.Default"/>: Re′ = ρ·v·D/μ with D the effective diameter of Reed and Pilehvari or the
        /// hydraulic diameter, the turbulence weight of that method on a smooth wall, μ′ = μ.
        /// A 5-in. pipe in an 8½-in. hole unless the diameters are given.
        /// </summary>
        internal static AnnularFlowContext Context(double eccentricity, double angularVelocity, double velocity, double viscosity = 0.03, double index = 1.0,
            double inner = 0.127, double outer = 0.2159)
        {
            double effective = WallFrictionMethod.Default == ConduitFrictionMethod.ReedPilehvari
                ? PackageFriction.EffectiveDiameter(ConduitShape.Annulus, outer - inner, index)
                : outer - inner;
            double reynolds = velocity == 0.0 ? 0.0 : Density * Math.Abs(velocity) * effective / viscosity;
            return new AnnularFlowContext
            {
                Eccentricity = eccentricity,
                AngularVelocity = angularVelocity,
                InnerDiameter = inner,
                OuterDiameter = outer,
                Density = Density,
                ReynoldsNumber = reynolds,
                FlowBehaviourIndex = index,
                TurbulenceWeight = GeneralizedNewtonianWallFriction.TurbulenceWeight(reynolds, index, WallFrictionMethod.Default),
                ApparentViscosity = velocity == 0.0 ? 0.0 : viscosity
            };
        }

        /// <summary>Bulk velocities from 1 mm/s to 10 m/s, logarithmically spaced: Re′ from about 0.03 to 3·10⁵.</summary>
        private static double[] Speeds() => Enumerable.Range(0, 81).Select(i => Math.Pow(10.0, -3.0 + 0.05 * i)).ToArray();

        private static readonly double[] Indices = { 0.3, 0.5, 0.8, 1.0, 1.2 };
        private static readonly double[] Ratios = { 0.1, 0.3, 0.6, 0.9, 0.97 };

        [Test]
        public void ACentredStillStringIsNotCorrected()
        {
            IAnnularFlowCorrection correction = CreateCorrection();
            Assert.Multiple(() =>
            {
                foreach (double kappa in Ratios)
                    foreach (double n in Indices)
                        foreach (double u in Speeds())
                        {
                            AnnularCorrection result = correction.Evaluate(Context(0.0, 0.0, u, index: n, inner: kappa * 0.2159));
                            Assert.That(result.Factor, Is.EqualTo(1.0), $"κ = {kappa}, n′ = {n}, u = {u:G3}");
                            Assert.That(result.OutsideFittedRange, Is.EqualTo(AnnularCorrectionRange.Within), $"κ = {kappa}, n′ = {n}, u = {u:G3}");
                        }
            });
        }

        [Test]
        public void EccentricityDoesNotRaiseTheFriction()
        {
            IAnnularFlowCorrection correction = CreateCorrection();
            Assert.Multiple(() =>
            {
                foreach (double kappa in Ratios)
                    foreach (double n in Indices)
                        foreach (double u in new[] { 0.05, 0.5, 1.0, 3.0 })
                        {
                            double previous = correction.Evaluate(Context(0.0, 0.0, u, index: n, inner: kappa * 0.2159)).Factor;
                            for (int i = 1; i <= 50; i++)
                            {
                                double e = 0.02 * i;
                                double factor = correction.Evaluate(Context(e, 0.0, u, index: n, inner: kappa * 0.2159)).Factor;
                                Assert.That(factor, Is.LessThanOrEqualTo(previous + 1e-15), $"κ = {kappa}, n′ = {n}, u = {u}, e = {e}");
                                previous = factor;
                            }
                        }
            });
        }

        [Test]
        public void RotationDoesNotLowerTheFriction()
        {
            IAnnularFlowCorrection correction = CreateCorrection();
            Assert.Multiple(() =>
            {
                foreach (double e in new[] { 0.0, 0.5, 0.9 })
                    foreach (double n in Indices)
                        foreach (double u in new[] { 0.05, 0.3, 1.0, 3.0 })
                        {
                            double previous = correction.Evaluate(Context(e, 0.0, u, index: n)).Factor;
                            for (int i = 1; i <= 40; i++)
                            {
                                double rpm = 5.0 * i;
                                double factor = correction.Evaluate(Context(e, rpm * Math.PI / 30.0, u, index: n)).Factor;
                                Assert.That(factor, Is.GreaterThanOrEqualTo(previous - 1e-15), $"e = {e}, n′ = {n}, u = {u}, {rpm} rpm");
                                previous = factor;
                            }
                        }
            });
        }

        [Test]
        public void TheFactorIsEvenInTheAngularVelocity()
        {
            IAnnularFlowCorrection correction = CreateCorrection();
            Assert.Multiple(() =>
            {
                foreach (double e in new[] { 0.0, 0.4, 1.0 })
                    foreach (double u in new[] { 0.1, 0.6, 2.0 })
                        foreach (double omega in new[] { 0.5, 6.0, 30.0 })
                            Assert.That(correction.Evaluate(Context(e, -omega, u)).Factor, Is.EqualTo(correction.Evaluate(Context(e, omega, u)).Factor), $"e = {e}, u = {u}, θ̇ = {omega}");
            });
        }

        [Test]
        public void TheFactorIsContinuousInTheFlow()
        {
            // Across the regime limits and the gate of the rotation factor (Re′ = 241), at fixed rotation and position
            IAnnularFlowCorrection correction = CreateCorrection();
            Assert.Multiple(() =>
            {
                foreach (double e in new[] { 0.0, 0.6 })
                    foreach (double n in new[] { 0.5, 1.0 })
                        foreach (double u in Speeds())
                        {
                            double here = correction.Evaluate(Context(e, 12.0, u, index: n)).Factor;
                            double nudged = correction.Evaluate(Context(e, 12.0, u * (1.0 + 1e-7), index: n)).Factor;
                            Assert.That(nudged, Is.EqualTo(here).Within(1e-5 * here), $"e = {e}, n′ = {n}, u = {u:G4}");
                        }
            });
        }

        [Test]
        public void TheFactorIsFiniteAndPositiveAtTheInputLimits()
        {
            IAnnularFlowCorrection correction = CreateCorrection();
            Assert.Multiple(() =>
            {
                foreach (double e in new[] { 0.0, 0.95, 1.0, 1.5 })
                    foreach (double kappa in new[] { 0.01, 0.3, 0.9, 0.999 })
                        foreach (double n in new[] { 0.05, 0.4, 1.0, 1.9 })
                            foreach (double u in new[] { 0.0, 1e-6, 0.01, 1.0, 100.0 })
                                foreach (double omega in new[] { 0.0, 1e-3, 20.0, 1e4 })
                                {
                                    double factor = correction.Evaluate(Context(e, omega, u, index: n, inner: kappa * 0.2159)).Factor;
                                    Assert.That(double.IsFinite(factor) && factor > 0.0, $"e = {e}, κ = {kappa}, n′ = {n}, u = {u}, θ̇ = {omega}: {factor}");
                                }
            });
        }

        [Test]
        public void NoInputIsOutsideItsRangeInsideTheFittedRanges()
        {
            // e ≤ 0.95, 0.3 ≤ κ ≤ 0.9, 0.4 ≤ n′ ≤ 1, 10 ≤ Re′ ≤ 2000 (kept off the ends, where round-off decides), Ta ≤ 420 000
            IAnnularFlowCorrection correction = CreateCorrection();
            Assert.Multiple(() =>
            {
                foreach (double e in new[] { 0.0, 0.5, 0.95 })
                    foreach (double kappa in new[] { 0.3, 0.6, 0.9 })
                        foreach (double n in new[] { 0.4, 0.7, 1.0 })
                            foreach (double reynolds in new[] { 11.0, 300.0, 1990.0 })
                            {
                                double inner = kappa * 0.2159;
                                double u = reynolds * 0.03 / (Density * (0.2159 - inner));
                                AnnularCorrection result = correction.Evaluate(Context(e, 6.0, u, index: n, inner: inner));
                                Assert.That(result.OutsideFittedRange, Is.EqualTo(AnnularCorrectionRange.Within), $"e = {e}, κ = {kappa}, n′ = {n}, Re′ = {reynolds}, Ta = {result.TaylorNumber:G3}");
                            }
            });
        }
    }

    public class NoAnnularCorrectionContract : AnnularFlowCorrectionContract
    {
        protected override IAnnularFlowCorrection CreateCorrection() => NoAnnularCorrection.Instance;
    }

    /// <summary><see cref="EccentricityRotationCorrection"/> with both factors, and with each alone.</summary>
    [TestFixture(true, true)]
    [TestFixture(true, false)]
    [TestFixture(false, true)]
    public class EccentricityRotationCorrectionContract : AnnularFlowCorrectionContract
    {
        private readonly bool eccentricity;
        private readonly bool rotation;

        public EccentricityRotationCorrectionContract(bool eccentricity, bool rotation)
        {
            this.eccentricity = eccentricity;
            this.rotation = rotation;
        }

        protected override IAnnularFlowCorrection CreateCorrection() => new EccentricityRotationCorrection { Eccentricity = eccentricity, Rotation = rotation };
    }
}
