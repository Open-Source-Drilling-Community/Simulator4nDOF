using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts;
using static NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.MovingStringTests;
using Conduit = OSDC.DotnetLibraries.Drilling.Rheology.Conduit;
using ConduitFlow = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFlow;
using ConduitFrictionMethod = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFrictionMethod;
using ConduitShape = OSDC.DotnetLibraries.Drilling.Rheology.ConduitShape;
using PackageFriction = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 7 of the integration plan: the annular friction corrected for the eccentricity and the rotation of the
    /// string (E. Cayeux, Dr. Philos. thesis, 2019, sections 2.1.1.6 and 2.1.1.7), in coupling mode OneWay. The
    /// generic properties of a correction are in <c>Contracts/AnnularFlowCorrectionContract</c>.
    /// </summary>
    public class AnnularCorrectionTests
    {
        private const double Hole = 0.2159;
        private const double Pipe = 0.127;
        private static double Rpm(double rpm) => rpm * Math.PI / 30.0;

        /// <summary>The closure laws of <paramref name="models"/> with another annular correction.</summary>
        private static HydraulicSubModels With(HydraulicSubModels models, IAnnularFlowCorrection correction) => new()
        {
            LiquidPvt = models.LiquidPvt,
            SoundSpeed = models.SoundSpeed,
            Rheology = models.Rheology,
            PipeFriction = models.PipeFriction,
            AnnulusFriction = models.AnnulusFriction,
            Thermal = models.Thermal,
            VapourPressure = models.VapourPressure,
            AnnularCorrection = correction
        };

        // ---------------------------------------------------------------------------------------------------------
        // The correlations

        [Test]
        public void TheEccentricityFactorsAreThoseOfTheThesis()
        {
            // Eq. (22) and (23) of the thesis, evaluated by hand
            Assert.Multiple(() =>
            {
                Assert.That(EccentricityRotationCorrection.LaminarEccentricityFactor(0.5, 1.0, 0.5), Is.EqualTo(0.750860187822).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.TurbulentEccentricityFactor(0.5, 1.0, 0.5), Is.EqualTo(0.869955710918).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.LaminarEccentricityFactor(0.8, 0.6, 0.6), Is.EqualTo(0.595800979421).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.TurbulentEccentricityFactor(0.8, 0.6, 0.6), Is.EqualTo(0.757124027305).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.LaminarEccentricityFactor(0.95, 0.4, 0.3), Is.EqualTo(0.637148846138).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.TurbulentEccentricityFactor(0.95, 0.4, 0.3), Is.EqualTo(0.768332675917).Within(1e-12));
            });
        }

        [Test]
        public void TheRotationFactorAndTheTaylorNumberAreThoseOfTheThesis()
        {
            // Eq. (25) and (26), evaluated by hand; below Re′ = 394.63/1.639 = 240.8 the factor is 1
            Assert.Multiple(() =>
            {
                Assert.That(EccentricityRotationCorrection.RotationFactor(1000.0, 1e4), Is.EqualTo(1.124437).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.RotationFactor(2000.0, 420000.0), Is.EqualTo(1.467159332689).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.RotationFactor(500.0, 5e4), Is.EqualTo(1.380015280640).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.RotationFactor(241.0, 1e5), Is.EqualTo(1.002009057104).Within(1e-12));
                Assert.That(EccentricityRotationCorrection.RotationFactor(200.0, 1e5), Is.EqualTo(1.0));
                Assert.That(EccentricityRotationCorrection.TaylorNumber(0.127, 0.2159, 1200.0, Rpm(120.0), 0.05), Is.EqualTo(12849.064108272).Within(1e-8));
                Assert.That(EccentricityRotationCorrection.TaylorNumber(0.1683, 0.2205, 1300.0, Rpm(60.0), 0.03), Is.EqualTo(2809.440491715).Within(1e-8));
            });
        }

        [Test]
        public void TheTaylorNumberUsesTheViscosityBehindTheReynoldsNumber()
        {
            // Decision 1: μ_eff is ρ·|u − V̄|·D_h/Re′, what the friction law reports as its apparent viscosity
            var correction = new EccentricityRotationCorrection();
            AnnularFlowContext context = new()
            {
                AngularVelocity = Rpm(120.0),
                InnerDiameter = 0.127,
                OuterDiameter = 0.2159,
                Density = 1200.0,
                ReynoldsNumber = 1000.0,
                FlowBehaviourIndex = 1.0,
                ApparentViscosity = 0.05
            };
            AnnularCorrection result = correction.Evaluate(context);
            Assert.Multiple(() =>
            {
                Assert.That(result.TaylorNumber, Is.EqualTo(12849.064108272).Within(1e-8));
                Assert.That(result.Factor, Is.EqualTo(EccentricityRotationCorrection.RotationFactor(1000.0, 12849.064108272)).Within(1e-13));
                Assert.That(result.OutsideFittedRange, Is.EqualTo(AnnularCorrectionRange.Within));
            });
        }

        [Test]
        public void TheTransitionBlendsTheLaminarAndTurbulentFactors()
        {
            // C_ecc = (1 − w)·C_lam + w·C_turb with the turbulence weight of the friction law
            var correction = new EccentricityRotationCorrection();
            Assert.Multiple(() =>
            {
                foreach (double weight in new[] { 0.0, 0.25, 0.7, 1.0 })
                {
                    AnnularCorrection result = correction.Evaluate(new AnnularFlowContext
                    {
                        Eccentricity = 0.6, InnerDiameter = 0.12, OuterDiameter = 0.2, Density = 1200.0,
                        ReynoldsNumber = 3000.0, FlowBehaviourIndex = 0.7, TurbulenceWeight = weight, ApparentViscosity = 0.02
                    });
                    double expected = (1.0 - weight) * EccentricityRotationCorrection.LaminarEccentricityFactor(0.6, 0.7, 0.6)
                        + weight * EccentricityRotationCorrection.TurbulentEccentricityFactor(0.6, 0.7, 0.6);
                    Assert.That(result.Factor, Is.EqualTo(expected).Within(1e-14), $"w = {weight}");
                }
            });
        }

        [Test]
        public void EachInputOutsideItsFittedRangeIsReported()
        {
            var correction = new EccentricityRotationCorrection();
            AnnularCorrectionRange Report(double e, double omega, double u, double viscosity = 0.03, double n = 1.0, double kappa = 0.6) =>
                correction.Evaluate(AnnularFlowCorrectionContract.Context(e, omega, u, viscosity, n, kappa * Hole, Hole)).OutsideFittedRange;
            // Re′ = 1300·u·D_h/μ: with κ = 0.6 (D_h = 0.0864 m) and μ = 0.03, u = 0.5 m/s gives Re′ = 1872
            Assert.Multiple(() =>
            {
                Assert.That(Report(0.5, 0.0, 0.5), Is.EqualTo(AnnularCorrectionRange.Within));
                Assert.That(Report(0.97, 0.0, 0.5), Is.EqualTo(AnnularCorrectionRange.Eccentricity));
                Assert.That(Report(0.5, 0.0, 0.5, kappa: 0.2), Is.EqualTo(AnnularCorrectionRange.DiameterRatio));
                Assert.That(Report(0.5, 0.0, 0.5, kappa: 0.95), Is.EqualTo(AnnularCorrectionRange.DiameterRatio));
                Assert.That(Report(0.5, 0.0, 0.5, n: 0.3), Is.EqualTo(AnnularCorrectionRange.FlowBehaviourIndex));
                Assert.That(Report(0.5, 0.0, 0.5, n: 1.002), Is.EqualTo(AnnularCorrectionRange.Within), "n′ a little above 1, as a tabulated Newtonian flow curve gives");
                Assert.That(Report(0.5, 0.0, 6.0), Is.EqualTo(AnnularCorrectionRange.TurbulentReynoldsNumber), "Re′ = 22 464, turbulent");
                Assert.That(Report(0.0, Rpm(120.0), 2.0), Is.EqualTo(AnnularCorrectionRange.RotationReynoldsNumber), "Re′ = 7488");
                Assert.That(Report(0.0, Rpm(120.0), 0.04), Is.EqualTo(AnnularCorrectionRange.Within), "Re′ = 150: no rotation factor below Re′ = 241, so nothing to report");
                Assert.That(Report(0.0, Rpm(300.0), 0.5, viscosity: 0.004), Is.EqualTo(AnnularCorrectionRange.TaylorNumber | AnnularCorrectionRange.RotationReynoldsNumber), "Ta held at 420 000, Re′ = 14 040");
                Assert.That(Report(0.0, Rpm(120.0), 0.2, kappa: 0.2), Is.EqualTo(AnnularCorrectionRange.Within), "a centred string at Re′ = 1497: κ only matters to the eccentricity factor");
                Assert.That(Report(1.0, Rpm(120.0), 0.5, n: 0.2, kappa: 0.95), Is.EqualTo(AnnularCorrectionRange.Eccentricity | AnnularCorrectionRange.DiameterRatio | AnnularCorrectionRange.FlowBehaviourIndex));
            });
        }

        [Test]
        public void HeldInputsGiveTheFactorAtTheirLimit()
        {
            var correction = new EccentricityRotationCorrection();
            double Factor(double e, double omega, double u, double viscosity = 0.03, double n = 1.0) =>
                correction.Evaluate(AnnularFlowCorrectionContract.Context(e, omega, u, viscosity, n)).Factor;
            AnnularCorrection fast = correction.Evaluate(AnnularFlowCorrectionContract.Context(0.0, Rpm(300.0), 0.5, 0.004));
            Assert.Multiple(() =>
            {
                // n′ held at 0.4, e limited to 1
                Assert.That(Factor(0.5, 0.0, 0.1, n: 0.2), Is.EqualTo(Factor(0.5, 0.0, 0.1, n: 0.4)));
                Assert.That(Factor(1.4, 0.0, 0.1), Is.EqualTo(Factor(1.0, 0.0, 0.1)));
                // Ta held at 420 000
                Assert.That(fast.TaylorNumber, Is.GreaterThan(EccentricityRotationCorrection.FittedTaylorNumberMaximum));
                Assert.That(fast.Factor, Is.EqualTo(EccentricityRotationCorrection.RotationFactor(fast.ReynoldsNumber, EccentricityRotationCorrection.FittedTaylorNumberMaximum)));
            });
        }

        // ---------------------------------------------------------------------------------------------------------
        // The friction of a piece of annulus

        /// <summary>
        /// 8μ/(πG)·Q of laminar Newtonian flow in an annulus of outer radius a and inner radius b whose axes are c
        /// apart (Piercy, Hooper and Winny, 1933; White, Viscous Fluid Flow, eq. 3-52), with the sum written so that
        /// it cannot overflow: n·e^(−n(β+α))/sinh(n(β − α)) = 2n·e^(−2nβ)/(1 − e^(−2n(β−α))).
        /// </summary>
        internal static double EccentricAnnulusFlow(double a, double b, double c)
        {
            double a2 = a * a, b2 = b * b;
            if (c < 1e-12 * a)
                return a2 * a2 - b2 * b2 - (a2 - b2) * (a2 - b2) / Math.Log(a / b);
            double f = (a2 - b2 + c * c) / (2.0 * c);
            double m = Math.Sqrt(f * f - a2);
            double alpha = 0.5 * Math.Log((f + m) / (f - m));
            double beta = 0.5 * Math.Log((f - c + m) / (f - c - m));
            double sum = 0.0;
            for (int n = 1; n <= 2000; n++)
            {
                double term = 2.0 * n * Math.Exp(-2.0 * n * beta) / (1.0 - Math.Exp(-2.0 * n * (beta - alpha)));
                sum += term;
                if (term < 1e-18 * sum)
                    break;
            }
            return a2 * a2 - b2 * b2 - 4.0 * c * c * m * m / (beta - alpha) - 8.0 * c * c * m * m * sum;
        }

        private static FrictionSegment Annulus(double inner, double outer = Hole, double eccentricity = 0.0, double angularVelocity = 0.0, double lossCoefficient = 0.0) => new()
        {
            Length = 1.0,
            CrossSection = FlowGeometry.Annulus,
            OuterDiameter = outer,
            InnerDiameter = inner,
            Roughness = 0.0,
            LossCoefficient = lossCoefficient,
            Eccentricity = eccentricity,
            AngularVelocity = angularVelocity,
            FlowArea = 0.25 * Math.PI * (outer * outer - inner * inner)
        };

        [Test]
        public void TheExactSolutionOfTheTestHasTheConcentricLimit()
        {
            // The flow rate at a given gradient leaves the concentric formula as e², the flow being even in the
            // offset: the same coefficient at e = 0.01 and 0.05. (Below e ≈ 10⁻³ the series loses its digits to
            // round-off, which the test of the correction does not need.)
            Assert.Multiple(() =>
            {
                foreach (double kappa in new[] { 0.3, 0.5, 0.9 })
                {
                    double concentric = EccentricAnnulusFlow(1.0, kappa, 0.0);
                    double small = (EccentricAnnulusFlow(1.0, kappa, 0.01 * (1.0 - kappa)) / concentric - 1.0) / 1e-4;
                    double larger = (EccentricAnnulusFlow(1.0, kappa, 0.05 * (1.0 - kappa)) / concentric - 1.0) / 0.0025;
                    Assert.That(small, Is.Positive, $"κ = {kappa}: an offset pipe lets more through");
                    Assert.That(small, Is.EqualTo(larger).Within(0.01 * larger), $"κ = {kappa}");
                }
            });
        }

        [Test]
        public void LaminarNewtonianEccentricityMatchesTheExactSolution()
        {
            // The friction gradient of an eccentric annulus at the mass rate of the concentric one: G_ecc/G_conc =
            // Q_conc/Q_ecc at the same G, within 2 % for 0.3 ≤ κ ≤ 0.7 and 6 % at κ = 0.9, for e up to 0.95
            var friction = new NewtonianWallFriction();
            var correction = new EccentricityRotationCorrection();
            var rheology = new NewtonianRheology(0.05);
            const double velocity = 0.05, density = 1200.0;
            Assert.Multiple(() =>
            {
                foreach (double kappa in new[] { 0.3, 0.5, 0.7, 0.9 })
                {
                    double inner = kappa * Hole;
                    double concentric = ConduitFriction.Force(Annulus(inner), friction, correction, velocity, density, rheology, out _);
                    double exactConcentric = EccentricAnnulusFlow(1.0, kappa, 0.0);
                    foreach (double e in new[] { 0.2, 0.4, 0.6, 0.8, 0.95 })
                    {
                        double force = ConduitFriction.Force(Annulus(inner, eccentricity: e), friction, correction, velocity, density, rheology, out AnnularCorrection applied);
                        double ratio = force / concentric;
                        double exact = exactConcentric / EccentricAnnulusFlow(1.0, kappa, e * (1.0 - kappa));
                        TestContext.Out.WriteLine($"κ {kappa:F1}, e {e:F2}: G_ecc/G_conc {ratio:F4}, exact {exact:F4} ({(ratio - exact) / exact:+0.00%;-0.00%}), Re {applied.ReynoldsNumber:F0}");
                        Assert.That(ratio, Is.EqualTo(exact).Within((kappa < 0.8 ? 0.02 : 0.06) * exact), $"κ = {kappa}, e = {e}");
                        Assert.That(applied.OutsideFittedRange, Is.EqualTo(AnnularCorrectionRange.Within), $"κ = {kappa}, e = {e}");
                    }
                }
            });
        }

        [Test]
        public void TheCorrectionLeavesTheJointLossesAndThePipesAlone()
        {
            // The factor multiplies the wall stresses only: the distributed loss of the tool joints, K_d·ρu|u|/2,
            // is not corrected; a pipe piece (no string in the hole) is never corrected
            var friction = new NewtonianWallFriction();
            var correction = new EccentricityRotationCorrection();
            var rheology = new NewtonianRheology(0.05);
            const double velocity = 0.3, density = 1200.0, lossCoefficient = 0.8;
            double joints = 0.5 * lossCoefficient * density * velocity * velocity;
            double centred = ConduitFriction.Force(Annulus(Pipe, lossCoefficient: lossCoefficient), friction, correction, velocity, density, rheology, out _);
            double offCentre = ConduitFriction.Force(Annulus(Pipe, eccentricity: 0.7, lossCoefficient: lossCoefficient), friction, correction, velocity, density, rheology, out AnnularCorrection applied);
            FrictionSegment pipe = Annulus(0.0, eccentricity: 0.7, angularVelocity: 10.0) with { CrossSection = FlowGeometry.Pipe };
            FrictionSegment plain = Annulus(0.0) with { CrossSection = FlowGeometry.Pipe };
            Assert.Multiple(() =>
            {
                Assert.That(applied.Factor, Is.LessThan(1.0));
                Assert.That(offCentre - joints, Is.EqualTo(applied.Factor * (centred - joints)).Within(1e-12 * centred));
                Assert.That(ConduitFriction.Force(pipe, friction, correction, velocity, density, rheology, out AnnularCorrection none),
                    Is.EqualTo(ConduitFriction.Force(plain, friction, velocity, density, rheology)));
                Assert.That(none, Is.EqualTo(AnnularCorrection.Neutral));
            });
        }

        // ---------------------------------------------------------------------------------------------------------
        // What the friction laws report

        [Test]
        public void TheNewtonianLawReportsItsReynoldsNumberAndViscosity()
        {
            var friction = new NewtonianWallFriction();
            WallShearStresses Evaluate(double u) => friction.Evaluate(new WallFrictionContext
            {
                Geometry = FlowGeometry.Annulus, BulkVelocity = u, Density = 1300.0, OuterDiameter = Hole, InnerDiameter = Pipe,
                Roughness = 4.6e-5, Rheology = new NewtonianRheology(0.02)
            });
            // Re = ρ·|u|·D_eff/μ with D_eff = 2/3·D_h, and the turbulent share 1 − (f_L/f)¹² of the Reed–Pilehvari blend
            double reynolds = 1300.0 * 0.58 * 2.0 / 3.0 * (Hole - Pipe) / 0.02;
            WallShearStresses transitional = Evaluate(0.58);
            double factor = 0.25 * PackageFriction.ReedPilehvariDarcyFrictionFactor(reynolds, 1.0, 4.6e-5 / (2.0 / 3.0 * (Hole - Pipe)));
            Assert.Multiple(() =>
            {
                Assert.That(transitional.ReynoldsNumber, Is.EqualTo(reynolds).Within(1e-9 * reynolds));
                Assert.That(transitional.Regime, Is.EqualTo(FlowRegime.Transitional));
                Assert.That(transitional.TurbulenceWeight, Is.EqualTo(1.0 - Math.Pow(16.0 / reynolds / factor, 12)).Within(1e-12));
                Assert.That(transitional.TurbulenceWeight, Is.InRange(0.1, 0.99));
                Assert.That(transitional.FlowBehaviourIndex, Is.EqualTo(1.0));
                Assert.That(transitional.ApparentViscosity, Is.EqualTo(0.02).Within(1e-15));
                Assert.That(Evaluate(0.1).TurbulenceWeight, Is.EqualTo(0.0));
                Assert.That(Evaluate(-2.32).TurbulenceWeight, Is.EqualTo(1.0).Within(1e-6));
                Assert.That(Evaluate(-2.32).ReynoldsNumber, Is.EqualTo(4.0 * reynolds).Within(1e-9 * reynolds));
            });
        }

        [Test]
        public void TheGeneralizedNewtonianLawReportsThePackageFlowParameters()
        {
            // Re′, n′ and the turbulence weight of the package's ConduitFlow, and μ′ = ρ·v·D_eff/Re′
            var friction = new GeneralizedNewtonianWallFriction { Method = ConduitFrictionMethod.ReedPilehvari };
            var rheology = new HerschelBulkleyRheology(5.0, 0.3, 0.65);
            const double density = 1300.0;
            Assert.Multiple(() =>
            {
                foreach (double u in new[] { 0.05, 0.8, 2.5, 6.0 })
                {
                    WallShearStresses stresses = friction.Evaluate(new WallFrictionContext
                    {
                        Geometry = FlowGeometry.Annulus, BulkVelocity = u, Density = density, OuterDiameter = Hole, InnerDiameter = Pipe,
                        Roughness = 4.6e-5, Rheology = rheology, FlowParametersRequested = true
                    });
                    ConduitFlow flow = PackageFriction.Evaluate(rheology.FlowCurve(ConduitShape.Annulus), Conduit.Annulus(Hole, Pipe), density, u, 4.6e-5);
                    Assert.That(stresses.ReynoldsNumber, Is.EqualTo(flow.ReynoldsNumber).Within(1e-12 * flow.ReynoldsNumber), $"u = {u}: Re′");
                    Assert.That(stresses.FlowBehaviourIndex, Is.EqualTo(flow.FlowBehaviourIndex).Within(1e-12), $"u = {u}: n′");
                    Assert.That(stresses.TurbulenceWeight, Is.EqualTo(flow.TurbulenceWeight), $"u = {u}: w");
                    double effective = PackageFriction.EffectiveDiameter(ConduitShape.Annulus, Hole - Pipe, flow.FlowBehaviourIndex);
                    Assert.That(stresses.ApparentViscosity, Is.EqualTo(density * u * effective / flow.ReynoldsNumber).Within(1e-12 * stresses.ApparentViscosity), $"u = {u}: μ′");
                    // On a smooth wall the weight of the law is that of the package
                    ConduitFlow smooth = PackageFriction.Evaluate(rheology.FlowCurve(ConduitShape.Annulus), Conduit.Annulus(Hole, Pipe), density, u);
                    Assert.That(GeneralizedNewtonianWallFriction.TurbulenceWeight(smooth.ReynoldsNumber, smooth.FlowBehaviourIndex, ConduitFrictionMethod.ReedPilehvari),
                        Is.EqualTo(smooth.TurbulenceWeight).Within(1e-12), $"u = {u}: smooth-wall w");
                }
                Assert.That(GeneralizedNewtonianWallFriction.TurbulenceWeight(500.0, 1.0, ConduitFrictionMethod.ReedPilehvari), Is.EqualTo(0.0), "the blend is exactly laminar");
                Assert.That(GeneralizedNewtonianWallFriction.TurbulenceWeight(2100.0, 1.0, ConduitFrictionMethod.ReedPilehvari), Is.InRange(0.05, 0.1), "start of the transition, f·Re′ = 16.1 at Re′ ≈ 2110");
                Assert.That(GeneralizedNewtonianWallFriction.TurbulenceWeight(1e5, 1.0, ConduitFrictionMethod.ReedPilehvari), Is.EqualTo(1.0).Within(1e-9));
                Assert.That(GeneralizedNewtonianWallFriction.TurbulenceWeight(1e5, 2.0, ConduitFrictionMethod.ReedPilehvari), Is.EqualTo(0.0), "n′ ≥ 2 stays laminar");
            });
        }

        [Test]
        public void TheGeneralizedNewtonianLawReportsThePackageFlowParametersWithTheHydraulicDiameter()
        {
            // Re′ and n′ of the package's ConduitFlow, the Guillot weight, and μ′ = ρ·v·D_h/Re′
            var friction = new GeneralizedNewtonianWallFriction { Method = ConduitFrictionMethod.HydraulicDiameter };
            var rheology = new HerschelBulkleyRheology(5.0, 0.3, 0.65);
            const double density = 1300.0;
            Assert.Multiple(() =>
            {
                foreach (double u in new[] { 0.05, 0.8, 2.5, 6.0 })
                {
                    WallShearStresses stresses = friction.Evaluate(new WallFrictionContext
                    {
                        Geometry = FlowGeometry.Annulus, BulkVelocity = u, Density = density, OuterDiameter = Hole, InnerDiameter = Pipe,
                        Roughness = 4.6e-5, Rheology = rheology, FlowParametersRequested = true
                    });
                    ConduitFlow flow = PackageFriction.Evaluate(rheology.FlowCurve(ConduitShape.Annulus), Conduit.Annulus(Hole, Pipe), density, u, 4.6e-5,
                        ConduitFrictionMethod.HydraulicDiameter);
                    Assert.That(stresses.ReynoldsNumber, Is.EqualTo(flow.ReynoldsNumber).Within(1e-12 * flow.ReynoldsNumber), $"u = {u}: Re′");
                    Assert.That(stresses.FlowBehaviourIndex, Is.EqualTo(flow.FlowBehaviourIndex).Within(1e-12), $"u = {u}: n′");
                    Assert.That(stresses.TurbulenceWeight, Is.EqualTo(GeneralizedNewtonianWallFriction.TurbulenceWeight(flow.ReynoldsNumber, flow.FlowBehaviourIndex, ConduitFrictionMethod.HydraulicDiameter)).Within(1e-15), $"u = {u}: w");
                    Assert.That(stresses.ApparentViscosity, Is.EqualTo(density * u * (Hole - Pipe) / flow.ReynoldsNumber).Within(1e-12 * stresses.ApparentViscosity), $"u = {u}: μ′");
                }
                Assert.That(GeneralizedNewtonianWallFriction.TurbulenceWeight(2000.0, 1.0, ConduitFrictionMethod.HydraulicDiameter), Is.EqualTo(0.0));
                Assert.That(GeneralizedNewtonianWallFriction.TurbulenceWeight(2550.0, 1.0, ConduitFrictionMethod.HydraulicDiameter), Is.EqualTo(0.5).Within(1e-12));
                Assert.That(GeneralizedNewtonianWallFriction.TurbulenceWeight(1e5, 2.0, ConduitFrictionMethod.HydraulicDiameter), Is.EqualTo(0.0), "n′ ≥ 2 stays laminar");
            });
        }

        [Test]
        public void FitsReportTheirFlowParametersWhenAsked([Values] ConduitFrictionMethod method)
        {
            // Between fits Re′ and n′ are interpolated as the stress is; without a request the extra passes are skipped
            var friction = new GeneralizedNewtonianWallFriction { Method = method };
            RheologyProviderFromFits provider = NonNewtonianFrictionTests.MudFits();
            IRheologyModel rheology = provider.At(2e7, 330.0);
            WallFrictionContext Context(bool requested, IRheologyModel model) => new()
            {
                Geometry = FlowGeometry.Annulus, BulkVelocity = 0.7, Density = 1300.0, OuterDiameter = Hole, InnerDiameter = Pipe,
                Roughness = 4.6e-5, Rheology = model, FlowParametersRequested = requested
            };
            WallShearStresses skipped = friction.Evaluate(Context(false, rheology));
            WallShearStresses reported = friction.Evaluate(Context(true, rheology));
            double[] fitReynolds = provider.Interpolation.FitsUsed(2e7, 330.0).Select(fit => friction.Evaluate(Context(true, provider.Fits[fit].Rheology)).ReynoldsNumber).ToArray();
            TestContext.Out.WriteLine($"Re′ {reported.ReynoldsNumber:F1} between the fits {string.Join(", ", fitReynolds.Select(r => r.ToString("F1")))}; n′ {reported.FlowBehaviourIndex:F3}; μ′ {reported.ApparentViscosity:G4} Pa·s");
            Assert.Multiple(() =>
            {
                Assert.That(skipped.OuterWall, Is.EqualTo(reported.OuterWall), "the stress does not depend on the request");
                Assert.That(skipped.ReynoldsNumber, Is.EqualTo(0.0));
                Assert.That(skipped.FlowBehaviourIndex, Is.EqualTo(1.0));
                Assert.That(reported.ReynoldsNumber, Is.InRange(fitReynolds.Min(), fitReynolds.Max()));
                Assert.That(reported.FlowBehaviourIndex, Is.InRange(0.3, 1.0));
                double effective = method == ConduitFrictionMethod.ReedPilehvari
                    ? PackageFriction.EffectiveDiameter(ConduitShape.Annulus, Hole - Pipe, reported.FlowBehaviourIndex)
                    : Hole - Pipe;
                Assert.That(reported.ApparentViscosity, Is.EqualTo(1300.0 * 0.7 * effective / reported.ReynoldsNumber).Within(1e-12));
            });
        }

        // ---------------------------------------------------------------------------------------------------------
        // What the hydraulics takes from the mechanics

        [Test]
        public void CaptureTakesTheRotationAndTheLateralPositionOfTheMechanics()
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.OneWay);
            var parameters = new SimulationParameters(configuration);
            var state = new State(in parameters);
            for (int i = 0; i < state.AngularVelocity.Count; i++)
                state.AngularVelocity[i] = 1.0 + 0.01 * i;
            for (int k = 0; k < state.XDisplacement.Count; k++)
            {
                state.XDisplacement[k] = 1e-3 * k;
                state.YDisplacement[k] = -2e-3;
            }
            MechanicalToHydraulic captured = MechanicalToHydraulic.Capture(state, parameters, 1.0);
            Assert.Multiple(() =>
            {
                Assert.That(captured.NodeCount, Is.EqualTo(state.XDisplacement.Count));
                for (int k = 0; k < captured.NodeCount; k++)
                {
                    Assert.That(captured.AngularVelocity[k], Is.EqualTo(parameters.Drillstring.InterpolateToLateral(state.AngularVelocity, k)), $"node {k}: rotation");
                    Assert.That(captured.LateralDisplacementX[k], Is.EqualTo(1e-3 * k), $"node {k}: X");
                    Assert.That(captured.LateralDisplacementY[k], Is.EqualTo(-2e-3), $"node {k}: Y");
                }
                Assert.That(captured.AngularVelocity.Min(), Is.GreaterThanOrEqualTo(1.0));
                Assert.That(captured.AngularVelocity.Max(), Is.LessThanOrEqualTo(1.0 + 0.01 * (state.AngularVelocity.Count - 1)));
            });
        }

        [Test]
        public void KinematicsInterpolateTheRotationAndTheLateralPosition()
        {
            // Linear in time between the two states, and along the lateral element; the offset is the norm of the
            // interpolated displacement, so a whirling pipe cuts the chord of its orbit between two states
            double[] references = { 0.0, 30.0, 60.0 };
            var start = new MechanicalToHydraulic(0.0, references, references, new double[3], new double[3], 0.28, 100.0, false,
                angularVelocity: new[] { 2.0, 2.0, 4.0 }, lateralDisplacementX: new[] { 0.0, 0.02, 0.0 }, lateralDisplacementY: new double[3]);
            var end = new MechanicalToHydraulic(0.1, references, references, new double[3], new double[3], 0.28, 100.0, false,
                angularVelocity: new[] { 4.0, 4.0, 4.0 }, lateralDisplacementX: new double[3], lateralDisplacementY: new[] { 0.0, 0.02, 0.0 });
            var kinematics = new StringKinematics(start);
            kinematics.Advance(end);
            kinematics.Evaluate(0.05);
            Assert.Multiple(() =>
            {
                Assert.That(kinematics.AngularVelocityAt(0, 0.0), Is.EqualTo(3.0).Within(1e-15));
                Assert.That(kinematics.AngularVelocityAt(1, 0.5), Is.EqualTo(3.5).Within(1e-15));
                Assert.That(kinematics.LateralOffsetAt(0, 1.0), Is.EqualTo(Math.Sqrt(2.0) * 0.01).Within(1e-15));
                Assert.That(kinematics.LateralOffsetAt(1, 0.5), Is.EqualTo(Math.Sqrt(2.0) * 0.005).Within(1e-15));
                Assert.That(kinematics.LateralOffsetAt(0, 0.0), Is.EqualTo(0.0));
                Assert.That(() => new MechanicalToHydraulic(0.0, references, references, new double[3], new double[3], 0.28, 100.0, false, angularVelocity: new double[2]),
                    Throws.ArgumentException, "one value per node");
            });
        }

        // ---------------------------------------------------------------------------------------------------------
        // The well

        /// <summary>Records what the system gives a correction, and corrects nothing.</summary>
        private sealed class RecordingCorrection : IAnnularFlowCorrection
        {
            public List<AnnularFlowContext> Contexts { get; } = new();

            public AnnularCorrection Evaluate(in AnnularFlowContext context)
            {
                Contexts.Add(context);
                return AnnularCorrection.Neutral;
            }
        }

        [Test]
        public void TheWellboreGivesEachPieceItsEccentricityAndRotation()
        {
            // A string 15 mm off the hole axis, at 90 rpm: each annular piece of the wellbore grid gets the
            // eccentricity of that offset in its own clearance, r/((D_o − D_i)/2) up to 1, and the rotation
            const double offset = 0.015;
            var recording = new RecordingCorrection();
            HydraulicSubModels models = With(HydraulicFixtures.SubModels(0.02), recording);
            var well = new MovingWell(models, 20.0, AtRest, lateral: _ => (Rpm(90.0), 0.6 * offset, -0.8 * offset));
            recording.Contexts.Clear();
            for (int k = 0; k < 5; k++)
                well.Advance(Step);
            var pieces = recording.Contexts.Select(c => (c.OuterDiameter, c.InnerDiameter, c.Eccentricity)).Distinct().ToList();
            foreach (var (outer, inner, e) in pieces.OrderBy(p => p.OuterDiameter).ThenBy(p => p.InnerDiameter))
                TestContext.Out.WriteLine($"hole {outer * 1000:F1} mm, string {inner * 1000:F1} mm: e {e:F4}");
            Assert.Multiple(() =>
            {
                Assert.That(recording.Contexts, Is.Not.Empty);
                Assert.That(pieces.Select(p => (p.OuterDiameter, p.InnerDiameter)).Distinct().Count(), Is.GreaterThanOrEqualTo(5), "casings, open hole and the components of the string");
                foreach (AnnularFlowContext context in recording.Contexts)
                {
                    double expected = Math.Min(offset / (0.5 * (context.OuterDiameter - context.InnerDiameter)), 1.0);
                    Assert.That(context.Eccentricity, Is.EqualTo(expected).Within(1e-12), $"hole {context.OuterDiameter}, string {context.InnerDiameter}");
                    Assert.That(context.AngularVelocity, Is.EqualTo(Rpm(90.0)).Within(1e-12));
                    Assert.That(context.ReynoldsNumber, Is.GreaterThanOrEqualTo(0.0));
                    Assert.That(context.ApparentViscosity, Is.EqualTo(0.02).Within(1e-12));
                }
            });
        }

        [Test]
        public void ACentredStillStringKeepsItsFrictionBitForBit()
        {
            // With the correction selected but the string centred and not rotating, the moving string of stage 6
            // gives the same state to the last bit
            HydraulicSubModels plain = HydraulicFixtures.SubModels(0.02);
            HydraulicSubModels corrected = With(plain, new EccentricityRotationCorrection());
            var reference = new MovingWell(plain, 30.0, DownAndUp(2.0, 1.0));
            var well = new MovingWell(corrected, 30.0, DownAndUp(2.0, 1.0), lateral: _ => (0.0, 0.0, 0.0));
            for (int k = 0; k < 250; k++)
            {
                reference.Advance(Step);
                well.Advance(Step);
            }
            Assert.Multiple(() =>
            {
                Assert.That(well.System.PumpNode.Pressure, Is.EqualTo(reference.System.PumpNode.Pressure));
                Assert.That(well.System.BitOutletNode.Pressure, Is.EqualTo(reference.System.BitOutletNode.Pressure));
                Assert.That(well.System.OutletNode.ExternalMassRate, Is.EqualTo(reference.System.OutletNode.ExternalMassRate));
                foreach (double depth in new[] { 500.0, 1500.0, 2600.0, 3900.0 })
                    Assert.That(well.System.AnnulusPressureAt(depth), Is.EqualTo(reference.System.AnnulusPressureAt(depth)), $"annulus at {depth} m");
                Assert.That(well.System.CorrectionMonitor.Any, Is.False);
            });
        }

        [Test]
        public void ARotatingStringRaisesTheAnnularLossToItsSteadyValue()
        {
            // Pumps at 15 kg/s of a 0.05 Pa·s mud, laminar everywhere, Re′ and Ta inside the ranges of the fit: the
            // rotation starts at t = 1 s and reaches 120 rpm at t = 3 s. The higher annular friction first slows the
            // returns while the well packs, and the BHP overshoots once and rings down with the slow mode of the well.
            // Once settled, the well holds the steady state with that rotation (the march of the initial state uses
            // the same corrected friction). On the way the BHP moves smoothly: it never falls below its value without
            // rotation, overshoots by less than half the change, and changes by less than 2 % of it in a step.
            HydraulicSubModels models = With(HydraulicFixtures.SubModels(0.05), new EccentricityRotationCorrection());
            const double massRate = 15.0, step = 0.04, end = 45.0;
            static (double, double, double) Spin(double time)
            {
                double s = Math.Clamp((time - 1.0) / 2.0, 0.0, 1.0);
                return (Rpm(120.0) * s * s * (3.0 - 2.0 * s), 0.0, 0.0);
            }
            var starting = new MovingWell(models, massRate, AtRest, timeStep: step, lateral: Spin);
            var rotating = new MovingWell(models, massRate, AtRest, timeStep: step, lateral: _ => (Rpm(120.0), 0.0, 0.0));
            // The annular friction loss is the BHP above that of the column at rest, the outlet pressure being fixed
            double column = new MovingWell(models, 0.0, AtRest, timeStep: step).System.BitOutletNode.Pressure;
            double still = starting.System.BitOutletNode.Pressure, rotating0 = rotating.System.BitOutletNode.Pressure;
            double highest = double.NegativeInfinity, lowest = double.PositiveInfinity, largestStep = 0.0, previous = still;
            int steps = (int)Math.Round(end / step);
            for (int k = 0; k < steps; k++)
            {
                starting.Advance(step);
                rotating.Advance(step);
                double bhp = starting.System.BitOutletNode.Pressure;
                highest = Math.Max(highest, bhp);
                lowest = Math.Min(lowest, bhp);
                largestStep = Math.Max(largestStep, Math.Abs(bhp - previous));
                previous = bhp;
            }
            double settled = starting.System.BitOutletNode.Pressure, steady = rotating.System.BitOutletNode.Pressure;
            double change = steady - still;
            TestContext.Out.WriteLine($"BHP without rotation {still / 1e5:F4} bar, at 120 rpm {rotating0 / 1e5:F4} → {steady / 1e5:F4} bar (annular friction loss {(still - column) / 1e5:F4} bar × {(steady - column) / (still - column):F4}); started at t = 1 s: {settled / 1e5:F4} bar at {end} s, range {lowest / 1e5:F4} to {highest / 1e5:F4} bar, largest change in a step {largestStep:F0} Pa; SPP {starting.System.PumpNode.Pressure / 1e5:F4} bar (steady {rotating.System.PumpNode.Pressure / 1e5:F4})");
            foreach (string warning in starting.System.CorrectionMonitor.Summaries.Select(summary => summary.Message))
                TestContext.Out.WriteLine(warning);
            Assert.Multiple(() =>
            {
                Assert.That(change, Is.GreaterThan(0.02 * (still - column)), "the rotation raises the annular friction loss");
                Assert.That(steady, Is.EqualTo(rotating0).Within(0.01 * change), "the steady state with rotation holds");
                Assert.That(settled, Is.EqualTo(steady).Within(0.02 * change), "BHP once settled");
                Assert.That(starting.System.PumpNode.Pressure, Is.EqualTo(rotating.System.PumpNode.Pressure).Within(0.02 * change), "SPP once settled");
                Assert.That(lowest, Is.GreaterThan(still - 0.01 * change), "never below the BHP without rotation");
                Assert.That(highest, Is.LessThan(steady + 0.5 * change), "the overshoot of the packing wave");
                Assert.That(largestStep, Is.LessThan(0.02 * change), "no jump");
                Assert.That(starting.System.CorrectionMonitor.Any, Is.False, "inside the fitted ranges");
            });
        }

        [Test]
        public void InputsOutsideTheFittedRangesAreReportedOncePerKind()
        {
            // 30 kg/s of a 0.02 Pa·s mud is turbulent in most of the annulus, Re′ above the 2000 of the rotation fit:
            // the rotation factor is extrapolated there, and the system reports it with its MDs and times
            HydraulicSubModels models = With(HydraulicFixtures.SubModels(0.02), new EccentricityRotationCorrection());
            var well = new MovingWell(models, 30.0, AtRest, lateral: _ => (Rpm(120.0), 0.0, 0.0));
            for (int k = 0; k < 20; k++)
                well.Advance(Step);
            IReadOnlyList<AnnularCorrectionRangeSummary> summaries = well.System.CorrectionMonitor.Summaries;
            foreach (AnnularCorrectionRangeSummary summary in summaries)
                TestContext.Out.WriteLine(summary.Message);
            AnnularCorrectionRangeSummary? rotation = summaries.FirstOrDefault(s => s.Kind == AnnularCorrectionRange.RotationReynoldsNumber);
            Assert.Multiple(() =>
            {
                Assert.That(rotation, Is.Not.Null);
                Assert.That(summaries.Select(s => s.Kind), Is.Unique);
                Assert.That(rotation!.MaximumValue, Is.GreaterThan(EccentricityRotationCorrection.FittedRotationReynoldsNumberMaximum));
                Assert.That(rotation.SubSteps, Is.EqualTo(20));
                Assert.That(rotation.FirstTime, Is.EqualTo(Step).Within(1e-12));
                Assert.That(rotation.LastTime, Is.EqualTo(20 * Step).Within(1e-9));
                Assert.That(rotation.ShallowestDepth, Is.GreaterThanOrEqualTo(0.0));
                Assert.That(rotation.DeepestDepth, Is.LessThanOrEqualTo(HydraulicFixtures.BitDepth + 50.0));
                Assert.That(rotation.DeepestDepth - rotation.ShallowestDepth, Is.GreaterThan(1000.0));
                Assert.That(rotation.Message, Does.Contain("rotation factor was extrapolated"));
            });
        }

        /// <summary>
        /// BHP at the end of each coarsest outer step over <paramref name="duration"/>, with the states of the mechanics
        /// <paramref name="outerStep"/> apart; the hydraulics takes sub-steps of <see cref="MovingStringTests.Step"/>
        /// in every run, so only the interpolation of the motion between the states differs.
        /// </summary>
        private static double[] BottomholePressures(HydraulicSubModels models, Motion motion, Lateral? lateral, double outerStep, double coarsest, double duration, out MovingWell well)
        {
            well = new MovingWell(models, 30.0, motion, lateral: lateral);
            int perSample = (int)Math.Round(coarsest / outerStep);
            int samples = (int)Math.Round(duration / coarsest);
            var result = new double[samples];
            for (int k = 0; k < samples; k++)
            {
                for (int j = 0; j < perSample; j++)
                    well.Advance(outerStep);
                result[k] = well.System.BitOutletNode.Pressure;
            }
            return result;
        }

        [TestCase("axial")]
        [TestCase("whirl")]
        public void TheHydraulicsConvergesWithTheCouplingStep(string motion)
        {
            // States of the mechanics every 0.04, 0.02 and 0.01 s, the hydraulics in sub-steps of 0.01 s in each run:
            // the run at 0.01 s takes the motion at every sub-step, the others interpolate it. Axial: the string
            // oscillates by ±0.3 m at 0.5 Hz (cubic Hermite in time, stage 6). Whirl: an elliptic orbit of 20 by
            // 8 mm at 2 Hz and 120 rpm, so that the eccentricity oscillates at 4 Hz (linear in time, stage 7).
            HydraulicSubModels models = With(HydraulicFixtures.SubModels(0.02), new EccentricityRotationCorrection());
            const double coarsest = 0.04, duration = 2.0;
            Motion axial = time =>
            {
                double w = 2.0 * Math.PI * 0.5;
                return (0.3 * (1.0 - Math.Cos(w * time)), 0.3 * w * Math.Sin(w * time), 0.3 * w * w * Math.Cos(w * time));
            };
            Lateral whirl = time => (Rpm(120.0), 0.020 * Math.Cos(4.0 * Math.PI * time), 0.008 * Math.Sin(4.0 * Math.PI * time));
            Motion prescribed = motion == "axial" ? axial : AtRest;
            Lateral? lateral = motion == "axial" ? null : whirl;
            double[] coarse = BottomholePressures(models, prescribed, lateral, coarsest, coarsest, duration, out MovingWell coarseWell);
            double[] medium = BottomholePressures(models, prescribed, lateral, coarsest / 2.0, coarsest, duration, out MovingWell mediumWell);
            double[] fine = BottomholePressures(models, prescribed, lateral, coarsest / 4.0, coarsest, duration, out MovingWell fineWell);
            double coarseError = coarse.Zip(fine, (c, f) => Math.Abs(c - f)).Max();
            double mediumError = medium.Zip(fine, (m, f) => Math.Abs(m - f)).Max();
            double swing = fine.Max() - fine.Min();
            TestContext.Out.WriteLine($"{motion}: BHP swing {swing / 1e5:F4} bar; largest difference to the run at 0.01 s: {coarseError:F3} Pa at 0.04 s, {mediumError:F3} Pa at 0.02 s, ratio {coarseError / mediumError:F2}; events {coarseWell.System.Events.Count}, {mediumWell.System.Events.Count}, {fineWell.System.Events.Count}");
            Assert.Multiple(() =>
            {
                Assert.That(coarseWell.System.Events.Count + mediumWell.System.Events.Count + fineWell.System.Events.Count, Is.EqualTo(0), "no remapping event, which would come at another sub-step in another run");
                Assert.That(swing, Is.GreaterThan(1000.0), "the motion moves the BHP");
                Assert.That(mediumError, Is.LessThan(0.03 * swing), "small coupling error");
                // Against the run at 0.01 s, an error C·Δt^p gives the ratio (4^p − 1)/(2^p − 1): 3 at first order, 5 at second
                Assert.That(coarseError / mediumError, Is.GreaterThan(4.0), "second order in the coupling step");
            });
        }
    }
}
