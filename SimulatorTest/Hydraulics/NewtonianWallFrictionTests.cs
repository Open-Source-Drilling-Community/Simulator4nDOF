using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Reference values of <see cref="NewtonianWallFriction"/> (section 4.5 of the integration plan): 8μu/D in a
    /// laminar pipe, Lamb's solution in a laminar concentric annulus, the method of Reed and Pilehvari (1993) in
    /// transitional and turbulent flow, and Couette–Poiseuille flow with a moving inner wall. The generic properties are in
    /// <c>Contracts/WallFrictionModelContract</c>.
    /// </summary>
    public class NewtonianWallFrictionTests
    {
        private const double Mu = 0.02, Rho = 1400.0;
        private static readonly NewtonianWallFriction Model = new();

        private static WallFrictionContext Pipe(double u, double diameter = 0.1086, double roughness = 4.6e-5, double wallVelocity = 0.0, double mu = Mu) => new()
        {
            Geometry = FlowGeometry.Pipe,
            BulkVelocity = u,
            OuterWallVelocity = wallVelocity,
            Density = Rho,
            OuterDiameter = diameter,
            Roughness = roughness,
            Rheology = new NewtonianRheology(mu)
        };

        private static WallFrictionContext Annulus(double u, double innerWallVelocity = 0.0, double outerWallVelocity = 0.0) => new()
        {
            Geometry = FlowGeometry.Annulus,
            BulkVelocity = u,
            InnerWallVelocity = innerWallVelocity,
            OuterWallVelocity = outerWallVelocity,
            Density = Rho,
            OuterDiameter = 0.2159,
            InnerDiameter = 0.127,
            Roughness = 4.6e-5,
            Rheology = new NewtonianRheology(Mu)
        };

        /// <summary>Colebrook–White (Darcy factor) by plain fixed-point iteration.</summary>
        private static double ColebrookReference(double re, double relativeRoughness)
        {
            double x = 8.0;
            for (int k = 0; k < 200; k++)
                x = -2.0 * Math.Log10(relativeRoughness / 3.7 + 2.51 * x / re);
            return 1.0 / (x * x);
        }

        /// <summary>
        /// Fanning factor of Reed and Pilehvari (1993) for n = 1, independent of the package: the turbulent factor of
        /// 1/√f = −4·log10(0.27·ε/D_eff + 10^0.1/(Re·√f)) by bisection, the transitional C·Re² with C = 9.4·10⁻⁹/(4.767 − 2.167)²,
        /// and the Churchill blend f = (f_L¹² + (f_Tr⁻⁸ + f_T⁻⁸)^(−12/8))^(1/12).
        /// </summary>
        internal static (double Factor, double Turbulent) ReedPilehvariReference(double re, double relativeRoughness)
        {
            double lo = 0.5, hi = 200.0;
            for (int k = 0; k < 200; k++)
            {
                double x = 0.5 * (lo + hi);
                if (x + 4.0 * Math.Log10(0.27 * relativeRoughness + Math.Pow(10.0, 0.1) / (re / x)) > 0.0)
                    hi = x;
                else
                    lo = x;
            }
            double xt = 0.5 * (lo + hi), turbulent = 1.0 / (xt * xt);
            double laminar = 16.0 / re, transitional = 9.4e-9 / Math.Pow(4.767 - 2.167, 2) * re * re;
            double f1 = Math.Pow(Math.Pow(transitional, -8) + Math.Pow(turbulent, -8), -1.0 / 8.0);
            return (Math.Pow(Math.Pow(laminar, 12) + Math.Pow(f1, 12), 1.0 / 12.0), turbulent);
        }

        [Test]
        public void LaminarPipeStressIsEightMuUOverD()
        {
            const double d = 0.1086;
            Assert.Multiple(() =>
            {
                // Up to Re ≈ 1000 the blend of Reed and Pilehvari is exactly laminar
                foreach (double u in new[] { 1e-4, 0.01, 0.1 })
                {
                    WallShearStresses stresses = Model.Evaluate(Pipe(u, d));
                    Assert.That(Rho * u * d / Mu, Is.LessThan(1000.0));
                    Assert.That(stresses.OuterWall, Is.EqualTo(8.0 * Mu * u / d).Within(1e-13 * Mu * u / d), $"u = {u}");
                    Assert.That(stresses.InnerWall, Is.EqualTo(0.0));
                    Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Laminar));
                }
            });
        }

        [Test]
        public void TurbulentPipeStressFollowsReedPilehvari()
        {
            Assert.Multiple(() =>
            {
                foreach (var (u, d, eps, mu) in new[] { (2.0, 0.1, 4.6e-5, 1e-3), (0.8, 0.0826, 0.0, 5e-3), (4.0, 0.15, 1.5e-4, 2e-3) })
                {
                    double re = Rho * u * d / mu;
                    (double f, _) = ReedPilehvariReference(re, eps / d);
                    WallShearStresses stresses = Model.Evaluate(Pipe(u, d, eps, mu: mu));
                    Assert.That(re, Is.GreaterThan(10000.0));
                    Assert.That(stresses.OuterWall, Is.EqualTo(0.5 * f * Rho * u * u).Within(1e-10 * f * Rho * u * u), $"Re = {re:G4}");
                    Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Turbulent));
                    Assert.That(stresses.TurbulenceWeight, Is.EqualTo(1.0).Within(1e-6));
                    // For n = 1 the turbulent factor is Colebrook–White with slightly different constants
                    Assert.That(4.0 * f, Is.EqualTo(ColebrookReference(re, eps / d)).Within(0.01 * f), $"Re = {re:G4}");
                }
            });
        }

        [Test]
        public void TransitionFollowsTheChurchillBlendOfReedAndPilehvari()
        {
            const double d = 0.1086;
            Assert.Multiple(() =>
            {
                foreach (double re in new[] { 1500.0, 2050.0, 2150.0, 3000.0 })
                {
                    double u = re * Mu / (Rho * d);
                    (double f, _) = ReedPilehvariReference(re, 4.6e-5 / d);
                    double laminar = 8.0 * Mu * u / d;
                    WallShearStresses stresses = Model.Evaluate(Pipe(u, d));
                    // In a pipe the laminar stress is f_L·ρu²/2, so both parts of the stress give f·ρu²/2
                    Assert.That(stresses.OuterWall, Is.EqualTo(0.5 * f * Rho * u * u).Within(1e-10 * laminar), $"Re = {re}");
                    Assert.That(stresses.OuterWall, Is.GreaterThan(laminar), $"Re = {re}");
                    Assert.That(stresses.TurbulenceWeight, Is.EqualTo(1.0 - Math.Pow(16.0 / re / f, 12)).Within(1e-9), $"Re = {re}");
                    // The transition starts at f·Re = 16.1, Re = 2100 in a pipe
                    Assert.That(stresses.Regime, Is.EqualTo(re < 2100.0 ? FlowRegime.Laminar : FlowRegime.Transitional), $"Re = {re}");
                }
            });
        }

        [Test]
        public void LaminarAnnulusMatchesLambsSolution()
        {
            // Lamb: U = G/(8μ)·[(b² + a²) − (b² − a²)/ln(b/a)], and the wall stresses balance G·A.
            const double b = 0.2159 / 2, a = 0.127 / 2;
            double area = Math.PI * (b * b - a * a);
            Assert.Multiple(() =>
            {
                foreach (double u in new[] { 1e-3, 0.05, 0.2 })
                {
                    WallShearStresses stresses = Model.Evaluate(Annulus(u));
                    double pressureGradient = (stresses.InnerWall * 2 * Math.PI * a + stresses.OuterWall * 2 * Math.PI * b) / area;
                    double lambVelocity = pressureGradient / (8.0 * Mu) * ((b * b + a * a) - (b * b - a * a) / Math.Log(b / a));
                    Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Laminar));
                    Assert.That(lambVelocity, Is.EqualTo(u).Within(1e-12 * u), $"u = {u}");
                    Assert.That(stresses.InnerWall, Is.GreaterThan(stresses.OuterWall), "the inner wall carries the higher stress");
                }
            });
        }

        [Test]
        public void TurbulentAnnulusIsReedPilehvariOnTheEffectiveDiameter()
        {
            // Re and ε on D_eff = 2/3·D_h, and the gradient 2f·ρu²/D_h
            const double u = 3.0;
            double dh = 0.2159 - 0.127, effective = 2.0 / 3.0 * dh;
            double re = Rho * u * effective / Mu;
            (double f, _) = ReedPilehvariReference(re, 4.6e-5 / effective);
            WallShearStresses stresses = Model.Evaluate(Annulus(u));
            double frictionForce = (stresses.InnerWall * Math.PI * 0.127 + stresses.OuterWall * Math.PI * 0.2159) / (Math.PI / 4 * (0.2159 * 0.2159 - 0.127 * 0.127));
            Assert.Multiple(() =>
            {
                Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Turbulent));
                Assert.That(stresses.ReynoldsNumber, Is.EqualTo(re).Within(1e-12 * re));
                Assert.That(frictionForce, Is.EqualTo(2.0 * f * Rho * u * u / dh).Within(1e-9 * frictionForce));
            });
        }

        [Test]
        public void LaminarAnnulusWithMovingInnerWallMatchesCouettePoiseuille()
        {
            // Independent reference: μ·(1/r)·(r·u')' = −G on [a, b], u(a) = V_i, u(b) = V_o, solved by central
            // finite differences; U and the wall slopes follow from the discrete profile.
            const double a = 0.127 / 2, b = 0.2159 / 2;
            const int n = 20000;
            Assert.Multiple(() =>
            {
                // Pressure gradients small enough for laminar flow (f·Re ≤ 16.1)
                foreach (var (g, vi, vo) in new[] { (30.0, 0.3, 0.0), (10.0, -0.4, 0.0), (0.0, 0.5, 0.0), (-15.0, 0.2, 0.1) })
                {
                    double h = (b - a) / n;
                    var lower = new double[n + 1]; var diag = new double[n + 1]; var upper = new double[n + 1]; var rhs = new double[n + 1];
                    diag[0] = 1; rhs[0] = vi; diag[n] = 1; rhs[n] = vo;
                    for (int i = 1; i < n; i++)
                    {
                        double r = a + i * h;
                        lower[i] = (r - h / 2) / (h * h);
                        upper[i] = (r + h / 2) / (h * h);
                        diag[i] = -(lower[i] + upper[i]);
                        rhs[i] = -g * r / Mu;
                    }
                    double[] profile = SolveTridiagonal(lower, diag, upper, rhs);
                    double flow = 0.0;
                    for (int i = 0; i < n; i++)
                        flow += 0.5 * h * (profile[i] * (a + i * h) + profile[i + 1] * (a + (i + 1) * h));
                    double meanVelocity = 2.0 * flow / (b * b - a * a);
                    double slopeA = (-3 * profile[0] + 4 * profile[1] - profile[2]) / (2 * h);
                    double slopeB = (3 * profile[n] - 4 * profile[n - 1] + profile[n - 2]) / (2 * h);

                    WallShearStresses stresses = Model.Evaluate(Annulus(meanVelocity, vi, vo));
                    double scale = Mu * (Math.Abs(slopeA) + Math.Abs(slopeB));
                    Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Laminar), $"G = {g}");
                    Assert.That(stresses.InnerWall, Is.EqualTo(Mu * slopeA).Within(1e-6 * scale), $"inner wall, G = {g}, V_i = {vi}");
                    Assert.That(stresses.OuterWall, Is.EqualTo(-Mu * slopeB).Within(1e-6 * scale), $"outer wall, G = {g}, V_i = {vi}");
                }
            });
        }

        [Test]
        public void PipeStressDependsOnTheVelocityRelativeToTheWall()
        {
            Assert.Multiple(() =>
            {
                foreach (var (u, wall) in new[] { (0.1, 0.04), (2.5, 0.7), (-1.0, 0.5), (3.0, 3.0) })
                {
                    WallShearStresses moving = Model.Evaluate(Pipe(u, wallVelocity: wall));
                    WallShearStresses still = Model.Evaluate(Pipe(u - wall));
                    Assert.That(moving.OuterWall, Is.EqualTo(still.OuterWall).Within(1e-12 * Math.Abs(still.OuterWall) + 1e-15), $"u = {u}, wall = {wall}");
                }
            });
        }

        private static double[] SolveTridiagonal(double[] lower, double[] diag, double[] upper, double[] rhs)
        {
            int n = diag.Length;
            var c = new double[n]; var d = new double[n]; var x = new double[n];
            c[0] = upper[0] / diag[0]; d[0] = rhs[0] / diag[0];
            for (int i = 1; i < n; i++)
            {
                double m = diag[i] - lower[i] * c[i - 1];
                c[i] = upper[i] / m;
                d[i] = (rhs[i] - lower[i] * d[i - 1]) / m;
            }
            x[n - 1] = d[n - 1];
            for (int i = n - 2; i >= 0; i--)
                x[i] = d[i] - c[i] * x[i + 1];
            return x;
        }
    }
}
