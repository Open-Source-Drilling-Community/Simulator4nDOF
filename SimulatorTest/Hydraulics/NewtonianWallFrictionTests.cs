using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Reference values of <see cref="NewtonianWallFriction"/> (section 4.5 of the integration plan): 8μu/D in a
    /// laminar pipe, Lamb's solution in a laminar concentric annulus, Colebrook–White in turbulent flow, and
    /// Couette–Poiseuille flow with a moving inner wall. The generic properties are in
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

        /// <summary>Colebrook–White by plain fixed-point iteration, independent of the production solver.</summary>
        private static double ColebrookReference(double re, double relativeRoughness)
        {
            double x = 8.0;
            for (int k = 0; k < 200; k++)
                x = -2.0 * Math.Log10(relativeRoughness / 3.7 + 2.51 * x / re);
            return 1.0 / (x * x);
        }

        [Test]
        public void LaminarPipeStressIsEightMuUOverD()
        {
            const double d = 0.1086;
            Assert.Multiple(() =>
            {
                foreach (double u in new[] { 1e-4, 0.01, 0.1, 0.25 })
                {
                    WallShearStresses stresses = Model.Evaluate(Pipe(u, d));
                    Assert.That(Rho * u * d / Mu, Is.LessThan(2100.0));
                    Assert.That(stresses.OuterWall, Is.EqualTo(8.0 * Mu * u / d).Within(1e-13 * Mu * u / d), $"u = {u}");
                    Assert.That(stresses.InnerWall, Is.EqualTo(0.0));
                    Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Laminar));
                }
            });
        }

        [Test]
        public void TurbulentPipeStressFollowsColebrookWhite()
        {
            Assert.Multiple(() =>
            {
                foreach (var (u, d, eps, mu) in new[] { (2.0, 0.1, 4.6e-5, 1e-3), (0.8, 0.0826, 0.0, 5e-3), (4.0, 0.15, 1.5e-4, 2e-3) })
                {
                    double re = Rho * u * d / mu;
                    double f = ColebrookReference(re, eps / d);
                    WallShearStresses stresses = Model.Evaluate(Pipe(u, d, eps, mu: mu));
                    Assert.That(re, Is.GreaterThan(4000.0));
                    Assert.That(stresses.OuterWall, Is.EqualTo(f * Rho * u * u / 8.0).Within(1e-12 * f * Rho * u * u), $"Re = {re:G4}");
                    Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Turbulent));
                    Assert.That(ColebrookWhite.FrictionFactor(re, eps / d), Is.EqualTo(f).Within(1e-13 * f));
                }
            });
        }

        [Test]
        public void TransitionBlendsLaminarAndTurbulentStresses()
        {
            const double d = 0.1086;
            double u = 3000.0 * Mu / (Rho * d);   // Re = 3000
            double weight = (3000.0 - 2100.0) / 1900.0;
            double laminar = 8.0 * Mu * u / d;
            double turbulent = ColebrookReference(3000.0, 4.6e-5 / d) * Rho * u * u / 8.0;
            WallShearStresses stresses = Model.Evaluate(Pipe(u, d));
            Assert.Multiple(() =>
            {
                Assert.That(stresses.OuterWall, Is.EqualTo((1.0 - weight) * laminar + weight * turbulent).Within(1e-11 * laminar));
                Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Transitional));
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
        public void TurbulentAnnulusIsDarcyWeisbachOnTheHydraulicDiameter()
        {
            const double u = 3.0;
            double dh = 0.2159 - 0.127;
            double re = Rho * u * dh / Mu;
            double f = ColebrookReference(re, 4.6e-5 / dh);
            WallShearStresses stresses = Model.Evaluate(Annulus(u));
            double frictionForce = (stresses.InnerWall * Math.PI * 0.127 + stresses.OuterWall * Math.PI * 0.2159) / (Math.PI / 4 * (0.2159 * 0.2159 - 0.127 * 0.127));
            Assert.Multiple(() =>
            {
                Assert.That(re, Is.GreaterThan(4000.0));
                Assert.That(frictionForce, Is.EqualTo(f * Rho * u * u / (2.0 * dh)).Within(1e-12 * frictionForce));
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
                // Pressure gradients small enough for laminar flow (Re < 2100)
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
