using System.Reflection;
using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using OSDC.DotnetLibraries.Drilling.Rheology;
using FlowRegime = NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction.FlowRegime;
using PackageFriction = OSDC.DotnetLibraries.Drilling.Rheology.ConduitFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 4 of the integration plan, non-Newtonian wall friction, through the <c>OSDC.DotnetLibraries.Drilling.Rheology</c>
    /// package. The package tests its own physics; these tests check the simulator's adapters, its friction model and the
    /// factory. The generic properties are in <c>Contracts/RheologyModelContract</c> and <c>Contracts/WallFrictionModelContract</c>.
    /// </summary>
    public class NonNewtonianFrictionTests
    {
        private const double Density = 1400.0;
        private const double PipeDiameter = 0.1086;
        private const double HoleDiameter = 0.2159;
        private const double StringDiameter = 0.127;

        /// <summary>Herschel–Bulkley fits at two pressures and three temperatures, thinning with temperature as muds do.</summary>
        internal static RheologyProviderFromFits MudFits()
        {
            var fits = new List<RheologyFit>();
            foreach (double p in new[] { 1e5, 5e7 })
                foreach (double t in new[] { 300.0, 350.0, 420.0 })
                {
                    double thinning = Math.Exp(-(t - 300.0) / 80.0) * (1.0 + p / 2e8);
                    fits.Add(new RheologyFit(p, t, new HerschelBulkleyRheology(6.0 * thinning, 0.4 * thinning, 0.65 + (t - 300.0) / 2000.0)));
                }
            return new RheologyProviderFromFits(fits);
        }

        private static WallFrictionContext Context(IRheologyModel rheology, FlowGeometry geometry, double velocity, double roughness = 4.6e-5) => new()
        {
            Geometry = geometry,
            BulkVelocity = velocity,
            Density = Density,
            OuterDiameter = geometry == FlowGeometry.Pipe ? PipeDiameter : HoleDiameter,
            InnerDiameter = geometry == FlowGeometry.Pipe ? 0.0 : StringDiameter,
            Roughness = roughness,
            Rheology = rheology
        };

        private static double HydraulicDiameter(FlowGeometry geometry) => geometry == FlowGeometry.Pipe ? PipeDiameter : HoleDiameter - StringDiameter;

        /// <summary>F_w = (τ_i·P_i + τ_o·P_o)/A [N/m³], as the solver core forms it.</summary>
        private static double Force(WallShearStresses stresses, FlowGeometry geometry)
        {
            double inner = geometry == FlowGeometry.Pipe ? 0.0 : StringDiameter;
            double outer = geometry == FlowGeometry.Pipe ? PipeDiameter : HoleDiameter;
            return (stresses.InnerWall * Math.PI * inner + stresses.OuterWall * Math.PI * outer) / (Math.PI / 4.0 * (outer * outer - inner * inner));
        }

        [Test]
        public void BinghamLaminarPipeFlowFollowsBuckinghamReiner()
        {
            var rheology = new BinghamRheology(8.0, 0.025);
            // The law itself, down to 1 mm/s; the laminar flow curve, which ApparentPowerLaw does not use
            var model = new GeneralizedNewtonianWallFriction { RegularizationVelocity = 0.0, Method = ConduitFrictionMethod.ReedPilehvari };
            Assert.Multiple(() =>
            {
                foreach (double velocity in new[] { 1e-3, 0.01, 0.1, 0.5 })
                {
                    WallShearStresses stresses = model.Evaluate(Context(rheology, FlowGeometry.Pipe, velocity));
                    Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Laminar), $"u = {velocity}");
                    // 8v/D = (τw/μp)·(1 − 4ξ/3 + ξ⁴/3), ξ = τy/τw
                    double tauW = stresses.OuterWall;
                    double xi = 8.0 / tauW;
                    double nominal = tauW / 0.025 * (1.0 - 4.0 / 3.0 * xi + Math.Pow(xi, 4) / 3.0);
                    Assert.That(nominal, Is.EqualTo(8.0 * velocity / PipeDiameter).Within(0.01).Percent, $"u = {velocity}");
                    Assert.That(stresses.InnerWall, Is.EqualTo(0.0));
                }
            });
        }

        /// <summary>
        /// Mean velocity of laminar flow at a wall stress, by direct midpoint integration of the Rabinowitsch–Mooney moments
        /// with the shear rate found by bisection: an independent reference for the package's flow curves.
        /// </summary>
        private static double ReferenceVelocity(IRheologyModel law, FlowGeometry geometry, double wallStress)
        {
            double ShearRate(double tau)
            {
                if (tau <= law.YieldStress)
                    return 0.0;
                double low = 0.0, high = 1.0;
                while (law.ShearStress(high) < tau)
                    high *= 2.0;
                for (int i = 0; i < 100; i++)
                {
                    double middle = 0.5 * (low + high);
                    if (law.ShearStress(middle) < tau) low = middle; else high = middle;
                }
                return 0.5 * (low + high);
            }
            const int steps = 4000;
            int order = geometry == FlowGeometry.Pipe ? 2 : 1;
            double h = wallStress / steps, moment = 0.0;
            for (int i = 0; i < steps; i++)
            {
                double tau = (i + 0.5) * h;
                moment += Math.Pow(tau, order) * ShearRate(tau) * h;
            }
            // pipe: 8v/D = 4·I₂/τw³; narrow slot: 12v/D_h = 3·I₁/τw²
            return geometry == FlowGeometry.Pipe
                ? PipeDiameter / 8.0 * 4.0 * moment / Math.Pow(wallStress, 3)
                : HydraulicDiameter(geometry) / 12.0 * 3.0 * moment / Math.Pow(wallStress, 2);
        }

        [Test]
        public void QuemadaPipeAndAnnulusFlowMatchTheReferenceCases()
        {
            // The law itself, at low velocities too; the laminar flow curve, which ApparentPowerLaw does not use
            var model = new GeneralizedNewtonianWallFriction { RegularizationVelocity = 0.0, Method = ConduitFrictionMethod.ReedPilehvari };
            // a general Quemada fluid, and the Casson case χ = 0, p = ½ with τ_y = η∞·γ̇c = 0.5 Pa
            var cases = new[] { new QuemadaRheology(0.05, 20.0, 0.8, 0.2), new QuemadaRheology(0.02, 25.0, 0.5, 0.0) };
            Assert.Multiple(() =>
            {
                foreach (QuemadaRheology rheology in cases)
                    foreach (FlowGeometry geometry in new[] { FlowGeometry.Pipe, FlowGeometry.Annulus })
                        foreach (double wallStress in new[] { 0.8, 1.5, 3.0 })
                        {
                            double velocity = ReferenceVelocity(rheology, geometry, wallStress);
                            WallShearStresses stresses = model.Evaluate(Context(rheology, geometry, velocity));
                            string label = $"χ = {rheology.Chi}, {geometry}, τw = {wallStress}";
                            Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Laminar), label);
                            Assert.That(stresses.OuterWall, Is.EqualTo(wallStress).Within(0.05).Percent, label);
                        }
            });
        }

        [Test]
        public void FrictionForceIsRegularisedNearRestAndTendsToTheYieldGradientWithout()
        {
            var rheology = new HerschelBulkleyRheology(6.0, 0.3, 0.6);
            var regularised = new GeneralizedNewtonianWallFriction { HoldsYieldStress = false };
            var holding = new GeneralizedNewtonianWallFriction();
            var exact = new GeneralizedNewtonianWallFriction { RegularizationVelocity = 0.0 };
            double uReg = GeneralizedNewtonianWallFriction.DefaultRegularizationVelocity;
            Assert.Multiple(() =>
            {
                foreach (FlowGeometry geometry in new[] { FlowGeometry.Pipe, FlowGeometry.Annulus })
                {
                    double yieldGradient = 4.0 * 6.0 / HydraulicDiameter(geometry);
                    // without regularisation: ±4τ_y/D_h as u → 0±, zero at rest
                    Assert.That(Force(exact.Evaluate(Context(rheology, geometry, 1e-9)), geometry), Is.EqualTo(yieldGradient).Within(0.1).Percent, $"{geometry}");
                    Assert.That(Force(exact.Evaluate(Context(rheology, geometry, -1e-9)), geometry), Is.EqualTo(-yieldGradient).Within(0.1).Percent, $"{geometry}");
                    Assert.That(Force(exact.Evaluate(Context(rheology, geometry, 0.0)), geometry), Is.EqualTo(0.0));
                    // regularised: linear below u_reg, the law's own stress above
                    double atReg = Force(exact.Evaluate(Context(rheology, geometry, uReg)), geometry);
                    Assert.That(atReg, Is.GreaterThan(yieldGradient));
                    Assert.That(Force(regularised.Evaluate(Context(rheology, geometry, 0.25 * uReg)), geometry), Is.EqualTo(0.25 * atReg).Within(1e-9).Percent, $"{geometry}");
                    Assert.That(Force(regularised.Evaluate(Context(rheology, geometry, -0.5 * uReg)), geometry), Is.EqualTo(-0.5 * atReg).Within(1e-9).Percent, $"{geometry}");
                    Assert.That(Force(regularised.Evaluate(Context(rheology, geometry, 3.0 * uReg)), geometry),
                        Is.EqualTo(Force(exact.Evaluate(Context(rheology, geometry, 3.0 * uReg)), geometry)), $"{geometry}");
                    Assert.That(Force(regularised.Evaluate(Context(rheology, geometry, 0.0)), geometry), Is.EqualTo(0.0));
                    Assert.That(regularised.Evaluate(Context(rheology, geometry, 0.0)).YieldStress, Is.EqualTo(0.0));
                    // by default only the part above the yield stress is regularised, and the jump is reported for the solver
                    Assert.That(Force(holding.Evaluate(Context(rheology, geometry, 0.25 * uReg)), geometry),
                        Is.EqualTo(yieldGradient + 0.25 * (atReg - yieldGradient)).Within(1e-9).Percent, $"{geometry}");
                    Assert.That(Force(holding.Evaluate(Context(rheology, geometry, -1e-9)), geometry), Is.EqualTo(-yieldGradient).Within(1e-3).Percent, $"{geometry}");
                    Assert.That(Force(holding.Evaluate(Context(rheology, geometry, 0.0)), geometry), Is.EqualTo(0.0));
                    Assert.That(holding.Evaluate(Context(rheology, geometry, 0.0)).YieldStress, Is.EqualTo(6.0));
                }
                Assert.Throws<ArgumentOutOfRangeException>(() => _ = new GeneralizedNewtonianWallFriction { RegularizationVelocity = -1e-3 });
            });
        }

        [Test]
        public void WallShearStressHasNoJumpAcrossRegimeChanges()
        {
            var model = new GeneralizedNewtonianWallFriction();
            var rheologies = new (string Name, IRheologyModel Model)[]
            {
                ("Herschel–Bulkley", new HerschelBulkleyRheology(5.0, 0.05, 0.7)),
                ("Bingham", new BinghamRheology(3.0, 0.01)),
                ("fits", MudFits().At(2e7, 330.0))
            };
            Assert.Multiple(() =>
            {
                foreach (var (name, rheology) in rheologies)
                    foreach (FlowGeometry geometry in new[] { FlowGeometry.Pipe, FlowGeometry.Annulus })
                    {
                        var regimes = new HashSet<FlowRegime>();
                        double previous = model.Evaluate(Context(rheology, geometry, 0.1)).OuterWall;
                        // steps of 0.2 % in velocity from 0.1 to 20 m/s: the stress rises by at most a few per cent a step
                        for (double u = 0.1 * 1.002; u < 20.0; u *= 1.002)
                        {
                            WallShearStresses stresses = model.Evaluate(Context(rheology, geometry, u));
                            regimes.Add(stresses.Regime);
                            Assert.That(stresses.OuterWall, Is.GreaterThanOrEqualTo(previous).And.LessThanOrEqualTo(previous * 1.03), $"{name}, {geometry}, u = {u:G5}");
                            previous = stresses.OuterWall;
                        }
                        Assert.That(regimes, Is.EquivalentTo(new[] { FlowRegime.Laminar, FlowRegime.Transitional, FlowRegime.Turbulent }), $"{name}, {geometry}");
                    }
            });
        }

        [Test]
        public void HerschelBulkleyAndQuemadaLossesMatchTheReferencesInPipesAndAnnuli([Values] ConduitFrictionMethod method)
        {
            // The friction force the core forms from the wall stresses is the package's pressure gradient, computed here
            // with the exact (untabulated) laminar flow curve
            var model = new GeneralizedNewtonianWallFriction { Method = method };
            Assert.Multiple(() =>
            {
                foreach (LawRheology rheology in new LawRheology[] { new HerschelBulkleyRheology(5.0, 0.3, 0.65), new QuemadaRheology(0.01, 20.0, 0.8, 0.2) })
                    foreach (FlowGeometry geometry in new[] { FlowGeometry.Pipe, FlowGeometry.Annulus })
                    {
                        Conduit conduit = geometry == FlowGeometry.Pipe ? Conduit.Pipe(PipeDiameter) : Conduit.Annulus(HoleDiameter, StringDiameter);
                        var curve = new ExactLaminarFlowCurve(rheology.Law, conduit.Shape);
                        foreach (double velocity in new[] { -2.5, 0.05, 0.5, 2.5, 6.0 })
                        {
                            double expected = PackageFriction.Evaluate(curve, conduit, Density, velocity, 4.6e-5, method).PressureGradient;
                            double force = Force(model.Evaluate(Context(rheology, geometry, velocity)), geometry);
                            Assert.That(force, Is.EqualTo(expected).Within(0.01).Percent, $"{rheology.Law.GetType().Name}, {geometry}, u = {velocity}");
                        }
                    }
            });
        }

        [Test]
        public void NewtonianLimitMatchesNewtonianWallFrictionInLaminarAndTurbulentFlow()
        {
            // The Newtonian law always uses the method of Reed and Pilehvari
            var rheology = new NewtonianRheology(0.02);
            var generalized = new GeneralizedNewtonianWallFriction { Method = ConduitFrictionMethod.ReedPilehvari };
            var newtonian = new NewtonianWallFriction();
            Assert.Multiple(() =>
            {
                // laminar pipe: the same Hagen–Poiseuille law
                Assert.That(generalized.Evaluate(Context(rheology, FlowGeometry.Pipe, 0.2)).OuterWall,
                    Is.EqualTo(newtonian.Evaluate(Context(rheology, FlowGeometry.Pipe, 0.2)).OuterWall).Within(1e-6).Percent);
                // laminar annulus: the narrow slot against Lamb's exact solution, within 2 % at D_i/D_o = 0.59
                Assert.That(Force(generalized.Evaluate(Context(rheology, FlowGeometry.Annulus, 0.2)), FlowGeometry.Annulus),
                    Is.EqualTo(Force(newtonian.Evaluate(Context(rheology, FlowGeometry.Annulus, 0.2)), FlowGeometry.Annulus)).Within(2).Percent);
                // turbulent, smooth walls: both laws take the Reed–Pilehvari factor at n′ = 1 on D_eff
                foreach (FlowGeometry geometry in new[] { FlowGeometry.Pipe, FlowGeometry.Annulus })
                {
                    WallShearStresses a = generalized.Evaluate(Context(rheology, geometry, 6.0, 0.0));
                    WallShearStresses b = newtonian.Evaluate(Context(rheology, geometry, 6.0, 0.0));
                    Assert.That(a.Regime, Is.EqualTo(FlowRegime.Turbulent), $"{geometry}");
                    Assert.That(Force(a, geometry), Is.EqualTo(Force(b, geometry)).Within(1e-4).Percent, $"{geometry}");
                }
            });
        }

        private static WallFrictionContext Moving(IRheologyModel rheology, double velocity, double stringVelocity, double holeVelocity = 0.0,
            double stringDiameter = StringDiameter, double roughness = 4.6e-5) => new()
        {
            Geometry = FlowGeometry.Annulus,
            BulkVelocity = velocity,
            InnerWallVelocity = stringVelocity,
            OuterWallVelocity = holeVelocity,
            Density = Density,
            OuterDiameter = HoleDiameter,
            InnerDiameter = stringDiameter,
            Roughness = roughness,
            Rheology = rheology
        };

        [Test]
        public void LaminarClingingOfANewtonianFluidMatchesCouettePoiseuille()
        {
            // The friction of the moving string over that of a still one, from the exact solution of NewtonianWallFriction. The
            // narrow slot changes both by the same factor, so the ratio must be exact at every diameter ratio
            var rheology = new NewtonianRheology(0.05);
            var generalized = new GeneralizedNewtonianWallFriction();
            var newtonian = new NewtonianWallFriction();
            const double still = 0.2;
            Assert.Multiple(() =>
            {
                foreach (double ratio in new[] { 0.3, 0.5, 0.7, 0.9 })
                {
                    double d = ratio * HoleDiameter;
                    double Total(IWallFrictionModel model, double u, double v)
                    {
                        WallShearStresses stresses = model.Evaluate(Moving(rheology, u, v, stringDiameter: d));
                        Assert.That(stresses.Regime, Is.EqualTo(FlowRegime.Laminar));
                        return stresses.InnerWall * d + stresses.OuterWall * HoleDiameter;
                    }
                    foreach (var (u, v) in new[] { (0.2, 0.3), (0.2, -0.3), (0.0, 0.4), (-0.1, 0.3) })
                        Assert.That(Total(generalized, u, v) / Total(generalized, still, 0.0),
                            Is.EqualTo(Total(newtonian, u, v) / Total(newtonian, still, 0.0)).Within(1e-4).Percent, $"κ = {ratio}, u = {u}, V = {v}");
                    // a fluid dragged along at k·V has no pressure gradient
                    double k = GeneralizedNewtonianWallFriction.LaminarClingingConstant(d, HoleDiameter);
                    Assert.That(Total(generalized, k * 0.4, 0.4), Is.EqualTo(0.0).Within(1e-12), $"κ = {ratio}");
                    Assert.That(k, Is.InRange(0.0, 0.5), $"κ = {ratio}");
                }
            });
        }

        [Test]
        public void TurbulentFlowDragsEachWallAtItsOwnRelativeVelocity()
        {
            var model = new GeneralizedNewtonianWallFriction();
            var newtonian = new NewtonianWallFriction();
            Assert.Multiple(() =>
            {
                foreach (IRheologyModel rheology in new IRheologyModel[] { new NewtonianRheology(0.005), new HerschelBulkleyRheology(2.0, 0.05, 0.7), MudFits().At(2e7, 400.0) })
                    foreach (var (u, v) in new[] { (5.0, 1.0), (5.0, -1.0), (-4.0, 2.0) })
                    {
                        WallShearStresses moving = model.Evaluate(Moving(rheology, u, v));
                        Assert.That(moving.Regime, Is.EqualTo(FlowRegime.Turbulent), $"{rheology.GetType().Name}, u = {u}, V = {v}");
                        // The turbulence weight 1 − (f_L/f)¹² of the blend is within 10⁻⁷ of 1 here
                        Assert.That(moving.InnerWall, Is.EqualTo(model.Evaluate(Context(rheology, FlowGeometry.Annulus, u - v)).InnerWall).Within(1e-5).Percent, $"{rheology.GetType().Name}, string, u = {u}, V = {v}");
                        Assert.That(moving.OuterWall, Is.EqualTo(model.Evaluate(Context(rheology, FlowGeometry.Annulus, u)).OuterWall).Within(1e-5).Percent, $"{rheology.GetType().Name}, hole, u = {u}, V = {v}");
                    }
                // the Newtonian law takes one friction factor at the mean relative velocity for both walls: close, not equal. It
                // always uses the method of Reed and Pilehvari
                var water = new NewtonianRheology(0.005);
                var reedPilehvari = new GeneralizedNewtonianWallFriction { Method = ConduitFrictionMethod.ReedPilehvari };
                foreach (var (u, v) in new[] { (5.0, 1.0), (5.0, -1.0), (-4.0, 2.0) })
                    Assert.That(Force(reedPilehvari.Evaluate(Moving(water, u, v, roughness: 0.0)), FlowGeometry.Annulus),
                        Is.EqualTo(Force(newtonian.Evaluate(Moving(water, u, v, roughness: 0.0)), FlowGeometry.Annulus)).Within(5).Percent, $"u = {u}, V = {v}");
            });
        }

        [Test]
        public void WallsMovingTogetherGiveTheFrictionOfTheRelativeVelocity()
        {
            var model = new GeneralizedNewtonianWallFriction();
            Assert.Multiple(() =>
            {
                foreach (IRheologyModel rheology in new IRheologyModel[] { new HerschelBulkleyRheology(5.0, 0.05, 0.7), MudFits().At(2e7, 330.0) })
                    foreach (double relative in new[] { 0.005, 0.3, 2.0, 6.0 })
                        Assert.That(model.Evaluate(Moving(rheology, 0.5 + relative, 0.5, 0.5)).OuterWall,
                            Is.EqualTo(model.Evaluate(Context(rheology, FlowGeometry.Annulus, relative)).OuterWall).Within(1e-9).Percent, $"{rheology.GetType().Name}, {relative} m/s");
            });
        }

        [Test]
        public void TheFrictionOfAMovingStringHasNoJump()
        {
            // Across the regimes, zero relative velocity at either wall and a string starting from rest
            var model = new GeneralizedNewtonianWallFriction();
            Assert.Multiple(() =>
            {
                foreach (var (name, rheology) in new (string, IRheologyModel)[]
                    { ("Herschel–Bulkley", new HerschelBulkleyRheology(5.0, 0.05, 0.7)), ("Bingham", new BinghamRheology(3.0, 0.01)), ("fits", MudFits().At(2e7, 400.0)) })
                {
                    double scale = Force(model.Evaluate(Context(rheology, FlowGeometry.Annulus, 4.0)), FlowGeometry.Annulus);
                    var regimes = new HashSet<FlowRegime>();
                    foreach (double v in new[] { -2.0, -0.5, -1e-6, 1e-6, 0.5, 2.0 })
                        for (double u = -4.0; u <= 4.0; u += 0.0037)
                        {
                            WallShearStresses here = model.Evaluate(Moving(rheology, u, v));
                            regimes.Add(here.Regime);
                            double force = Force(here, FlowGeometry.Annulus);
                            Assert.That(Force(model.Evaluate(Moving(rheology, u + 1e-7, v)), FlowGeometry.Annulus), Is.EqualTo(force).Within(1e-4 * scale), $"{name}, u = {u:G5}, V = {v}");
                            Assert.That(Force(model.Evaluate(Moving(rheology, u, v + 1e-7)), FlowGeometry.Annulus), Is.EqualTo(force).Within(1e-4 * scale), $"{name}, u = {u:G5}, V = {v}");
                        }
                    Assert.That(regimes, Is.EquivalentTo(new[] { FlowRegime.Laminar, FlowRegime.Transitional, FlowRegime.Turbulent }), name);
                }
            });
        }

        [Test]
        public void AClosedStringMovingInAnAnnulusMeetsMoreFrictionThanTheMeanWallVelocityGives()
        {
            // Surge without circulation: a closed string of D_i/D_o = ½ displaces u = −V·κ²/(1 − κ²) = −V/3. The perimeter-weighted
            // mean wall velocity, V/3, was used before; the relative velocity is then 2V/3
            var model = new GeneralizedNewtonianWallFriction();
            const double d = 0.5 * HoleDiameter;
            double Total(WallShearStresses s) => (s.InnerWall * d + s.OuterWall * HoleDiameter) / (d + HoleDiameter);
            (double Ratio, FlowRegime Regime) Compare(IRheologyModel rheology, double v)
            {
                WallShearStresses now = model.Evaluate(Moving(rheology, -v / 3.0, v, stringDiameter: d));
                double before = Total(model.Evaluate(Moving(rheology, -2.0 * v / 3.0, 0.0, stringDiameter: d)));
                return (Total(now) / before, now.Regime);
            }
            var laminar = Compare(new NewtonianRheology(0.05), 0.3);
            var mud = Compare(new HerschelBulkleyRheology(5.0, 0.3, 0.65), 0.3);
            var turbulent = Compare(new HerschelBulkleyRheology(0.5, 0.02, 0.8), 5.0);
            TestContext.Out.WriteLine($"friction over that of the mean wall velocity: Newtonian {laminar}, Herschel–Bulkley {mud}, thin Herschel–Bulkley {turbulent}");
            Assert.Multiple(() =>
            {
                Assert.That(laminar.Regime, Is.EqualTo(FlowRegime.Laminar));
                Assert.That(laminar.Ratio, Is.EqualTo(1.082).Within(0.001));
                Assert.That(mud.Regime, Is.EqualTo(FlowRegime.Laminar));
                Assert.That(mud.Ratio, Is.InRange(1.0, 1.082), "less than proportional for a shear-thinning fluid");
                Assert.That(turbulent.Regime, Is.EqualTo(FlowRegime.Turbulent));
                Assert.That(turbulent.Ratio, Is.InRange(1.2, 1.5));
            });
        }

        [Test]
        public void FitsAreReproducedAtTheirConditionsAndInterpolatedBetween()
        {
            RheologyProviderFromFits provider = MudFits();
            var model = new GeneralizedNewtonianWallFriction();
            Assert.Multiple(() =>
            {
                foreach (RheologyFit fit in provider.Fits)
                {
                    double atFit = model.Evaluate(Context(provider.At(fit.Pressure, fit.Temperature), FlowGeometry.Annulus, 1.0)).OuterWall;
                    Assert.That(atFit, Is.EqualTo(model.Evaluate(Context(fit.Rheology, FlowGeometry.Annulus, 1.0)).OuterWall).Within(1e-10).Percent);
                }
                // halfway in temperature along the low-pressure level: the mean of the two fits' stresses at the same velocity
                double low = model.Evaluate(Context(provider.Fits[0].Rheology, FlowGeometry.Pipe, 1.0)).OuterWall;
                double high = model.Evaluate(Context(provider.Fits[1].Rheology, FlowGeometry.Pipe, 1.0)).OuterWall;
                Assert.That(model.Evaluate(Context(provider.At(1e5, 325.0), FlowGeometry.Pipe, 1.0)).OuterWall, Is.EqualTo(0.5 * (low + high)).Within(1e-10).Percent);
                // beyond the measured temperatures the end values are held
                Assert.That(model.Evaluate(Context(provider.At(1e5, 250.0), FlowGeometry.Pipe, 1.0)).OuterWall, Is.EqualTo(low).Within(1e-10).Percent);
                // a single fit is returned as it is
                var single = new RheologyProviderFromFits(new[] { provider.Fits[0] });
                Assert.That(single.At(9e7, 500.0), Is.SameAs(provider.Fits[0].Rheology));
            });
        }

        [Test]
        public void LawsAndTheFrictionModelValidateTheirInputs()
        {
            Assert.Multiple(() =>
            {
                Assert.Throws<ArgumentOutOfRangeException>(() => new BinghamRheology(-1.0, 0.02));
                Assert.Throws<ArgumentOutOfRangeException>(() => new PowerLawRheology(0.5, 0.0));
                Assert.Throws<ArgumentOutOfRangeException>(() => new HerschelBulkleyRheology(5.0, -0.5, 0.6));
                // p(√χ − 1)/(√χ + 1) < −½: the stress would decrease with the shear rate
                Assert.Throws<ArgumentOutOfRangeException>(() => new QuemadaRheology(0.01, 20.0, 0.9, 0.0));
                Assert.Throws<ArgumentOutOfRangeException>(() => new RobertsonStiffRheology(0.5, 0.0, 2.0));
                Assert.Throws<ArgumentException>(() => new GeneralizedNewtonianWallFriction().Evaluate(new WallFrictionContext()));
                Assert.Throws<ArgumentException>(() => new RheologyProviderFromFits(Array.Empty<RheologyFit>()));
            });
        }

        [Test]
        public void EveryRheologyModelPassesTheRheologyContract()
        {
            // every public rheology of the simulator has a contract fixture; the fixtures run the contract itself
            Type[] rheologies = typeof(IRheologyModel).Assembly.GetTypes()
                .Where(type => typeof(IRheologyModel).IsAssignableFrom(type) && type.IsClass && !type.IsAbstract && type.IsPublic)
                .ToArray();
            MethodInfo create = typeof(Contracts.RheologyModelContract).GetMethod("CreateModel", BindingFlags.Instance | BindingFlags.NonPublic)!;
            Type[] covered = typeof(Contracts.RheologyModelContract).Assembly.GetTypes()
                .Where(type => type.IsSubclassOf(typeof(Contracts.RheologyModelContract)) && !type.IsAbstract)
                .Select(type => create.Invoke(Activator.CreateInstance(type), null)!.GetType())
                .ToArray();
            Assert.That(rheologies, Has.Length.GreaterThanOrEqualTo(7));
            Assert.That(rheologies, Is.SubsetOf(covered));
        }

        private static FlowCurveTable Table(double pressure, double temperature, Func<double, double> shearStress) => new()
        {
            Pressure = new GaussianDrillingProperty { GaussianValue = new GaussianDistribution { Mean = pressure } },
            Temperature = new GaussianDrillingProperty { GaussianValue = new GaussianDistribution { Mean = temperature } },
            RheometerMeasurements = new[] { 5.11, 10.22, 170.3, 340.6, 510.9, 1021.8 }
                .Select(rate => new RheometerMeasurement { IsoNewtonianShearRate = rate, IsoNewtonianShearStress = shearStress(rate) })
                .ToList()
        };

        /// <summary>Rheometer flow curves of a Herschel–Bulkley mud at two pressures and two temperatures.</summary>
        internal static FlowCurve MudFlowCurve() => new()
        {
            TableValues = new List<FlowCurveTable>
            {
                Table(1e5, 300.0, rate => 6.0 + 0.4 * Math.Pow(rate, 0.65)),
                Table(1e5, 360.0, rate => 4.0 + 0.25 * Math.Pow(rate, 0.68)),
                Table(5e7, 300.0, rate => 7.5 + 0.5 * Math.Pow(rate, 0.65)),
                Table(5e7, 360.0, rate => 5.0 + 0.3 * Math.Pow(rate, 0.68)),
            }
        };

        [Test]
        public void FlowCurvesAreFittedPerPressureAndTemperature()
        {
            RheologyProviderFromFits provider = RheologyProviderFromFits.FromFlowCurve(MudFlowCurve(), HydraulicRheologyModel.HerschelBulkley);
            Assert.Multiple(() =>
            {
                Assert.That(provider.Fits, Has.Count.EqualTo(4));
                var first = (HerschelBulkleyRheology)provider.Fits[0].Rheology;
                Assert.That(first.YieldStress, Is.EqualTo(6.0).Within(1e-3).Percent);
                Assert.That(first.Consistency, Is.EqualTo(0.4).Within(1e-3).Percent);
                Assert.That(first.FlowIndex, Is.EqualTo(0.65).Within(1e-6));
                Assert.That(provider.Fits[3].Pressure, Is.EqualTo(5e7));
                Assert.That(provider.Fits[3].Temperature, Is.EqualTo(360.0));
                Assert.That(RheologyProviderFromFits.FromFlowCurve(MudFlowCurve(), HydraulicRheologyModel.Bingham).Fits[0].Rheology, Is.TypeOf<BinghamRheology>());
                Assert.That(RheologyProviderFromFits.FromFlowCurve(MudFlowCurve(), HydraulicRheologyModel.PowerLaw).Fits[0].Rheology, Is.TypeOf<PowerLawRheology>());
                Assert.That(RheologyProviderFromFits.FromFlowCurve(MudFlowCurve(), HydraulicRheologyModel.Quemada).Fits[0].Rheology, Is.TypeOf<QuemadaRheology>());
                Assert.That(RheologyProviderFromFits.FromFlowCurve(MudFlowCurve(), HydraulicRheologyModel.RobertsonStiff).Fits[0].Rheology, Is.TypeOf<RobertsonStiffRheology>());
                Assert.Throws<InvalidOperationException>(() => RheologyProviderFromFits.FromFlowCurve(new FlowCurve(), HydraulicRheologyModel.HerschelBulkley));
            });
        }

        [Test]
        public void TheFitsOfOneMudGiveTheSameLossesInTheMeasuredRange()
        {
            // Robertson–Stiff and Quemada fits of a Herschel–Bulkley mud: the laws differ by a few per cent at the rheometer
            // speeds, so the losses do too, in laminar and in turbulent flow. With the laminar flow curve: ApparentPowerLaw takes the
            // Herschel–Bulkley law at the wall shear rate of a power law and the other laws at their local slope
            var model = new GeneralizedNewtonianWallFriction { Method = ConduitFrictionMethod.ReedPilehvari };
            IRheologyModel Fit(HydraulicRheologyModel law) => RheologyProviderFromFits.FromFlowCurve(MudFlowCurve(), law).At(2e7, 330.0);
            IRheologyModel reference = Fit(HydraulicRheologyModel.HerschelBulkley);
            Assert.Multiple(() =>
            {
                foreach (HydraulicRheologyModel law in new[] { HydraulicRheologyModel.RobertsonStiff, HydraulicRheologyModel.Quemada })
                {
                    IRheologyModel fitted = Fit(law);
                    foreach (FlowGeometry geometry in new[] { FlowGeometry.Pipe, FlowGeometry.Annulus })
                        foreach (double velocity in new[] { -1.0, 0.5, 1.0, 2.0, 4.0 })
                        {
                            double expected = Force(model.Evaluate(Context(reference, geometry, velocity)), geometry);
                            Assert.That(Force(model.Evaluate(Context(fitted, geometry, velocity)), geometry), Is.EqualTo(expected).Within(5).Percent, $"{law}, {geometry}, u = {velocity}");
                        }
                }
            });
        }

        [Test]
        public void AFlowCurveWithTooFewShearRatesIsRejected()
        {
            FlowCurve flowCurve = MudFlowCurve();
            foreach (FlowCurveTable table in flowCurve.TableValues)
                table.RheometerMeasurements = table.RheometerMeasurements.Take(3).ToList();
            Assert.DoesNotThrow(() => RheologyProviderFromFits.FromFlowCurve(flowCurve, HydraulicRheologyModel.RobertsonStiff));
            Assert.Throws<InvalidOperationException>(() => RheologyProviderFromFits.FromFlowCurve(flowCurve, HydraulicRheologyModel.Quemada));
        }

        [Test]
        public void DrillingFluidFitsAreMappedWithTheirPropertyNames()
        {
            // DrillingFluid names K "HerschelBulkleyViscosityInfty" and n "HerschelBulkleyConsistencyIndex"
            var fits = new[]
            {
                new GenericRheologicalModel { RheologicalModelUsed = RheologicalModelsEnum.HerschelBulkley, Pressure = 1e5, Temperature = 300.0, HerschelBulkleyYieldStress = 6.0, HerschelBulkleyViscosityInfty = 0.4, HerschelBulkleyConsistencyIndex = 0.65 },
                new GenericRheologicalModel { RheologicalModelUsed = RheologicalModelsEnum.Bingham, Pressure = 1e5, Temperature = 300.0, BinghamYieldStress = 9.0, BinghamViscosityInfty = 0.02 },
                new GenericRheologicalModel { RheologicalModelUsed = RheologicalModelsEnum.HerschelBulkley, Pressure = 1e5, Temperature = 350.0, HerschelBulkleyYieldStress = 4.0, HerschelBulkleyViscosityInfty = 0.3, HerschelBulkleyConsistencyIndex = 0.7 },
            };
            RheologyProviderFromFits provider = RheologyProviderFromFits.FromDrillingFluidFits(fits, HydraulicRheologyModel.HerschelBulkley);
            Assert.Multiple(() =>
            {
                Assert.That(provider.Fits, Has.Count.EqualTo(2));
                var first = (HerschelBulkleyRheology)provider.Fits[0].Rheology;
                Assert.That(first.YieldStress, Is.EqualTo(6.0));
                Assert.That(first.Consistency, Is.EqualTo(0.4));
                Assert.That(first.FlowIndex, Is.EqualTo(0.65));
                Assert.Throws<InvalidOperationException>(() => RheologyProviderFromFits.FromDrillingFluidFits(fits, HydraulicRheologyModel.Quemada));
                // DrillingFluid can return τ_y < 0; such a fit is refused
                fits[0].HerschelBulkleyYieldStress = -0.5;
                Assert.Throws<InvalidOperationException>(() => RheologyProviderFromFits.FromDrillingFluidFits(fits, HydraulicRheologyModel.HerschelBulkley));
            });
        }

        [Test]
        public void FactoryBuildsTheNonNewtonianModelsFromTheFlowCurves()
        {
            Simulator.DataModel.Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled);
            Assert.Multiple(() =>
            {
                foreach (HydraulicRheologyModel model in new[] { HydraulicRheologyModel.Bingham, HydraulicRheologyModel.PowerLaw, HydraulicRheologyModel.HerschelBulkley, HydraulicRheologyModel.Quemada, HydraulicRheologyModel.RobertsonStiff })
                {
                    configuration.HydraulicRheologyModel = model;
                    // without flow curves there is nothing to fit
                    configuration.DrillingFluidDescription.FlowCurve = null!;
                    Assert.Throws<InvalidOperationException>(() => HydraulicSubModelFactory.Create(configuration), $"{model} without flow curves");
                    configuration.DrillingFluidDescription.FlowCurve = MudFlowCurve();
                    HydraulicSubModels subModels = HydraulicSubModelFactory.Create(configuration);
                    Assert.That(subModels.Rheology, Is.TypeOf<RheologyProviderFromFits>(), $"{model}");
                    Assert.That(subModels.PipeFriction, Is.TypeOf<GeneralizedNewtonianWallFriction>(), $"{model}");
                    Assert.That(subModels.AnnulusFriction, Is.TypeOf<GeneralizedNewtonianWallFriction>(), $"{model}");
                }
            });
        }
    }
}
