using System.Runtime.CompilerServices;
using MathNet.Numerics.LinearAlgebra;
using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Groundwork of the transient hydraulic model: shared PVT law, hydrostatic reference, conventions
    /// and coupling mode.
    /// </summary>
    public class GroundworkTests
    {
        private static readonly double G = Constants.GravitationalAcceleration;

        // ----------------------------------------------------------------------------------------------
        // Helpers
        // ----------------------------------------------------------------------------------------------

        private static GaussianDrillingProperty Value(double? mean) =>
            new() { GaussianValue = new GaussianDistribution { Mean = mean } };

        /// <summary>A deviated well: vertical to 800 m, then building to about 70°.</summary>
        private static SimulatorTrajectory DeviatedTrajectory()
        {
            var drillString = (SimulatorDrillString)RuntimeHelpers.GetUninitializedObject(typeof(SimulatorDrillString));
            drillString.ElementLength = Enumerable.Repeat(30.0, 150).ToList();
            drillString.RelativeNodeDepth = Enumerable.Range(0, 151).Select(i => i * 30.0).ToList();
            var stations = new List<SurveyStation>
            {
                new() { MD = 0, Inclination = 0.0, Azimuth = 0.0, TVD = 0 },
                new() { MD = 800, Inclination = 0.2, Azimuth = 0.5, TVD = 790 },
                new() { MD = 2000, Inclination = 0.8, Azimuth = 0.9, TVD = 1700 },
                new() { MD = 4500, Inclination = 1.2, Azimuth = 1.0, TVD = 2600 },
            };
            return new SimulatorTrajectory(drillString, new Trajectory { SurveyStationList = stations });
        }

        /// <summary>Irregular node abscissae that start below the inlet, as the string nodes do.</summary>
        private static double[] IrregularAbscissae(double length)
        {
            var abscissae = new List<double> { 150.0 };
            double step = 17.0;
            while (abscissae[^1] + step < length)
            {
                abscissae.Add(abscissae[^1] + step);
                step = step > 40.0 ? 13.0 : step + 4.5;
            }
            abscissae.Add(length);
            return abscissae.ToArray();
        }

        // ----------------------------------------------------------------------------------------------
        // Polynomial PVT law
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void PolynomialPvtIsEquation16WhereTheRegressionIsPhysical()
        {
            var (a, b, c, d, e, f) = PolynomialPvtCoefficients.Default;
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            Assert.Multiple(() =>
            {
                foreach (double p in new[] { 1e5, 2e7, 6e7, 1e8 })
                    foreach (double t in new[] { 280.0, 320.0, 380.0, 420.0 })
                    {
                        Assert.That(pvt.IsGuarded(p, t), Is.False, $"guarded at ({p} Pa, {t} K)");
                        LiquidPvtState state = pvt.Evaluate(p, t);
                        double rho = a + b * t + c * p + d * p * t + e * p * p + f * p * p * t;
                        Assert.That(state.Density, Is.EqualTo(rho).Within(1e-12 * rho));
                        Assert.That(state.DensityPressureDerivative, Is.EqualTo(c + d * t + 2.0 * (e + f * t) * p).Within(1e-12 * state.DensityPressureDerivative));
                        Assert.That(state.DensityTemperatureDerivative, Is.EqualTo(b + d * p + f * p * p).Within(1e-12 * Math.Abs(state.DensityTemperatureDerivative)));
                    }
            });
        }

        [Test]
        public void DefaultPvtCoefficientsAreInKelvin()
        {
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            var (_, _, c, d, _, _) = PolynomialPvtCoefficients.Default;
            LiquidPvtState state = pvt.Evaluate(HydraulicConventions.AtmosphericPressure, 293.15);
            double soundSpeed = 1.0 / Math.Sqrt(state.DensityPressureDerivative);
            Assert.Multiple(() =>
            {
                Assert.That(state.Density, Is.InRange(1700.0, 1760.0));
                Assert.That(soundSpeed, Is.InRange(1000.0, 2500.0), "a drilling-fluid sound speed at 293.15 K");
                Assert.That(c + d * 20.0, Is.LessThan(0.0), "read as 20 °C, the polynomial gives a negative compressibility");
            });
        }

        [Test]
        public void PvtGuardKeepsTheCompressibilityPositiveEverywhere()
        {
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            int guarded = 0;
            Assert.Multiple(() =>
            {
                for (double p = 0.0; p <= 4.0e8; p += 1.0e7)
                    for (double t = 200.0; t <= 650.0; t += 15.0)
                    {
                        if (pvt.IsGuarded(p, t)) guarded++;
                        Assert.That(pvt.Evaluate(p, t).DensityPressureDerivative, Is.GreaterThanOrEqualTo(pvt.MinimumDensityPressureDerivative), $"({p} Pa, {t} K)");
                    }
            });
            Assert.That(guarded, Is.GreaterThan(0), "the grid reaches the guarded region");
        }

        [Test]
        public void PvtGuardIsContinuousWithContinuousDerivatives()
        {
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            var (_, _, c, d, e, f) = PolynomialPvtCoefficients.Default;
            const double t = 473.15;
            // At this temperature E + F·T < 0: the polynomial's ∂ρ/∂p falls to the floor at p*.
            double guardPressure = (pvt.MinimumDensityPressureDerivative - (c + d * t)) / (2.0 * (e + f * t));
            Assert.That(guardPressure, Is.InRange(5e7, 1.5e8));
            const double h = 1e-2;
            LiquidPvtState below = pvt.Evaluate(guardPressure - h, t);
            LiquidPvtState above = pvt.Evaluate(guardPressure + h, t);
            Assert.Multiple(() =>
            {
                Assert.That(pvt.IsGuarded(guardPressure - h, t), Is.False);
                Assert.That(pvt.IsGuarded(guardPressure + h, t), Is.True);
                Assert.That(above.Density - below.Density, Is.EqualTo(2.0 * h * pvt.MinimumDensityPressureDerivative).Within(1e-9));
                Assert.That(above.DensityPressureDerivative, Is.EqualTo(below.DensityPressureDerivative).Within(1e-12));
                Assert.That(above.DensityTemperatureDerivative, Is.EqualTo(below.DensityTemperatureDerivative).Within(1e-9));
            });
        }

        [Test]
        public void TemperatureAtDensityInvertsThePolynomial()
        {
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            foreach (double p in new[] { 1e5, 3e7 })
                foreach (double t in new[] { 290.0, 350.0 })
                    Assert.That(pvt.TemperatureAtDensity(pvt.Density(p, t), p), Is.EqualTo(t).Within(1e-9));
        }

        // ----------------------------------------------------------------------------------------------
        // PVT coefficients from the drilling-fluid description
        // ----------------------------------------------------------------------------------------------

        private static Brine CreateBrine() => new()
        {
            MassFraction = Value(0.3),
            MassDensity = Value(1200),
            PVTParameters = new BrinePVTParameters
            {
                S0 = Value(1050), S1 = Value(700), S2 = Value(-100), S3 = Value(50),
                Bw = Value(-0.45), Cw = Value(-1.0e-6), Dw = Value(5.0e-9), Ew = Value(1.5e-14), Fw = Value(-3e-17)
            }
        };

        private static BaseOil CreateBaseOil() => new()
        {
            MassFraction = Value(0.7),
            MassDensity = Value(820),
            PVTParameters = new BaseOilPVTParameters
            {
                A0 = Value(1050), B0 = Value(-0.7), C0 = Value(-2.0e-6), D0 = Value(9.0e-9), E0 = Value(3.0e-14), F0 = Value(-7e-17)
            }
        };

        [Test]
        public void FluidPvtParametersTakePrecedenceOverTheComposition()
        {
            var fluid = new DrillingFluidDescription
            {
                FluidPVTParameters = new FluidPVTParameters { A0 = Value(1500), B0 = Value(-0.6), C0 = Value(-1.2e-6), D0 = Value(5.5e-9), E0 = Value(2.0e-14), F0 = Value(-5e-17) },
                DrillingFluidComposition = new DrillingFluidComposition { BrineProperies = CreateBrine(), BaseOilProperies = CreateBaseOil() }
            };
            Assert.That(DrillingFluidPvt.ResolveCoefficients(fluid), Is.EqualTo(new PolynomialPvtCoefficients(1500, -0.6, -1.2e-6, 5.5e-9, 2.0e-14, -5e-17)));
        }

        [Test]
        public void IncompletePvtDataGiveNoCoefficients()
        {
            var incomplete = new DrillingFluidDescription
            {
                FluidPVTParameters = new FluidPVTParameters { A0 = Value(1500), B0 = Value(-0.6), C0 = Value(null), D0 = Value(5.5e-9), E0 = Value(2.0e-14), F0 = Value(-5e-17) },
                DrillingFluidComposition = new DrillingFluidComposition { BrineProperies = CreateBrine(), BaseOilProperies = CreateBaseOil() }
            };
            var noBaseOil = new DrillingFluidDescription
            {
                DrillingFluidComposition = new DrillingFluidComposition { BrineProperies = CreateBrine() }
            };
            Assert.Multiple(() =>
            {
                Assert.That(DrillingFluidPvt.ResolveCoefficients(incomplete), Is.Null);
                Assert.That(DrillingFluidPvt.ResolveCoefficients(noBaseOil), Is.Null);
                Assert.That(DrillingFluidPvt.ResolveCoefficients(new DrillingFluidDescription()), Is.Null);
                Assert.That(DrillingFluidPvt.ResolveCoefficients(null), Is.Null);
            });
        }

        [Test]
        public void BrineAndBaseOilMixingReproducesTheFormerFormula()
        {
            var fluid = new DrillingFluidDescription
            {
                DrillingFluidComposition = new DrillingFluidComposition { BrineProperies = CreateBrine(), BaseOilProperies = CreateBaseOil() }
            };
            // Former formula, kept as is (see the remarks of DrillingFluidPvt.MixBrineAndBaseOil):
            // "volume" = density / mass fraction, brine A = S0 + S1·χ + S2·χ² + S3·χ³ with χ the brine mass fraction.
            double oilVolume = 820 / 0.7, brineVolume = 1200 / 0.3;
            double oil = oilVolume / (oilVolume + brineVolume), brine = 1.0 - oil;
            double aBrine = 1050 + 700 * 0.3 - 100 * 0.3 * 0.3 + 50 * 0.3 * 0.3 * 0.3;
            PolynomialPvtCoefficients? mixed = DrillingFluidPvt.ResolveCoefficients(fluid);
            Assert.That(mixed, Is.Not.Null);
            var (a, b, c, d, e, f) = mixed!.Value;
            Assert.Multiple(() =>
            {
                Assert.That(a, Is.EqualTo(oil * 1050 + brine * aBrine).Within(1e-9));
                Assert.That(b, Is.EqualTo(oil * -0.7 + brine * -0.45).Within(1e-15));
                Assert.That(c, Is.EqualTo(oil * -2.0e-6 + brine * -1.0e-6).Within(1e-20));
                Assert.That(d, Is.EqualTo(oil * 9.0e-9 + brine * 5.0e-9).Within(1e-22));
                Assert.That(e, Is.EqualTo(oil * 3.0e-14 + brine * 1.5e-14).Within(1e-27));
                Assert.That(f, Is.EqualTo(oil * -7e-17 + brine * -3e-17).Within(1e-30));
            });
        }

        // ----------------------------------------------------------------------------------------------
        // Hydrostatic reference: zero-flow case of the steady-state march
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void ConstantDensityHydrostaticsEqualRhoGTvdInADeviatedWell()
        {
            SimulatorTrajectory trajectory = DeviatedTrajectory();
            const double rho = 1450.0, surfacePressure = 1.0e5;
            var march = new SteadyStateMarch(new ConstantDensityPvt(rho), new UniformTemperature(300.0));

            FlowPath stringInterior = FlowPath.Downward(trajectory.VerticalDepthAt, 0.0, 4500.0);
            double[] s = IrregularAbscissae(stringInterior.Length);
            FlowPathProfile down = march.AtRest(stringInterior, s, surfacePressure, FlowPathEnd.Inlet);

            FlowPath annulus = FlowPath.Upward(trajectory.VerticalDepthAt, 4500.0, 0.0);
            double[] sUp = s.Select(x => annulus.Length - x).Reverse().ToArray();
            FlowPathProfile up = march.AtRest(annulus, sUp, surfacePressure, FlowPathEnd.Outlet);

            Assert.Multiple(() =>
            {
                for (int i = 0; i < s.Length; i++)
                {
                    double tvd = trajectory.VerticalDepthAt(s[i]);
                    double expected = surfacePressure + rho * G * tvd;
                    Assert.That(down.VerticalDepth[i], Is.EqualTo(tvd));
                    Assert.That(down.Pressure[i], Is.EqualTo(expected).Within(1e-10 * expected), $"string at MD {s[i]} m");
                    int j = s.Length - 1 - i;
                    Assert.That(up.Pressure[j], Is.EqualTo(expected).Within(1e-10 * expected), $"annulus at MD {s[i]} m");
                }
            });
        }

        [Test]
        public void ConstantCompressibilityHydrostaticsMatchTheExponentialSolution()
        {
            // dp/dz = g·(ρ₀ + (p − p₀)/c²)  ⇒  p + ρ₀c² − p₀ = (p_s + ρ₀c² − p₀)·exp(g·(z − z_s)/c²).
            // A low sound speed makes the density change by a third over the well.
            SimulatorTrajectory trajectory = DeviatedTrajectory();
            const double rho0 = 1000.0, p0 = 1.0e5, c = 300.0, surfacePressure = 2.0e5;
            var march = new SteadyStateMarch(new ConstantCompressibilityPvt(rho0, p0, c), new UniformTemperature(300.0));
            FlowPath path = FlowPath.Downward(trajectory.VerticalDepthAt, 0.0, 4500.0);
            double[] s = IrregularAbscissae(path.Length);
            FlowPathProfile profile = march.AtRest(path, s, surfacePressure);
            Assert.Multiple(() =>
            {
                for (int i = 0; i < s.Length; i++)
                {
                    double q = (surfacePressure + rho0 * c * c - p0) * Math.Exp(G * trajectory.VerticalDepthAt(s[i]) / (c * c));
                    double expected = q - rho0 * c * c + p0;
                    Assert.That(profile.Pressure[i], Is.EqualTo(expected).Within(1e-9 * expected), $"MD {s[i]} m");
                }
            });
        }

        [Test]
        public void HydrostaticMarchIsFourthOrderInTheStepLength()
        {
            SimulatorTrajectory trajectory = DeviatedTrajectory();
            const double rho0 = 1000.0, p0 = 1.0e5, c = 300.0;
            var pvt = new ConstantCompressibilityPvt(rho0, p0, c);
            FlowPath path = FlowPath.Downward(trajectory.VerticalDepthAt, 0.0, 4500.0);
            double exact = (p0 + rho0 * c * c - p0) * Math.Exp(G * trajectory.VerticalDepthAt(4500.0) / (c * c)) - rho0 * c * c + p0;
            double[] steps = { 1125.0, 562.5, 281.25, 140.625 };
            double[] errors = steps
                .Select(h => Math.Abs(new SteadyStateMarch(pvt, new UniformTemperature(300.0), h).AtRest(path, new[] { path.Length }, p0).Pressure[0] - exact))
                .ToArray();
            for (int i = 1; i < errors.Length; i++)
            {
                double order = Math.Log2(errors[i - 1] / errors[i]);
                Assert.That(order, Is.InRange(3.7, 4.3), $"observed order between steps {steps[i - 1]} m and {steps[i]} m (errors {errors[i - 1]:G3} and {errors[i]:G3} Pa)");
            }
        }

        [Test]
        public void PvtHydrostaticsConvergeWithTheStepLength()
        {
            SimulatorTrajectory trajectory = DeviatedTrajectory();
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            var thermal = new LinearGeothermalTemperature(283.15, 0.03);
            FlowPath path = FlowPath.Downward(trajectory.VerticalDepthAt, 0.0, 4500.0);
            double[] bottom = { path.Length };
            double reference = new SteadyStateMarch(pvt, thermal, 0.5).AtRest(path, bottom, 1.0e5).Pressure[0];

            // Coarse steps, so that the error stays above round-off
            double[] steps = { 1125.0, 562.5, 281.25, 140.625 };
            double[] errors = steps.Select(h => Math.Abs(new SteadyStateMarch(pvt, thermal, h).AtRest(path, bottom, 1.0e5).Pressure[0] - reference)).ToArray();
            for (int i = 1; i < errors.Length; i++)
                Assert.That(errors[i - 1] / errors[i], Is.GreaterThan(8.0), $"error ratio between steps {steps[i - 1]} m and {steps[i]} m (errors {errors[i - 1]:G3} and {errors[i]:G3} Pa)");

            // The default step is far below what the reference needs, at every node
            double[] s = IrregularAbscissae(path.Length);
            FlowPathProfile fine = new SteadyStateMarch(pvt, thermal, 0.5).AtRest(path, s, 1.0e5);
            FlowPathProfile standard = new SteadyStateMarch(pvt, thermal).AtRest(path, s, 1.0e5);
            Assert.That(standard.Pressure, Is.EqualTo(fine.Pressure).Within(1e-3));
            Assert.That(reference, Is.InRange(4.2e7, 4.8e7), "bottom pressure of a 2600 m TVD column of 1.7 to 1.8 sg mud");
        }

        [Test]
        public void HydrostaticPressureDependsOnTheVerticalDepthOnly()
        {
            SimulatorTrajectory trajectory = DeviatedTrajectory();
            var march = new SteadyStateMarch(new PolynomialPvt(PolynomialPvtCoefficients.Default), new LinearGeothermalTemperature(283.15, 0.03));
            double bottomTvd = trajectory.VerticalDepthAt(4500.0);
            FlowPathProfile deviated = march.AtRest(FlowPath.Downward(trajectory.VerticalDepthAt, 0.0, 4500.0), new[] { 4500.0 }, 1.0e5);
            FlowPathProfile vertical = march.AtRest(new FlowPath(bottomTvd, z => z), new[] { bottomTvd }, 1.0e5);
            Assert.That(deviated.Pressure[0], Is.EqualTo(vertical.Pressure[0]).Within(1e-3));
            Assert.That(deviated.Temperature[0], Is.EqualTo(283.15 + 0.03 * bottomTvd).Within(1e-9));
        }

        [Test]
        public void MarchingBackFromTheOutletRecoversTheInletPressure()
        {
            SimulatorTrajectory trajectory = DeviatedTrajectory();
            var march = new SteadyStateMarch(new PolynomialPvt(PolynomialPvtCoefficients.Default), new LinearGeothermalTemperature(283.15, 0.03));
            FlowPath path = FlowPath.Downward(trajectory.VerticalDepthAt, 150.0, 4500.0);
            double[] s = { 0.0, 1000.0, path.Length };
            FlowPathProfile down = march.AtRest(path, s, 3.0e6, FlowPathEnd.Inlet);
            FlowPathProfile up = march.AtRest(path, s, down.Pressure[^1], FlowPathEnd.Outlet);
            Assert.That(up.Pressure, Is.EqualTo(down.Pressure).Within(1e-3));
        }

        [Test]
        public void EveryRequestedPointIsFilled()
        {
            SimulatorTrajectory trajectory = DeviatedTrajectory();
            var march = new SteadyStateMarch(new PolynomialPvt(PolynomialPvtCoefficients.Default), new LinearGeothermalTemperature(283.15, 0.03));
            FlowPath path = FlowPath.Downward(trajectory.VerticalDepthAt, 0.0, 4500.0);
            double[] s = { 0.0, 0.0, 12.5, 4499.0, 4500.0, 4500.0 };
            FlowPathProfile profile = march.AtRest(path, s, 1.0e5);
            Assert.Multiple(() =>
            {
                Assert.That(profile.Abscissa, Is.EqualTo(s));
                Assert.That(profile.Pressure[0], Is.EqualTo(1.0e5));
                Assert.That(profile.Pressure[1], Is.EqualTo(1.0e5));
                Assert.That(profile.Pressure[5], Is.EqualTo(profile.Pressure[4]));
                for (int i = 0; i < s.Length; i++)
                {
                    Assert.That(double.IsFinite(profile.Pressure[i]) && profile.Pressure[i] > 0.0, $"pressure at s = {s[i]}");
                    Assert.That(profile.Density[i], Is.EqualTo(new PolynomialPvt(PolynomialPvtCoefficients.Default).Density(profile.Pressure[i], profile.Temperature[i])));
                }
            });
        }

        [Test]
        public void MarchRejectsUnorderedOrOutOfRangeAbscissae()
        {
            var march = new SteadyStateMarch(new ConstantDensityPvt(1000.0), new UniformTemperature(300.0));
            var path = new FlowPath(100.0, s => s);
            Assert.Throws<ArgumentException>(() => march.AtRest(path, new[] { 10.0, 5.0 }, 1e5));
            Assert.Throws<ArgumentOutOfRangeException>(() => march.AtRest(path, new[] { 10.0, 150.0 }, 1e5));
            Assert.Throws<ArgumentOutOfRangeException>(() => march.AtRest(path, new[] { -1.0 }, 1e5));
            Assert.Throws<ArgumentOutOfRangeException>(() => march.AtRest(path, new[] { 10.0 }, -1e5));
        }

        // ----------------------------------------------------------------------------------------------
        // Conventions and configuration
        // ----------------------------------------------------------------------------------------------

        [Test]
        public void EcdUsesGaugePressureAndIsNotReportedNearTheSurface()
        {
            double p = HydraulicConventions.AtmosphericPressure + 1500.0 * G * 2000.0;
            Assert.Multiple(() =>
            {
                Assert.That(HydraulicConventions.EquivalentCirculatingDensity(p, 2000.0), Is.EqualTo(1500.0).Within(1e-9));
                Assert.That(HydraulicConventions.EquivalentCirculatingDensity(p, 9.9), Is.NaN);
                Assert.That(HydraulicConventions.EquivalentCirculatingDensity(p, 0.0, 0.0), Is.NaN);
                Assert.That(HydraulicConventions.EquivalentCirculatingDensity(p, 9.9, 5.0), Is.Not.NaN);
            });
        }

        [Test]
        public void FlowRateSetPointsAreConvertedAtPumpSuctionConditions()
        {
            var pvt = new PolynomialPvt(PolynomialPvtCoefficients.Default);
            double massRate = HydraulicConventions.MassRateFromSuctionFlowRate(0.03, pvt, 293.15);
            Assert.That(massRate, Is.EqualTo(0.03 * pvt.Density(101325.0, 293.15)));
        }

        [Test]
        public void HydraulicCouplingIsOffByDefault()
        {
            var configuration = new Configuration
            {
                SensorDistanceFromBit = 63,
                SleeveDistancesFromBit = Vector<double>.Build.Dense(0),
                FluidDensity = 1500,
                BitDepth = 0, HoleDepth = 0, TopOfStringPosition = 0, SurfaceRPM = 0, TopOfStringVelocity = 0,
                DrillString = new DrillString(),
                DrillingFluidDescription = new DrillingFluidDescription(),
                BitRadius = 0.1
            };
            Assert.Multiple(() =>
            {
                Assert.That(new Config().HydraulicCouplingMode, Is.EqualTo(HydraulicCouplingMode.Off));
                Assert.That(configuration.HydraulicCouplingMode, Is.EqualTo(HydraulicCouplingMode.Off));
            });
        }
    }
}
