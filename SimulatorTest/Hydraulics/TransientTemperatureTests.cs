using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 12 of the integration plan: the transient temperature (derivation note D5). The parts first (film coefficients,
    /// radial conduction in the rock, mixture properties), then a circulating well against the
    /// analytical steady solution of Holmes and Swift, the heat balance of a well with every source on, the heating at the
    /// bit nozzles, the mass balance, the simulator's interface and a moving string.
    /// </summary>
    [TestFixture]
    public class TransientTemperatureTests
    {
        private const double SurfaceTemperature = 288.15;
        private const double GeothermalGradient = 0.03;
        private const double InletTemperature = 293.15;

        // ------------------------------------------------------------------------------------------------
        // Parts
        // ------------------------------------------------------------------------------------------------

        [Test]
        public void GnielinskiGivesTheLaminarAndTurbulentNusseltNumbersOfAPipe()
        {
            var model = new GnielinskiConvection();
            const double diameter = 0.1, k = 0.6, c = 4180.0, rho = 1000.0, mu = 0.001;
            ConvectionContext Context(double velocity) => new()
            {
                Geometry = FlowGeometry.Pipe,
                BulkVelocity = velocity,
                Density = rho,
                OuterDiameter = diameter,
                Rheology = new NewtonianRheology(mu),
                SpecificHeatCapacity = c,
                ThermalConductivity = k
            };
            // Laminar, Re = 1000
            double laminar = model.FilmCoefficients(Context(1000.0 * mu / (rho * diameter))).OuterWall;
            // Turbulent, Re = 10⁵, Pr = 6.97: Gnielinski's correlation written out
            double reynolds = 1e5, prandtl = c * mu / k;
            double f = Math.Pow(0.79 * Math.Log(reynolds) - 1.64, -2.0);
            double nusselt = f / 8.0 * (reynolds - 1000.0) * prandtl / (1.0 + 12.7 * Math.Sqrt(f / 8.0) * (Math.Pow(prandtl, 2.0 / 3.0) - 1.0));
            double turbulent = model.FilmCoefficients(Context(reynolds * mu / (rho * diameter))).OuterWall;
            // Dittus–Boelter, 0.023·Re^0.8·Pr^0.4, lies about 20 % lower in this range
            double dittusBoelter = 0.023 * Math.Pow(reynolds, 0.8) * Math.Pow(prandtl, 0.4) * k / diameter;
            Assert.Multiple(() =>
            {
                Assert.That(laminar, Is.EqualTo(GnielinskiConvection.LaminarPipeNusselt * k / diameter).Within(1e-12));
                Assert.That(turbulent, Is.EqualTo(nusselt * k / diameter).Within(1e-9 * turbulent));
                Assert.That(turbulent, Is.EqualTo(dittusBoelter).Within(0.25 * dittusBoelter));
            });
        }

        [Test]
        public void MixturesWeightTheHeatCapacityByMass()
        {
            HydraulicSubModels mud = HydraulicFixtures.SubModels(0.02);
            var water = new FluidThermalProperties(4180.0, 0.6);
            var fluids = new FluidSet(new[]
            {
                new HydraulicFluid("mud", mud.LiquidPvt, mud.Rheology),
                new HydraulicFluid("water", mud.LiquidPvt, mud.Rheology, water)
            });
            var fallback = new FluidThermalProperties(2000.0, 0.8);
            Assert.Multiple(() =>
            {
                Assert.That(fluids.SpecificHeatCapacity(300.0, new[] { 1.0, 0.0 }, fallback), Is.EqualTo(2000.0));
                Assert.That(fluids.SpecificHeatCapacity(300.0, new[] { 0.0, 1.0 }, fallback), Is.EqualTo(4180.0));
                Assert.That(fluids.SpecificHeatCapacity(300.0, new[] { 0.25, 0.75 }, fallback), Is.EqualTo(0.25 * 2000.0 + 0.75 * 4180.0).Within(1e-9));
                // Same densities here, so the volume-weighted conductivity is the mass-weighted one
                Assert.That(fluids.ThermalConductivity(1e5, 300.0, new[] { 0.5, 0.5 }, fallback), Is.EqualTo(0.7).Within(1e-12));
            });
        }

        [Test]
        public void FluidPropertiesComeFromTheFluidDescription()
        {
            var description = new DrillingFluidDescription
            {
                SpecificHeatCapacity = new SpecificHeatCapacity { HeatCapacityAtZeroKelvin = Gaussian(1500.0), Slope = Gaussian(2.0) },
                ThermalConductivity = new ThermalConductivity { ThermalConductivityAtZeroKelvin = Gaussian(0.5), Slope = Gaussian(5e-4) }
            };
            FluidThermalProperties properties = FluidThermalProperties.FromDescription(description);
            FluidThermalProperties missing = FluidThermalProperties.FromDescription(new DrillingFluidDescription());
            Assert.Multiple(() =>
            {
                Assert.That(properties.SpecificHeatCapacity(300.0), Is.EqualTo(2100.0).Within(1e-9));
                Assert.That(properties.ThermalConductivity(300.0), Is.EqualTo(0.65).Within(1e-12));
                Assert.That(missing.SpecificHeatCapacity(300.0), Is.EqualTo(FluidThermalProperties.DefaultSpecificHeatCapacity));
                Assert.That(missing.ThermalConductivity(300.0), Is.EqualTo(FluidThermalProperties.DefaultThermalConductivity));
            });
        }

        private static GaussianDrillingProperty Gaussian(double mean) => new() { GaussianValue = new GaussianDistribution { Mean = mean } };

        // ------------------------------------------------------------------------------------------------
        // Radial conduction in the rock
        // ------------------------------------------------------------------------------------------------

        [Test]
        public void RockColumnReachesTheSteadyFluxOfACylinderExactly()
        {
            // Fluid held at 300 K in a hole of 0.1 m radius, rock at 350 K at 10 m: the steady flux through the film and the
            // rock is (T_e − T_f)/(1/(h·2πr_w) + ln(R/r_w)/(2πk)), whatever the number of cells
            var rock = new FormationThermalProperties { Conductivity = 2.5, VolumetricHeatCapacity = 2.4e6, OuterRadius = 10.0, CellCount = 12 };
            var column = new FormationColumn(0.1, rock, 350.0);
            const double film = 400.0;
            double flux = 0.0;
            for (int k = 0; k < 200; k++)
                flux = column.Step(300.0, film, 1e9);
            double expected = 50.0 / (1.0 / (film * 2.0 * Math.PI * 0.1) + Math.Log(100.0) / (2.0 * Math.PI * 2.5));
            Assert.That(flux, Is.EqualTo(expected).Within(1e-9 * expected));
        }

        [Test]
        public void RockColumnConservesEnergyStepByStep()
        {
            var column = new FormationColumn(0.108, new FormationThermalProperties(), 360.0);
            var random = new Random(7);
            Assert.Multiple(() =>
            {
                for (int k = 0; k < 200; k++)
                {
                    double before = column.HeatContent;
                    double timeStep = k < 100 ? 0.01 + random.NextDouble() : 50.0 * random.NextDouble() + 1.0;
                    double flux = column.Step(300.0 + 40.0 * random.NextDouble(), 50.0 + 2000.0 * random.NextDouble(), timeStep);
                    double change = column.HeatContent - before;
                    // What the rock lost went to the fluid, less what its outer radius gave it
                    Assert.That(change, Is.EqualTo(-flux * timeStep + column.LastOuterHeat).Within(1e-9 * Math.Abs(column.HeatContent) * 1e-6 + 1e-6 * Math.Abs(flux * timeStep) + 1e-3), $"step {k}");
                }
            });
        }

        [Test]
        public void RockColumnFollowsTheLateTimeFluxOfACylinderAtConstantTemperature()
        {
            // The wall held at T_f by a huge film coefficient: q/(2πk·ΔT) → 2/L − (π²/3)/L³ with L = ln(4τ) − γ, τ = αt/r_w²
            // (the large-time expansion of Jaeger's solution); the outer radius far enough not to be felt
            const double radius = 0.1, conductivity = 2.0, heatCapacity = 2.2e6;
            var rock = new FormationThermalProperties { Conductivity = conductivity, VolumetricHeatCapacity = heatCapacity, OuterRadius = 200.0, CellCount = 60 };
            var column = new FormationColumn(radius, rock, 350.0);
            double diffusivity = conductivity / heatCapacity;
            const double tau = 1000.0;
            double end = tau * radius * radius / diffusivity;
            double time = 0.0, flux = 0.0, timeStep = 1.0;
            while (time < end)
            {
                double step = Math.Min(timeStep, end - time);
                flux = column.Step(300.0, 1e9, step);
                time += step;
                timeStep = Math.Min(timeStep * 1.02, 2000.0);
            }
            double l = Math.Log(4.0 * tau) - 0.5772156649;
            double expected = 2.0 / l - Math.PI * Math.PI / 3.0 / (l * l * l);
            double dimensionless = flux / (2.0 * Math.PI * conductivity * 50.0);
            TestContext.Out.WriteLine($"F = {dimensionless:F5}, expected {expected:F5}, leading term {2.0 / l:F5}");
            Assert.That(dimensionless, Is.EqualTo(expected).Within(0.01 * expected));
        }

        // ------------------------------------------------------------------------------------------------
        // Circulating wells
        // ------------------------------------------------------------------------------------------------

        /// <summary>The fixture's fluid laws with a linear geothermal field and the given heat transfer.</summary>
        private static HydraulicSubModels WithHeat(HeatTransferSettings? heat, double viscosity = 0.02, IReadOnlyList<HydraulicFluid>? additional = null)
        {
            HydraulicSubModels mud = HydraulicFixtures.SubModels(viscosity);
            return new HydraulicSubModels
            {
                LiquidPvt = mud.LiquidPvt,
                SoundSpeed = mud.SoundSpeed,
                Rheology = mud.Rheology,
                PipeFriction = mud.PipeFriction,
                AnnulusFriction = mud.AnnulusFriction,
                Thermal = new LinearGeothermalTemperature(SurfaceTemperature, GeothermalGradient),
                HeatTransfer = heat,
                AdditionalFluids = additional ?? Array.Empty<HydraulicFluid>()
            };
        }

        /// <summary>A bit and drill pipe of one size, as one conduit down to the bit.</summary>
        private static DrillString UniformString(double outer, double inner)
        {
            DrillStringComponentPart bit = HydraulicFixtures.Part("8½-in. bit", 0.3, 0.2159, 0.05);
            bit.TotalFlowAreaCondition1 = HydraulicFixtures.BitTotalFlowArea;
            return new DrillString
            {
                Name = "uniform string",
                DrillStringSectionList = new List<DrillStringSection>
                {
                    HydraulicFixtures.Section("Bit", 1, DrillStringComponentTypes.Bit, bit),
                    HydraulicFixtures.Section("Drill pipe", 100, DrillStringComponentTypes.DrillPipe, HydraulicFixtures.Part("Body", 9.5, outer, inner))
                }
            };
        }

        private const double HoleDiameter = 0.2159;
        private const double PipeOuterDiameter = 0.127;
        private const double PipeInnerDiameter = 0.1086;

        /// <summary>A vertical well, the uniform string with its bit on bottom at <paramref name="depth"/> in an 8½-in. hole.</summary>
        private static CirculationSystem VerticalWell(HydraulicSubModels subModels, double massRate, double depth, double timeStep, double holeDepth = double.NaN)
        {
            DrillStringHydraulicGeometry drillString = DrillStringHydraulicGeometry.FromDrillString(UniformString(PipeOuterDiameter, PipeInnerDiameter), depth, 0.0);
            static double Hole(double md) => HoleDiameter;
            return CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = drillString,
                Annulus = AnnulusHydraulicGeometry.Build(drillString, Hole, new[] { 1e4 }, 0.0),
                HoleDepth = double.IsNaN(holeDepth) ? depth : holeDepth,
                HoleDiameterAt = Hole,
                VerticalDepthAt = md => md,
                SubModels = subModels,
                Grid = HydraulicFixtures.Grid(timeStep),
                Pump = new MassRateBoundaryCondition(massRate),
                Outlet = new PressureBoundaryCondition(HydraulicConventions.AtmosphericPressure),
                InletTemperature = InletTemperature
            });
        }

        [Test]
        public void SteadyCirculationMatchesTheSolutionOfHolmesAndSwift()
        {
            // Holmes and Swift (1970): constant film coefficients, the wall of the hole at the undisturbed temperature, no
            // heat of friction or compression, constant c_p. With a = U₁/(ṁc), b = U₂/(ṁc), z down:
            //   string  ṁc·dT_p/dz =  U₁·(T_a − T_p)
            //   annulus −ṁc·dT_a/dz = U₁·(T_p − T_a) + U₂·(T_e − T_a),  T_e = T₀ + g·z
            // T_p = α·e^(λ₁z) + β·e^(λ₂z) + T₀ + g·z − g/a, T_a = α(1 + λ₁/a)e^(λ₁z) + β(1 + λ₂/a)e^(λ₂z) + T₀ + g·z,
            // λ = (b ± √(b² + 4ab))/2, with T_p(0) = T_in and T_a(D) = T_p(D)
            const double depth = 600.0, massRate = 25.0, cp = 2000.0;
            const double pipeFilm = 1000.0, boreAndHoleFilm = 300.0, steel = 45.0;
            var heat = new HeatTransferSettings
            {
                Convection = new ConstantFilmCoefficients(pipeFilm, boreAndHoleFilm),
                Fluid = new FluidThermalProperties(cp, 0.8),
                PipeWallConductivity = steel,
                Formation = new FormationThermalProperties { Exchange = FormationHeatExchange.FixedWallTemperature },
                ViscousDissipation = false,
                PressureWork = false
            };
            CirculationSystem well = VerticalWell(WithHeat(heat), massRate, depth, timeStep: 0.02);
            well.InitializeSteadyState(massRate, 0.0);
            well.Network.Advance(3000.0);

            double u1 = 1.0 / (1.0 / (boreAndHoleFilm * Math.PI * PipeInnerDiameter) + Math.Log(PipeOuterDiameter / PipeInnerDiameter) / (2.0 * Math.PI * steel) + 1.0 / (pipeFilm * Math.PI * PipeOuterDiameter));
            double u2 = boreAndHoleFilm * Math.PI * HoleDiameter;
            double a = u1 / (massRate * cp), b = u2 / (massRate * cp), g = GeothermalGradient, t0 = SurfaceTemperature;
            double root = Math.Sqrt(b * b + 4.0 * a * b);
            double l1 = 0.5 * (b + root), l2 = 0.5 * (b - root);
            // α + β = T_in − T₀ + g/a;  α·λ₁·e^(λ₁D) + β·λ₂·e^(λ₂D) = −g
            double e1 = Math.Exp(l1 * depth), e2 = Math.Exp(l2 * depth);
            double sum = InletTemperature - t0 + g / a;
            double beta = (-g - l1 * e1 * sum) / (l2 * e2 - l1 * e1);
            double alpha = sum - beta;
            double Pipe(double z) => alpha * Math.Exp(l1 * z) + beta * Math.Exp(l2 * z) + t0 + g * z - g / a;
            double Annulus(double z) => alpha * (1.0 + l1 / a) * Math.Exp(l1 * z) + beta * (1.0 + l2 / a) * Math.Exp(l2 * z) + t0 + g * z;

            // At the grid points, but for the first point of each conduit: the half cell where the fluid enters holds the
            // temperature a quarter to half an interval downstream of the end (the node holds that of the end)
            double range = Enumerable.Range(0, 61).Max(k => Annulus(10.0 * k)) - InletTemperature;
            double tolerance = 0.015 * range, worst = 0.0;
            Assert.Multiple(() =>
            {
                foreach ((IReadOnlyList<PathSegment> path, bool down) in new[] { (well.StringPath, true), (well.AnnulusPath, false) })
                {
                    foreach (PathSegment segment in path)
                    {
                        if (segment.Branch is not ConduitBranch branch)
                            continue;
                        for (int i = 1; i < branch.Abscissa.Count; i++)
                        {
                            double z = down ? segment.TopDepth + branch.Abscissa[i] : segment.BottomDepth - branch.Abscissa[i];
                            double expected = down ? Pipe(z) : Annulus(z);
                            worst = Math.Max(worst, Math.Abs(branch.Temperature[i] - expected));
                            Assert.That(branch.Temperature[i], Is.EqualTo(expected).Within(tolerance), $"{branch.Name} at {z:F1} m");
                        }
                    }
                }
                Assert.That(well.BitInletNode.FlowTemperature, Is.EqualTo(Pipe(depth)).Within(tolerance), "at the bit");
                Assert.That(well.AnnulusOutletNode.FlowTemperature, Is.EqualTo(Annulus(0.0)).Within(tolerance), "returns");
            });
            TestContext.Out.WriteLine($"Holmes–Swift: bit {Pipe(depth):F3} K, maximum {range + InletTemperature:F3} K, returns {Annulus(0.0):F3} K; model {well.BitInletNode.FlowTemperature:F3} K and {well.AnnulusOutletNode.FlowTemperature:F3} K; worst deviation {worst:F4} K of a range {range:F2} K");
        }

        /// <summary>Gnielinski films, radial conduction in the rock, the heat of friction and of compression: every source on.</summary>
        private static HeatTransferSettings FullHeatTransfer(double cp = 2000.0) => new()
        {
            Fluid = new FluidThermalProperties(cp, 0.8),
            Formation = new FormationThermalProperties { CellCount = 12 }
        };

        [Test]
        public void HeatBalancesWithEverySourceOn()
        {
            // The fixture's string (with its lumped BHA) in a 900 m vertical well with 20 m of open hole, from a hydraulic
            // steady state in the geothermal field: the heat the fluid and the rock gain is what the pump brings in less what
            // the returns take out, plus the heat of friction (in the conduits and the lumped elements) and of compression and
            // what the outer radius of the rock gives. The energies count from the inlet temperature, so that the residual of
            // the mass balance of the hydraulic step weighs little
            const double cp = 2000.0, massRate = 30.0, duration = 300.0;
            HeatTransferSettings heat = FullHeatTransfer(cp);
            DrillStringHydraulicGeometry drillString = DrillStringHydraulicGeometry.FromDrillString(HydraulicFixtures.DrillString(), 900.0, 0.0);
            static double Hole(double md) => HoleDiameter;
            CirculationSystem well = CirculationSystem.Build(new CirculationSystemDefinition
            {
                String = drillString,
                Annulus = AnnulusHydraulicGeometry.Build(drillString, Hole, new[] { 1e4 }, 0.0),
                HoleDepth = 920.0,
                HoleDiameterAt = Hole,
                VerticalDepthAt = md => md,
                SubModels = WithHeat(heat),
                Grid = HydraulicFixtures.Grid(0.01),
                Pump = new MassRateBoundaryCondition(massRate),
                Outlet = new PressureBoundaryCondition(HydraulicConventions.AtmosphericPressure),
                InletTemperature = InletTemperature
            });
            well.InitializeSteadyState(massRate, 0.0);
            NetworkHeatBalance balance = well.Network.HeatBalance!;
            double fluid0 = balance.FluidHeat, rock0 = balance.RockHeat, mass0 = well.Network.Mass;
            well.Network.Advance(duration);

            double inventory = well.Network.Mass - mass0 - (well.PumpNode.CumulativeExternalMass + well.OutletNode.CumulativeExternalMass);
            double change = balance.FluidHeat - fluid0 + balance.RockHeat - rock0;
            double sources = balance.ExternalHeat + balance.RockOuterHeat + balance.DissipatedHeat + balance.CompressionHeat;
            // From the inlet temperature: the external flows and the fluid's heat both lose c·T_in per kg, which cancels but
            // for the inventory residual
            double residual = change - sources - cp * InletTemperature * inventory;
            double rockGain = balance.RockHeat - rock0;
            double scale = Math.Abs(rockGain) + Math.Abs(balance.DissipatedHeat) + Math.Abs(balance.CompressionHeat);
            TestContext.Out.WriteLine($"fluid {balance.FluidHeat - fluid0:E4} J, rock {rockGain:E4} J, external {balance.ExternalHeat:E4} J, outer {balance.RockOuterHeat:E4} J, friction {balance.DissipatedHeat:E4} J, compression {balance.CompressionHeat:E4} J, inventory {inventory:E3} kg; residual {residual:E3} J of {scale:E3} J");
            Assert.Multiple(() =>
            {
                Assert.That(Math.Abs(rockGain), Is.GreaterThan(0.1 * scale), "the rock exchanges heat");
                Assert.That(balance.DissipatedHeat, Is.GreaterThan(0.1 * scale), "friction heats the mud");
                Assert.That(balance.CompressionHeat, Is.LessThan(0.0), "the mud expands on its way, so it cools");
                Assert.That(Math.Abs(residual), Is.LessThan(2e-3 * scale));
                Assert.That(Math.Abs(inventory), Is.LessThan(2e-5 * massRate * duration), "the mass balance holds with a transient temperature");
            });
        }

        [Test]
        public void MudHeatsAcrossTheBitNozzlesByTheFrictionalLoss()
        {
            // c_p·ΔT = (1 − βT)·Δp/ρ across the nozzles (no height change, no motor): a few tenths of a kelvin per MPa
            HeatTransferSettings heat = FullHeatTransfer();
            const double massRate = 35.0;
            CirculationSystem well = VerticalWell(WithHeat(heat), massRate, 600.0, timeStep: 0.02, holeDepth: 600.0);
            well.InitializeSteadyState(massRate, 0.0);
            well.Network.Advance(5.0);
            double p1 = well.BitInletNode.Pressure, p2 = well.BitOutletNode.Pressure;
            double t1 = well.BitInletNode.FlowTemperature;
            var state = WithHeat(null).LiquidPvt.Evaluate(0.5 * (p1 + p2), t1);
            double density = state.Density;
            double expansivityTemperature = -state.DensityTemperatureDerivative / density * t1;
            double expected = (1.0 - expansivityTemperature) * (p1 - p2) / density / heat.Fluid.SpecificHeatCapacity(t1);
            double rise = well.BitOutletNode.FlowTemperature - t1;
            TestContext.Out.WriteLine($"Δp = {(p1 - p2) / 1e5:F2} bar, βT = {expansivityTemperature:F4}: ΔT = {rise:F4} K, expected {expected:F4} K");
            Assert.Multiple(() =>
            {
                Assert.That(expected, Is.GreaterThan(0.1), "a measurable heating");
                Assert.That(rise, Is.EqualTo(expected).Within(0.02 * expected));
            });
        }

        [Test]
        public void OffKeepsThePrescribedTemperatureAndOnStartsFromIt()
        {
            // Without heat transfer the temperature is the thermal model's at every step; with it, the start is the same field
            static CirculationSystem Run(HeatTransferSettings? heat, double duration)
            {
                CirculationSystem well = VerticalWell(WithHeat(heat), 20.0, 600.0, timeStep: 0.02);
                well.InitializeSteadyState(20.0, 0.0);
                if (duration > 0.0)
                    well.Network.Advance(duration);
                return well;
            }
            CirculationSystem off = Run(null, 30.0);
            CirculationSystem onAtStart = Run(FullHeatTransfer(), 0.0);
            CirculationSystem on = Run(FullHeatTransfer(), 30.0);
            double reach = on.StringVelocityAt(10.0) * 30.0;
            Assert.Multiple(() =>
            {
                Assert.That(off.Network.HasTransientTemperature, Is.False);
                Assert.That(off.Network.HeatBalance, Is.Null);
                Assert.Throws<InvalidOperationException>(() => off.SetInletTemperature(300.0));
                Assert.Throws<InvalidOperationException>(() => off.StringPath[0].Branch!.SetTemperatureProfile(new double[off.StringPath[0].Branch!.IntervalCount + 1]));
                for (double z = 0.0; z <= 600.0; z += 100.0)
                {
                    double geothermal = SurfaceTemperature + GeothermalGradient * z;
                    Assert.That(off.StringTemperatureAt(z), Is.EqualTo(geothermal).Within(1e-9), $"off, string at {z} m");
                    Assert.That(onAtStart.StringTemperatureAt(z), Is.EqualTo(geothermal).Within(1e-9), $"on at the start, string at {z} m");
                }
                // After 30 s the inlet mud fills the top of the string (it exchanges heat with the annulus on its way, so it is
                // not quite at the inlet temperature), and the deeper string holds the geothermal mud, cooled a little by the
                // annulus
                double top = SurfaceTemperature + GeothermalGradient * 0.5 * reach;
                Assert.That(reach, Is.GreaterThan(30.0));
                Assert.That(Math.Abs(on.StringTemperatureAt(0.5 * reach) - InletTemperature), Is.LessThan(0.5 * Math.Abs(top - InletTemperature)), "the inlet mud");
                Assert.That(on.StringTemperatureAt(500.0), Is.EqualTo(SurfaceTemperature + GeothermalGradient * 500.0).Within(2.0), "the geothermal mud");
            });
        }

        [Test]
        public void AstepOfTheInletTemperatureTravelsDownTheStringAtTheFlowVelocity()
        {
            // An adiabatic string (no exchange with the annulus or the rock): the inlet temperature steps up by 10 K and the
            // front reaches the depth u·t, sharp to a few grid intervals, with no overshoot (the limiter)
            var heat = new HeatTransferSettings
            {
                Convection = new ConstantFilmCoefficients(1e-9, 1e-9),
                Fluid = new FluidThermalProperties(2000.0, 0.8),
                Formation = new FormationThermalProperties { Exchange = FormationHeatExchange.FixedWallTemperature },
                ViscousDissipation = false,
                PressureWork = false
            };
            const double massRate = 25.0, duration = 100.0;
            CirculationSystem well = VerticalWell(WithHeat(heat), massRate, 600.0, timeStep: 0.01);
            well.InitializeSteadyState(massRate, 0.0);
            // A uniform start at the inlet temperature, then a warm inlet
            foreach (ConduitBranch branch in well.Network.Branches)
                branch.SetTemperatureProfile(Enumerable.Repeat(InletTemperature, branch.IntervalCount + 1).ToList());
            well.Network.Synchronize(0.0);
            well.SetInletTemperature(InletTemperature + 10.0);
            well.Network.Advance(duration);
            double front = well.StringVelocityAt(100.0) * duration;
            double interval = well.StringPath[0].Branch!.IntervalLength;
            IEnumerable<double> stringTemperatures = well.StringPath.Where(segment => segment.Branch != null).SelectMany(segment => segment.Branch!.Temperature);
            double behind = well.StringTemperatureAt(front - 3.0 * interval), ahead = well.StringTemperatureAt(front + 3.0 * interval);
            TestContext.Out.WriteLine($"front at {front:F1} m, Δs = {interval:F1} m: T at front − 3Δs {behind:F3} K, at front {well.StringTemperatureAt(front):F3} K, at front + 3Δs {ahead:F3} K");
            Assert.Multiple(() =>
            {
                Assert.That(stringTemperatures.Max(), Is.LessThanOrEqualTo(InletTemperature + 10.0 + 1e-9), "no overshoot");
                Assert.That(stringTemperatures.Min(), Is.GreaterThanOrEqualTo(InletTemperature - 1e-9), "no undershoot");
                Assert.That(behind, Is.GreaterThan(InletTemperature + 9.0), "behind the front");
                Assert.That(ahead, Is.LessThan(InletTemperature + 1.0), "ahead of the front");
                Assert.That(well.StringTemperatureAt(front), Is.EqualTo(InletTemperature + 5.0).Within(1.5), "the middle of the front");
            });
        }

        // ------------------------------------------------------------------------------------------------
        // The simulator's interface
        // ------------------------------------------------------------------------------------------------

        /// <summary>The fixture's configuration with the transient temperature, the mud pumped at the inlet temperature.</summary>
        private static Configuration TransientConfiguration(HydraulicCouplingMode mode, double flowRate)
        {
            Configuration configuration = HydraulicFixtures.Configuration(mode, flowRate);
            configuration.HydraulicTransientTemperature = true;
            configuration.FluidTemperature = InletTemperature;
            return configuration;
        }

        [Test]
        public void HydraulicModelCarriesTheTemperatureFromTheConfiguration()
        {
            Configuration configuration = TransientConfiguration(HydraulicCouplingMode.Uncoupled, 0.03);
            var parameters = new SimulationParameters(configuration);
            var model = new HydraulicModel(configuration, parameters.Trajectory, parameters.Wellbore);
            double bottom0 = model.BottomholeTemperature;
            double geothermalTop = model.StringTemperatureAt(0.0), geothermalAt100 = model.StringTemperatureAt(100.0);
            for (int k = 0; k < 120; k++)
                model.Advance(1.0);
            TestContext.Out.WriteLine($"bottom {bottom0:F2} → {model.BottomholeTemperature:F2} K, returns {model.FlowOutTemperature:F2} K, inlet {model.InletTemperature:F2} K, string at 100 m {model.StringTemperatureAt(100.0):F2} K; inventory residual {model.InventoryResidual:F3} kg of {model.Circulation.PumpNode.CumulativeExternalMass:F0} kg");
            Assert.Multiple(() =>
            {
                Assert.That(model.HasTransientTemperature);
                Assert.That(model.HasFailed, Is.False, model.FailureMessage);
                Assert.That(model.InletTemperature, Is.EqualTo(InletTemperature));
                Assert.That(model.HeatBalance, Is.Not.Null);
                Assert.That(geothermalTop, Is.Not.EqualTo(InletTemperature).Within(1.0), "the start is the geothermal field, not the inlet temperature");
                Assert.That(Math.Abs(model.StringTemperatureAt(100.0) - InletTemperature), Is.LessThan(0.25 * Math.Abs(geothermalAt100 - InletTemperature)), "the pumped mud has filled the top of the string");
                Assert.That(Math.Abs(model.InventoryResidual), Is.LessThan(1e-4 * model.Circulation.PumpNode.CumulativeExternalMass));
            });
        }

        [Test]
        public void TheFactoryBuildsTheHeatTransferOnlyWhenAskedFor()
        {
            Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.Uncoupled);
            Assert.That(HydraulicSubModelFactory.Create(configuration).HeatTransfer, Is.Null);
            configuration.HydraulicTransientTemperature = true;
            configuration.HydraulicFormationConductivity = 3.1;
            configuration.HydraulicFormationHeatCapacity = 2.5e6;
            configuration.HydraulicPipeWallConductivity = 40.0;
            HeatTransferSettings? heat = HydraulicSubModelFactory.Create(configuration).HeatTransfer;
            Assert.Multiple(() =>
            {
                Assert.That(heat, Is.Not.Null);
                Assert.That(heat!.Formation.Conductivity, Is.EqualTo(3.1));
                Assert.That(heat.Formation.VolumetricHeatCapacity, Is.EqualTo(2.5e6));
                Assert.That(heat.PipeWallConductivity, Is.EqualTo(40.0));
                Assert.That(heat.Convection, Is.InstanceOf<GnielinskiConvection>());
            });
        }

        [Test]
        public void OneWayCarriesTheTemperatureAcrossTheBitCrossings()
        {
            // The top drive runs the string in while the pumps circulate, until the bit has come nearer to another grid point
            // of the wellbore: N2 moves and an interval changes branch, the temperatures go with the fluid
            RunInWhileCirculating(RemappingEventKind.BitCrossing);
        }

        [Test, Explicit, Category("Slow")]
        public void OneWayCarriesTheTemperatureThroughANewStringElement()
        {
            // As above, until the mechanics adds an element at the top: the top conduit grows with mud from the pump
            RunInWhileCirculating(RemappingEventKind.NewStringElement);
        }

        /// <summary>
        /// Runs the string in at 2 m/s while circulating, in outer steps of 0.01 s, until an event of the given kind and one
        /// second more; the temperatures stay within those of the start and the inlet.
        /// </summary>
        private static void RunInWhileCirculating(RemappingEventKind until)
        {
            Configuration configuration = TransientConfiguration(HydraulicCouplingMode.OneWay, 0.03);
            var parameters = new SimulationParameters(configuration);
            var solver = new Solver(parameters, in configuration);
            HydraulicModel model = solver.Hydraulics!;
            double bitDepth = model.Circulation.BitDepth;
            double coldest = Math.Min(InletTemperature, model.AnnulusTemperatureAt(0.0)) - 0.5;
            double hottest = model.AnnulusTemperatureAt(bitDepth) + 1.0;
            Output output = null!;
            int steps = 0;
            while (!model.Circulation.Events.Any(e => e.Kind == until) && steps < 20000)
            {
                (_, output, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = 2.0, FlowRate = 0.03 });
                steps++;
                if (!output.SimulationHealthy || model.HasFailed)
                    break;
            }
            for (int k = 0; k < 100 && output.SimulationHealthy; k++)
                (_, output, _) = solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = 2.0, FlowRate = 0.03 });
            var depths = Enumerable.Range(0, 200).Select(k => k * 25.0).Where(z => z < model.Circulation.BitDepth).ToList();
            TestContext.Out.WriteLine($"{steps} steps; events {string.Join(", ", model.Circulation.Events.GroupBy(e => e.Kind).Select(g => $"{g.Key} ×{g.Count()}"))}; bit {bitDepth:F1} → {model.Circulation.BitDepth:F1} m; bottom {model.BottomholeTemperature:F2} K, returns {model.FlowOutTemperature:F2} K, string at 20 m {model.StringTemperatureAt(20.0):F2} K; inventory residual {model.InventoryResidual:F3} kg");
            Assert.Multiple(() =>
            {
                Assert.That(output.SimulationHealthy);
                Assert.That(model.HasFailed, Is.False, model.FailureMessage);
                Assert.That(model.Circulation.Events.Any(e => e.Kind == until), $"a {until} event");
                foreach (double z in depths)
                {
                    Assert.That(model.StringTemperatureAt(z), Is.InRange(coldest, hottest), $"string at {z} m");
                    Assert.That(model.AnnulusTemperatureAt(z), Is.InRange(coldest, hottest), $"annulus at {z} m");
                }
                Assert.That(model.BottomholeTemperature, Is.InRange(coldest, hottest + 2.0), "at the bit");
            });
        }
    }
}
