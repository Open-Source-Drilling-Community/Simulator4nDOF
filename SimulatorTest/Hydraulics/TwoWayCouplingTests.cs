using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using Configuration = NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.Configuration;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 8 of the integration plan: in coupling mode TwoWay the pressures, densities and wall stresses of the
    /// transient hydraulics load the string (derivation note D3). The reference of the circulating loads is an
    /// independent force balance on the raw parts of the string (D3 section 6), not the expressions of the coupling.
    /// </summary>
    [TestFixture]
    public class TwoWayCouplingTests
    {
        // Laminar annular flow everywhere in the fixture's well: 20 L/s of a 0.1 Pa·s Newtonian mud gives Re ≈ 1100 to
        // 1300 in the annulus, below the laminar limit of the friction law
        private const double FlowRate = 0.02;
        private const double Viscosity = 0.1;

        private static SetPoints Hold(double flowRate) => new() { TimeDuration = 1, SurfaceRPM = 10.0, TopOfStringVelocity = 0.0, FlowRate = flowRate };

        private static (Solver Solver, SimulationParameters Parameters, Configuration Configuration) Build(HydraulicCouplingMode mode, double flowRate,
            Action<Configuration>? configure = null)
        {
            Configuration configuration = HydraulicFixtures.Configuration(mode, flowRate);
            configuration.HydraulicViscosity = Viscosity;
            configure?.Invoke(configuration);
            var parameters = new SimulationParameters(configuration);
            return (new Solver(parameters, in configuration), parameters, configuration);
        }

        [Test]
        public void TwoWayAtRestStaysCloseToModeOff()
        {
            // Without flow the hydraulic loads are the departures of the transient model at rest from the static
            // profiles (densities from another march, mud above the datum inside the string): small. Tension, torque
            // and side forces stay those of mode Off within that mismatch.
            (State State, Output Output) Run(HydraulicCouplingMode mode)
            {
                var (solver, _, _) = Build(mode, 0.0);
                State state = null!;
                Output output = null!;
                for (int k = 0; k < 100; k++)
                    (state, output, _) = solver.OuterStep(Hold(0.0));
                return (state, output);
            }
            var off = Run(HydraulicCouplingMode.Off);
            var twoWay = Run(HydraulicCouplingMode.TwoWay);
            double tension = MaximumDifference(off.State.Tension, twoWay.State.Tension);
            double torque = MaximumDifference(off.State.Torque, twoWay.State.Torque);
            double side = MaximumDifference(off.State.NormalCollisionForce, twoWay.State.NormalCollisionForce);
            TestContext.Out.WriteLine($"largest differences TwoWay − Off: tension {tension / 1e3:F3} kN, torque {torque:F1} N·m, side force {side:F1} N; bit displacement {twoWay.State.ZDisplacement[^1] * 1e3:F2} mm");
            Assert.Multiple(() =>
            {
                Assert.That(off.Output.SimulationHealthy && twoWay.Output.SimulationHealthy);
                Assert.That(tension, Is.LessThan(2e3), "tension [N]");
                Assert.That(torque, Is.LessThan(0.01 * MaximumMagnitude(off.State.Torque)), "torque");
                // Mode Off keeps its Poisson term and pressure-induced stiffness with the absolute surface pressure (D3
                // findings 2 and 14); the reference state of TwoWay has neither, hence these small differences
                Assert.That(side, Is.LessThan(0.05 * MaximumMagnitude(off.State.NormalCollisionForce) + 100.0), "side forces");
            });
        }

        [Test]
        public void CirculationLoadsMatchAnIndependentForceBalance()
        {
            // The string starts in its axial equilibrium under the hydraulic loads (D3 section 4.7), at rest and in steady
            // circulation. The change of the effective tension along the string between the two must be that of a force
            // balance on the raw parts, from the bit up: the annulus pressure on every shoulder and on the bit face, the
            // exact laminar shear of the annular flow on the string surface, the weight of the mud inside, and the momentum
            // of the mud entering a section and leaving through the nozzles. The interior friction and the pressure losses
            // of the tools do not appear: they are internal to the string and its mud.
            var rest = Build(HydraulicCouplingMode.TwoWay, 0.0);
            var flow = Build(HydraulicCouplingMode.TwoWay, FlowRate);
            (State restState, _, _) = rest.Solver.OuterStep(Hold(0.0));
            (State flowState, Output flowOutput, _) = flow.Solver.OuterStep(Hold(FlowRate));
            Assert.That(flowOutput.SimulationHealthy);
            double[] restReference = EffectiveTensionByForceBalance(rest.Solver.Hydraulics!, restState, rest.Parameters, rest.Configuration);
            double[] flowReference = EffectiveTensionByForceBalance(flow.Solver.Hydraulics!, flowState, flow.Parameters, flow.Configuration);
            // The axial-torsional elements are first order: each carries one tension, the compliance-weighted mean of the
            // exact one over its length, and a node takes the mean of its two elements. The balance is compared in the same
            // form, at the axial-torsional nodes.
            SimulatorDrillString drillString = flow.Parameters.Drillstring;
            double[] restAxial = AtAxialNodes(restReference, drillString);
            double[] flowAxial = AtAxialNodes(flowReference, drillString);
            double worst = 0.0;
            double topChange = flowState.Tension[1] - restState.Tension[1];
            double topReference = flowAxial[0] - restAxial[0];
            for (int j = 0; j < flowAxial.Length; j++)
            {
                int k = drillString.AxialToLateralNode[j];
                double model = flowState.Tension[k + 1] - restState.Tension[k + 1];
                double reference = flowAxial[j] - restAxial[j];
                worst = Math.Max(worst, Math.Abs(model - reference));
            }
            HydraulicModel hydraulics = flow.Solver.Hydraulics!;
            TestContext.Out.WriteLine($"SPP {hydraulics.TopOfStringPressure / 1e5:F1} bar, BHP {hydraulics.BottomholePressure / 1e5:F1} bar; top tension change {topChange / 1e3:F3} kN, force balance {topReference / 1e3:F3} kN; largest difference along the string {worst / 1e3:F3} kN");
            Assert.Multiple(() =>
            {
                Assert.That(hydraulics.FailureMessage, Is.Null);
                Assert.That(topReference, Is.LessThan(-5e3), "circulation lowers the hookload");
                Assert.That(worst, Is.LessThan(Math.Max(1e3, 0.03 * Math.Abs(topReference))), "effective tension along the string [N]");
            });
        }

        [Test]
        public void CirculationLengthensAFreeStringAsTheStrainLawSays()
        {
            // D3 eq. 1.5: E·A_s·ε = T_e − (1 − 2ν)(p_a·A_o − p_i·A_i). Between rest and steady circulation, with the
            // string free at the bit, the bit moves by the top-drive spring plus Σ L/(E·A)·(ΔT_e − ΔPoisson) over the
            // axial-torsional elements. The effective tension is the model's, which the force balance above checks; the
            // Poisson term comes from the pressures of the hydraulics along the lateral elements.
            var rest = Build(HydraulicCouplingMode.TwoWay, 0.0);
            var flow = Build(HydraulicCouplingMode.TwoWay, FlowRate);
            (State restState, _, _) = rest.Solver.OuterStep(Hold(0.0));
            (State flowState, _, _) = flow.Solver.OuterStep(Hold(FlowRate));
            SimulatorDrillString drillString = flow.Parameters.Drillstring;
            double[] restPoisson = PoissonTerm(rest.Solver.Hydraulics!, restState, rest.Parameters);
            double[] flowPoisson = PoissonTerm(flow.Solver.Hydraulics!, flowState, flow.Parameters);
            double TensionChange(int j) => flowState.Tension[drillString.AxialToLateralNode[j] + 1] - restState.Tension[drillString.AxialToLateralNode[j] + 1];
            // The top drive holds the top node through a spring of the stiffness of the first axial element
            double topSpring = drillString.AxialElementYoungModuli[0] * drillString.AxialElementArea[0] / drillString.AxialElementLength[0];
            double expected = TensionChange(0) / topSpring;
            // Each axial-torsional element carries one tension; its nodes hold the mean of their elements, so the
            // element's own is recovered from the top down
            double elementTension = TensionChange(0);
            for (int e = 0; e < drillString.AxialElementLength.Count; e++)
            {
                if (e > 0)
                    elementTension = 2.0 * TensionChange(e) - elementTension;
                for (int k = 0; k < drillString.ElementLength.Count; k++)
                    if (drillString.LateralToAxialElement[k] == e)
                        expected += drillString.ElementLength[k] / (drillString.ElementYoungModuli[k] * drillString.ElementArea[k]) * (elementTension - (flowPoisson[k] - restPoisson[k]));
            }
            double model = flowState.ZDisplacement[^1] - restState.ZDisplacement[^1];
            TestContext.Out.WriteLine($"bit displacement by circulation: model {model * 1e3:F2} mm, strain law {expected * 1e3:F2} mm");
            Assert.That(model, Is.EqualTo(expected).Within(0.03 * Math.Abs(expected) + 1e-4));
            Assert.That(expected, Is.GreaterThan(0.002), "the pressure inside lengthens the string, against the drag of the annular flow");
        }

        [Test]
        public void PumpStartRunsHealthyAndLowersTheHookload()
        {
            // The pumps start from rest; the hookload falls towards its circulating value as the flow comes up
            var (solver, _, _) = Build(HydraulicCouplingMode.TwoWay, 0.0, configuration => configuration.HydraulicPumpRampTime = 1.0);
            State state = null!;
            Output output = null!;
            (state, output, _) = solver.OuterStep(Hold(0.0));
            double before = state.Tension[1];
            for (int k = 0; k < 300 && output.SimulationHealthy; k++)
                (state, output, _) = solver.OuterStep(Hold(FlowRate));
            HydraulicModel hydraulics = solver.Hydraulics!;
            TestContext.Out.WriteLine($"after 3 s: SPP {hydraulics.TopOfStringPressure / 1e5:F1} bar, hookload change {(state.Tension[1] - before) / 1e3:F2} kN, bit displacement {state.ZDisplacement[^1] * 1e3:F2} mm");
            Assert.Multiple(() =>
            {
                Assert.That(output.SimulationHealthy);
                Assert.That(hydraulics.FailureMessage, Is.Null);
                Assert.That(state.Tension[1], Is.LessThan(before - 1e3));
                Assert.That(state.Tension.All(double.IsFinite));
            });
        }

        [Test, Explicit, Category("Slow")]
        public void PumpStartConvergesWithTheCouplingStep()
        {
            // Stage 8 exit: the same pump start at Δt, Δt/2 and Δt/4 of the outer step, which is the coupling step. The
            // hydraulic grid is fixed, so only the coupling changes; the hookload at 3 s, while the pressure waves of the
            // start still run, hardly depends on it (2026-12-16: −21.347, −21.341 and −21.356 kN; 1.5 min).
            const double duration = 3.0;
            double[] steps = { 0.01, 0.005, 0.0025 };
            var hookload = new double[steps.Length];
            var bit = new double[steps.Length];
            for (int i = 0; i < steps.Length; i++)
            {
                var (solver, _, _) = Build(HydraulicCouplingMode.TwoWay, 0.0, configuration =>
                {
                    configuration.TimeStep = steps[i];
                    configuration.HydraulicGridLength = 2.5;
                    configuration.HydraulicPumpRampTime = 1.0;
                });
                (State state, Output output, _) = solver.OuterStep(Hold(0.0));
                double before = state.Tension[1];
                int count = (int)Math.Round(duration / steps[i]);
                for (int k = 0; k < count && output.SimulationHealthy; k++)
                    (state, output, _) = solver.OuterStep(Hold(FlowRate));
                Assert.That(output.SimulationHealthy, $"Δt = {steps[i]} s");
                hookload[i] = state.Tension[1] - before;
                bit[i] = state.ZDisplacement[^1];
                TestContext.Out.WriteLine($"Δt {steps[i] * 1e3:F1} ms: hookload change {hookload[i] / 1e3:F3} kN, bit {bit[i] * 1e3:F3} mm");
            }
            Assert.That(hookload.Max() - hookload.Min(), Is.LessThan(0.005 * Math.Abs(hookload[^1])), "hookload change over the coupling steps [N]");
        }

        [Test]
        public void BackPressurePushesTheStringOutOfTheWell()
        {
            // D3 section 2.4: where the string crosses the annulus seal, the back pressure acts on its closed area and
            // lowers the hookload by A_o(x_0)·p_wh. The fixture's string top lies 25 m below the outlet; the string is
            // taken to continue to the surface with the closed area of its top element, as the static tension takes it.
            // The hookload is the force of the top-drive spring on the top node.
            const double backPressure = 2e6;
            var rest = Build(HydraulicCouplingMode.TwoWay, 0.0);
            var pressed = Build(HydraulicCouplingMode.TwoWay, 0.0, configuration => configuration.SurfaceBackPressure = backPressure);
            (State restState, _, _) = rest.Solver.OuterStep(Hold(0.0));
            (State pressedState, Output output, _) = pressed.Solver.OuterStep(new SetPoints { TimeDuration = 1, SurfaceRPM = 10.0, FlowRate = 0.0, SurfaceBackPressure = backPressure });
            SimulatorDrillString drillString = pressed.Parameters.Drillstring;
            double topSpring = drillString.AxialElementYoungModuli[0] * drillString.AxialElementArea[0] / drillString.AxialElementLength[0];
            double Hook(State state) => topSpring * (state.ZDisplacement[0] - state.TopDrive.RelativeAxialPosition);
            double sealForce = drillString.ElementOuterArea[0] * backPressure;
            double change = Hook(pressedState) - Hook(restState);
            TestContext.Out.WriteLine($"hookload change {change / 1e3:F3} kN, seal force {sealForce / 1e3:F3} kN");
            Assert.That(output.SimulationHealthy);
            // The back pressure also compresses the mud a little: the change is the seal force within a few per cent
            Assert.That(change, Is.EqualTo(-sealForce).Within(0.05 * sealForce));
        }

        [Test]
        public void TwoWayKeepsTheStaticModelOutOfTheSurfacePipePressure()
        {
            // Stage 8 step 5: in mode TwoWay the SPP is an output; the configured pump pressure no longer enters the static
            // profiles, which are those of the reference state, and the static tension has no Poisson term
            static SimulationParameters Parameters(double pumpPressure)
            {
                Configuration configuration = HydraulicFixtures.Configuration(HydraulicCouplingMode.TwoWay);
                configuration.PumpPressure = pumpPressure;
                return new SimulationParameters(configuration);
            }
            SimulationParameters low = Parameters(1e5), high = Parameters(2e7);
            Assert.Multiple(() =>
            {
                Assert.That(high.Flow.HydraulicReference);
                Assert.That(high.Flow.StringPressure.ToArray(), Is.EqualTo(low.Flow.StringPressure.ToArray()));
            });
        }

        [Test]
        public void HydraulicLoadsAreZeroForAStateThatIsTheReference()
        {
            // The loads are the departures from the reference: with the pump pressure of the reference and no flow, the
            // Poisson terms and the distributed loads below the datum stay small, a few newtons per metre at most
            var (solver, parameters, _) = Build(HydraulicCouplingMode.TwoWay, 0.0, configuration => configuration.HydraulicInitialEquilibrium = false);
            var loads = new HydraulicToMechanical();
            var state = new State(in parameters);
            loads.Update(solver.Hydraulics!, state, parameters, bitOnBottom: false);
            double largestLoadPerLength = Enumerable.Range(0, loads.ElementLoad.Length).Max(k => Math.Abs(loads.ElementLoad[k]) / parameters.Drillstring.ElementLength[k]);
            double largestPoisson = loads.ElementPoisson.Max(Math.Abs);
            TestContext.Out.WriteLine($"largest load {largestLoadPerLength:F2} N/m, largest Π {largestPoisson:F1} N, jet {loads.BitJetForce:F3} N, total {loads.TotalLoad:F1} N");
            Assert.Multiple(() =>
            {
                Assert.That(largestLoadPerLength, Is.LessThan(5.0));
                Assert.That(largestPoisson, Is.LessThan(2e3));
                Assert.That(Math.Abs(loads.BitJetForce), Is.LessThan(1.0));
            });
        }

        // ------------------------------------------------------------------------------------------------------------
        // Independent reference
        // ------------------------------------------------------------------------------------------------------------

        /// <summary>A part of the string between two current MDs, from the configuration's parts.</summary>
        /// <remarks>The body diameter is that of the longest part of the component: the annular friction takes the body,
        /// the tool joints adding a distributed loss (note D2 section 2.10).</remarks>
        /// <remarks>A component whose other parts are wider than its body has one joint per its length, which drags the
        /// annular mud with the restriction loss of the hydraulic model (D2 section 2.10).</remarks>
        private readonly record struct Piece(double Top, double Bottom, double OuterDiameter, double InnerDiameter, double BodyDiameter,
            double JointDiameter, double JointsPerLength);

        /// <summary>The parts of the configured string, from the top down, at their current MDs.</summary>
        private static List<Piece> Pieces(Configuration configuration, State state, SimulationParameters parameters)
        {
            SimulatorDrillString drillString = parameters.Drillstring;
            double[] reference = drillString.RelativeNodeDepth.ToArray();
            double[] displacement = Enumerable.Range(0, reference.Length).Select(k => drillString.InterpolateToLateral(state.ZDisplacement, k)).ToArray();
            double Current(double material)
            {
                int k = Array.BinarySearch(reference, material);
                if (k >= 0)
                    return material + displacement[k];
                k = Math.Clamp(~k, 1, reference.Length - 1);
                double f = (material - reference[k - 1]) / (reference[k] - reference[k - 1]);
                return material + displacement[k - 1] + f * (displacement[k] - displacement[k - 1]);
            }
            var pieces = new List<Piece>();
            double bottom = configuration.BitDepth;
            foreach (DrillStringSection section in configuration.DrillString.DrillStringSectionList)
            {
                for (int c = 0; c < section.Count; c++)
                {
                    foreach (DrillStringComponent component in section.SectionComponentList)
                    {
                        double body = component.PartList.MaxBy(part => part.TotalLength)!.OuterDiameter;
                        double joint = component.PartList.Max(part => part.OuterDiameter);
                        double jointsPerLength = 1.0 / component.PartList.Sum(part => part.TotalLength);
                        foreach (DrillStringComponentPart part in component.PartList.AsEnumerable().Reverse())
                        {
                            double top = bottom - part.TotalLength;
                            pieces.Add(new Piece(top, bottom, part.OuterDiameter, part.InnerDiameter, body, joint, jointsPerLength));
                            bottom = top;
                        }
                    }
                }
            }
            // The parts above the top of the active string are inactive elements of the mechanics
            Assert.That(bottom, Is.LessThanOrEqualTo(reference[0] + 1e-6), "the parts span the string of the mechanics");
            pieces.Reverse();
            return pieces.Where(p => p.Bottom > reference[0] + 1e-9)
                         .Select(p => new Piece(Current(Math.Max(p.Top, reference[0])), Current(p.Bottom), p.OuterDiameter, p.InnerDiameter, p.BodyDiameter, p.JointDiameter, p.JointsPerLength)).ToList();
        }

        /// <summary>
        /// Exact shear stress of laminar Poiseuille flow of a Newtonian fluid on the inner wall of a concentric annulus
        /// with radii a &lt; b, for a mean velocity u towards +s: G/4·[(b² − a²)/(a·ln(b/a)) − 2a], G = −dp/ds from the mean
        /// velocity, positive when it drags the wall towards +s.
        /// </summary>
        private static double InnerWallShear(double meanVelocity, double innerDiameter, double outerDiameter, double viscosity)
        {
            double a = 0.5 * innerDiameter, b = 0.5 * outerDiameter;
            double log = Math.Log(b / a);
            double flowArea = Math.PI * (b * b - a * a);
            // Q = π·G/(8μ)·[b⁴ − a⁴ − (b² − a²)²/ln(b/a)]
            double gradient = meanVelocity * flowArea * 8.0 * viscosity / (Math.PI * (Math.Pow(b, 4) - Math.Pow(a, 4) - Math.Pow(b * b - a * a, 2) / log));
            return 0.25 * gradient * ((b * b - a * a) / (a * log) - 2.0 * a);
        }

        /// <summary>
        /// Effective tension at each lateral node by a force balance on the raw parts below it (D3 section 6), less the
        /// steel weight, which is the same with and without flow: the parts below the node and their mud are the control
        /// volume.
        /// </summary>
        private static double[] EffectiveTensionByForceBalance(HydraulicModel model, State state, SimulationParameters parameters, Configuration configuration)
        {
            List<Piece> pieces = Pieces(configuration, state, parameters);
            SimulatorDrillString drillString = parameters.Drillstring;
            SimulatorTrajectory trajectory = parameters.Trajectory;
            double g = Constants.GravitationalAcceleration;
            double air = Math.Min(model.WellheadPressure, HydraulicConventions.AtmosphericPressure);
            double outlet = model.Circulation.OutletDepth;
            double Annulus(double x) => x <= outlet ? 0.0 : model.AnnulusPressureAlongStringAt(x) - air;
            // The mud inside the string is that of the hydraulic interior, which may start below the top of the mechanics' string
            double interiorTop = model.Circulation.StringTopDepth;
            double Area(double d) => 0.25 * Math.PI * d * d;
            double jet = model.BitMassRate * model.BitMassRate / (model.BitInletDensity * model.BitNozzleArea);

            int nodes = drillString.ElementLength.Count + 1;
            var tension = new double[nodes];
            for (int k = 0; k < nodes; k++)
            {
                double cut = drillString.RelativeNodeDepth[k] + drillString.InterpolateToLateral(state.ZDisplacement, k);
                // The force of the parts below the cut on it, positive downwards: the effective tension there
                double force = -jet;
                for (int p = 0; p < pieces.Count; p++)
                {
                    Piece piece = pieces[p];
                    if (piece.Bottom <= cut + 1e-9)
                        continue;
                    double top = Math.Max(piece.Top, cut);
                    // Shoulder at the bottom of the part: the annulus pressure on the face, up where the part is wider
                    // than the next one, down where it is narrower; the bit face takes the whole closed area
                    double below = p + 1 < pieces.Count ? Area(pieces[p + 1].OuterDiameter) : 0.0;
                    force += Annulus(piece.Bottom) * (below - Area(piece.OuterDiameter));
                    // Weight of the mud inside and shear on the surface, over 1 m slices
                    int slices = Math.Max(1, (int)Math.Ceiling(piece.Bottom - top));
                    double step = (piece.Bottom - top) / slices;
                    for (int s = 0; s < slices; s++)
                    {
                        double x0 = top + s * step, x1 = x0 + step, middle = 0.5 * (x0 + x1);
                        if (middle > interiorTop)
                            force += Area(piece.InnerDiameter) * model.StringDensityAt(middle) * g * (trajectory.VerticalDepthAt(x1) - trajectory.VerticalDepthAt(x0));
                        if (middle > outlet)
                        {
                            double hole = HydraulicFixtures.HoleDiameterAt(middle);
                            double limit = hole - 2.0 * AnnulusHydraulicGeometry.MinimumAnnularGap;
                            double pipe = Math.Min(piece.BodyDiameter, limit);
                            double joint = Math.Min(Math.Max(piece.JointDiameter, pipe), limit);
                            double flowArea = Area(hole) - Area(pipe);
                            double u = model.AnnulusVelocityAt(middle);
                            double jointLoss = piece.JointsPerLength * DrillStringHydraulicGeometry.RestrictionLossCoefficient((Area(hole) - Area(joint)) / flowArea);
                            // The annular flow runs up (+s of the annulus); it and the joints drag the string up, negative here
                            force -= InnerWallShear(u, pipe, hole, Viscosity) * Math.PI * pipe * step;
                            force -= 0.5 * jointLoss * model.AnnulusDensityAt(middle) * u * Math.Abs(u) * flowArea * step;
                        }
                    }
                }
                // At the cut: the annulus pressure on the closed area (effective tension) and the momentum of the mud entering
                // (at the bit node nothing hangs below the cut but the mud leaving through the nozzles: D3 eq. 2.1)
                int first = pieces.FindIndex(p => p.Bottom > cut + 1e-9);
                Piece atCut = first >= 0 ? pieces[first] : pieces[^1];
                double innerArea = Area(atCut.InnerDiameter);
                double entry = Math.Max(cut, interiorTop);
                double velocity = model.StringVelocityAt(entry);
                force += (first >= 0 ? Annulus(cut) * Area(atCut.OuterDiameter) : 0.0) + model.StringDensityAt(entry) * innerArea * velocity * velocity;
                // The cut holds what hangs below it
                tension[k] = force;
            }
            return tension;
        }

        /// <summary>
        /// A tension given at the lateral nodes, as first-order axial-torsional elements carry it: the compliance-weighted
        /// mean over each element, and at each node the mean of its elements.
        /// </summary>
        private static double[] AtAxialNodes(double[] lateral, SimulatorDrillString drillString)
        {
            int elements = drillString.AxialElementLength.Count;
            var sum = new double[elements];
            var weight = new double[elements];
            for (int k = 0; k < drillString.ElementLength.Count; k++)
            {
                int e = drillString.LateralToAxialElement[k];
                double compliance = drillString.ElementLength[k] / (drillString.ElementYoungModuli[k] * drillString.ElementArea[k]);
                sum[e] += compliance * 0.5 * (lateral[k] + lateral[k + 1]);
                weight[e] += compliance;
            }
            var nodal = new double[elements + 1];
            for (int j = 0; j <= elements; j++)
            {
                double above = j > 0 ? sum[j - 1] / weight[j - 1] : double.NaN;
                double below = j < elements ? sum[j] / weight[j] : double.NaN;
                nodal[j] = j == 0 ? below : j == elements ? above : 0.5 * (above + below);
            }
            return nodal;
        }

        /// <summary>(1 − 2ν)·(p_a·A_o − p_i·A_i) at the middle of each lateral element, absolute pressures [N].</summary>
        private static double[] PoissonTerm(HydraulicModel model, State state, SimulationParameters parameters)
        {
            SimulatorDrillString drillString = parameters.Drillstring;
            double air = Math.Min(model.WellheadPressure, HydraulicConventions.AtmosphericPressure);
            double outlet = model.Circulation.OutletDepth;
            int elements = drillString.ElementLength.Count;
            var term = new double[elements];
            double Depth(int k) => drillString.RelativeNodeDepth[k] + drillString.InterpolateToLateral(state.ZDisplacement, k);
            for (int k = 0; k < elements; k++)
            {
                double pa = 0.5 * ((Depth(k) <= outlet ? air : model.AnnulusPressureAt(Depth(k))) + (Depth(k + 1) <= outlet ? air : model.AnnulusPressureAt(Depth(k + 1))));
                double pi = 0.5 * (model.StringPressureAt(Depth(k)) + model.StringPressureAt(Depth(k + 1)));
                term[k] = (1.0 - 2.0 * drillString.PoissonRatio) * (pa * drillString.ElementOuterArea[k] - pi * drillString.ElementInnerArea[k]);
            }
            return term;
        }

        private static double MaximumDifference(IList<double> a, IList<double> b) =>
            Enumerable.Range(0, Math.Min(a.Count, b.Count)).Max(i => Math.Abs(a[i] - b[i]));

        private static double MaximumMagnitude(IList<double> a) => a.Max(Math.Abs);
    }
}
