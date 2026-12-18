using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling
{
    /// <summary>
    /// What the mechanics takes from the hydraulics in coupling mode TwoWay (stage 8 of the integration plan,
    /// derivation note D3 section 4): the loads of the circulating fluid on the string relative to the reference
    /// state of the static model, the Poisson term of each axial-torsional element, the mass of the fluid inside the
    /// string, and the change of the buoyant weight that the lateral pre-stress uses.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The mechanics measures its axial state from the static equilibrium of the reference state: the fluid at rest,
    /// without pump pressure, whose buoyant weight the static tension T^s holds (<see cref="SimulatorFlow.HydraulicReference"/>).
    /// Everything the transient hydraulics adds to that state is a load (D3 eq. 4.2 and 4.3), per lateral element k
    /// between its nodes at the current MDs x_k and x_k+1, positive downwards:
    /// </para>
    /// <list type="bullet">
    /// <item>the annulus pressure on the closed area, −A_o·(p_a(x_k+1) − p_a(x_k)): Archimedes with the current
    /// densities, the frictional and inertial pressure gradient of the annular flow, and, for the element that
    /// crosses the outlet, the force of the seal (the pressure above the outlet is that of the air);</item>
    /// <item>the weight of the fluid inside, A_i·ρ̄_i·g·(z_k+1 − z_k); the friction in the bore cancels against the
    /// pressure it costs the fluid (D3 section 3.2);</item>
    /// <item>minus the fluid part of the reference buoyant weight, which T^s already holds;</item>
    /// <item>the shear of the annular fluid on the string surface, τ_p·P_o·L;</item>
    /// <item>minus the rate of change of the momentum of the interior fluid relative to the pipe, from the last two
    /// hydraulic states.</item>
    /// </list>
    /// <para>
    /// The static tension takes the string to continue above its top node up to the surface with the closed area of
    /// the top element, the load of that part being carried by the top drive. When the top node lies below the outlet,
    /// the change of the annulus pressure at the top node from the reference acts on that area: the seal force with a
    /// back pressure, and the annular friction above the top node (<see cref="TopAnnulusForce"/>).
    /// </para>
    /// <para>
    /// Half of each element load goes to each of its lateral nodes, and the mechanics gathers them on the
    /// axial-torsional nodes as consistent loads. The momentum fluxes of the interior fluid cancel at every inner node
    /// and leave the inflow ρ·A_i·w² at the top of the string and the jet reaction −ṁ²/(ρ·A_TFA) at the bit, which
    /// pushes the bit up (axial jets). On bottom, the pump-off force −Δp_bit·A_po of a bit with a pump-off area
    /// A_po adds to it (D3 section 2.3).
    /// </para>
    /// <para>
    /// Π_e (D3 eq. 4.2) is the change of the Poisson term of the effective tension of axial-torsional element e,
    /// (1 − 2ν)·(Δp_a·A_o − Δp_i·A_i), with the pressures measured from the reference profile, weighted by the
    /// compliance of the lateral elements it holds. It acts like an initial strain.
    /// </para>
    /// <para>
    /// The fluid inside the string moves with the pipe; its mass, from the current densities, is added to the axial
    /// mass (D3 section 4.3) instead of being passed as a lagged load.
    /// </para>
    /// </remarks>
    public sealed class HydraulicToMechanical
    {
        // Momentum of the interior fluid relative to the pipe in each lateral element at the previous update [kg·m/s],
        // and the time of that update; empty before the first update and after the string changed
        private double[] previousMomentum = Array.Empty<double>();
        private double previousTime = double.NaN;
        // Lateral node loads and interior fluid mass, before they are gathered on the axial-torsional nodes
        private double[] lateralLoad = Array.Empty<double>();
        private double[] lateralMass = Array.Empty<double>();
        private double[] elementCompliance = Array.Empty<double>();

        /// <param name="bitPumpOffArea">Pump-off area of the bit [m²]: zero for none.</param>
        public HydraulicToMechanical(double bitPumpOffArea = 0.0)
        {
            if (!(bitPumpOffArea >= 0.0) || double.IsInfinity(bitPumpOffArea))
                throw new ArgumentOutOfRangeException(nameof(bitPumpOffArea), "The pump-off area of the bit must be zero or positive.");
            BitPumpOffArea = bitPumpOffArea;
        }

        /// <summary>Pump-off area of the bit [m²].</summary>
        public double BitPumpOffArea { get; }

        /// <summary>Time of the hydraulic state of the last update [s].</summary>
        public double Time { get; private set; } = double.NaN;

        /// <summary>Hydraulic load on each axial-torsional node, consistent with the lateral-node loads, positive downwards [N]. The Poisson term is apart.</summary>
        public double[] AxialNodalLoad { get; private set; } = Array.Empty<double>();

        /// <summary>Π_e: change of the Poisson term of the effective tension of each axial-torsional element [N].</summary>
        public double[] ElementPoisson { get; private set; } = Array.Empty<double>();

        /// <summary>Mass of the fluid inside the string carried by each axial-torsional node [kg].</summary>
        public double[] AxialFluidMass { get; private set; } = Array.Empty<double>();

        /// <summary>Change of the buoyant weight of each lateral element from the reference, for the lateral pre-stress [N/m].</summary>
        public double[] LateralWeightChange { get; private set; } = Array.Empty<double>();

        /// <summary>Distributed hydraulic load of each lateral element, Δq·L, positive downwards [N].</summary>
        public double[] ElementLoad { get; private set; } = Array.Empty<double>();

        /// <summary>Shear stress of the annular fluid on the string surface at the middle of each lateral element, positive downwards [Pa].</summary>
        public double[] SurfaceShearStress { get; private set; } = Array.Empty<double>();

        /// <summary>Annulus pressure at each lateral node, the air above the outlet [Pa, absolute].</summary>
        public double[] AnnulusPressure { get; private set; } = Array.Empty<double>();

        /// <summary>Pressure inside the string at each lateral node [Pa, absolute].</summary>
        public double[] StringPressure { get; private set; } = Array.Empty<double>();

        /// <summary>Jet reaction on the bit, positive downwards (so zero or negative) [N].</summary>
        public double BitJetForce { get; private set; }

        /// <summary>Pump-off force on the bit while it is on bottom, positive downwards [N].</summary>
        public double BitPumpOffForce { get; private set; }

        /// <summary>Momentum inflow at the top of the string, positive downwards [N].</summary>
        public double TopInflowForce { get; private set; }

        /// <summary>
        /// Change of the annulus load on the string above its top node, from the outlet down, positive downwards [N]:
        /// −A_o·[(p_a(x_top) − p_air) − (p^R_a(x_top) − p_wh)]. Zero when the top node lies above the outlet.
        /// </summary>
        public double TopAnnulusForce { get; private set; }

        /// <summary>Sum of the hydraulic loads on the string, positive downwards [N]: what they add to the weight the top drive holds at equilibrium.</summary>
        public double TotalLoad => AxialNodalLoad.Sum();

        /// <summary>
        /// Loads of the hydraulic state on the string in its current position.
        /// </summary>
        /// <param name="model">The hydraulic model, at the same time as the mechanics.</param>
        /// <param name="state">State of the mechanics.</param>
        /// <param name="parameters">Parameters of the mechanics, with the reference profiles of <see cref="SimulatorFlow"/>.</param>
        /// <param name="bitOnBottom">True while the bit is on bottom: the pump-off force acts.</param>
        public void Update(HydraulicModel model, State state, SimulationParameters parameters, bool bitOnBottom)
        {
            ArgumentNullException.ThrowIfNull(model);
            ArgumentNullException.ThrowIfNull(state);
            ArgumentNullException.ThrowIfNull(parameters);
            SimulatorDrillString drillString = parameters.Drillstring;
            SimulatorFlow flow = parameters.Flow;
            SimulatorTrajectory trajectory = parameters.Trajectory;
            int elements = drillString.ElementLength.Count;
            int nodes = elements + 1;
            int axialElements = drillString.AxialElementLength.Count;
            double g = Constants.GravitationalAcceleration;
            double time = model.Time;
            bool sameString = previousMomentum.Length == elements;
            Allocate(elements, axialElements);

            // The air above the outlet: atmospheric, or the wellhead pressure if that is given lower, so that a
            // string at rest under the configured wellhead pressure feels no seal force
            double air = Math.Min(model.WellheadPressure, HydraulicConventions.AtmosphericPressure);
            double outlet = model.Circulation.OutletDepth;
            double wellhead = model.WellheadPressure;
            // The mechanics' string may reach above the top of the hydraulic string interior: there the interior keeps
            // its reference mud and no flow, and the inflow enters at the hydraulic top; its pressure departs from the
            // reference by as much as at the hydraulic top, which carries the pump pressure up to the top drive
            double hydraulicTop = model.Circulation.StringTopDepth;

            // Hydraulic state at the lateral nodes, at their current MDs
            var depth = new double[nodes];
            var verticalDepth = new double[nodes];
            var annulusDensity = new double[nodes];
            var stringDensity = new double[nodes];
            var stringVelocity = new double[nodes];
            var annulusReference = new double[nodes];
            var stringReference = new double[nodes];
            for (int k = 0; k < nodes; k++)
            {
                double x = drillString.RelativeNodeDepth[k] + drillString.InterpolateToLateral(state.ZDisplacement, k);
                depth[k] = x;
                verticalDepth[k] = trajectory.VerticalDepthAt(x);
                bool inAir = x <= outlet;
                AnnulusPressure[k] = inAir ? air : model.AnnulusPressureAlongStringAt(x);
                annulusDensity[k] = inAir ? 0.0 : model.AnnulusDensityAt(x);
                // Reference pressures of the Poisson term: the wellhead pressure plus the hydrostatic columns of the
                // static profiles; air above the datum, where the reference string stands empty in air
                bool referenceInAir = drillString.RelativeNodeDepth[k] <= 0.0;
                annulusReference[k] = referenceInAir ? air : wellhead + flow.HydrostaticAnnulusPressure[k];
                stringReference[k] = referenceInAir ? air : wellhead + flow.HydrostaticStringPressure[k];
                bool aboveInterior = x < hydraulicTop;
                StringPressure[k] = aboveInterior ? double.NaN : model.StringPressureAt(x);
                stringDensity[k] = model.StringDensityAt(Math.Max(x, hydraulicTop));
                stringVelocity[k] = aboveInterior ? 0.0 : model.StringVelocityAt(x);
            }
            int firstInside = Array.FindIndex(depth, x => x >= hydraulicTop);
            if (firstInside > 0)
            {
                // Departure from the reference at the hydraulic top, the reference interpolated between the nodes around it
                int above = firstInside - 1;
                double fraction = (hydraulicTop - depth[above]) / (depth[firstInside] - depth[above]);
                double referenceAtTop = stringReference[above] + fraction * (stringReference[firstInside] - stringReference[above]);
                double departure = model.StringPressureAt(hydraulicTop) - referenceAtTop;
                for (int k = 0; k < firstInside; k++)
                    StringPressure[k] = stringReference[k] + departure;
            }
            else if (firstInside < 0)
                Array.Copy(stringReference, StringPressure, nodes);

            double dt = time - previousTime;
            bool transient = sameString && dt > 0.0;
            double poisson = drillString.PoissonRatio;
            for (int k = 0; k < elements; k++)
            {
                double length = drillString.ElementLength[k];
                double outerArea = drillString.ElementOuterArea[k];
                double innerArea = drillString.ElementInnerArea[k];
                double steelWeight = g * drillString.SteelDensity * drillString.ElementArea[k] * drillString.ElementWeightCorrectionFactor[k];
                double cosine = Math.Cos(0.5 * (trajectory.InterpolatedThetaAtNode[k] + trajectory.InterpolatedThetaAtNode[k + 1]));
                // Fluid part of the reference buoyant weight along the axis, as the static tension holds it
                double referenceFluidWeight = flow.BuoyantWeightPerLength[k] - steelWeight;
                double reference = referenceFluidWeight * cosine * length;
                // The part of the element inside the hydraulic string interior holds the mud of the hydraulics; the rest of
                // its submerged part, as the static model takes it, keeps the reference mud
                double span = depth[k + 1] - depth[k];
                double inside = Math.Clamp((depth[k + 1] - Math.Max(depth[k], hydraulicTop)) / span, 0.0, 1.0);
                double referenceTop = drillString.RelativeNodeDepth[k], referenceBottom = drillString.RelativeNodeDepth[k + 1];
                double submergedReference = referenceBottom <= 0.0 ? 0.0 : referenceTop >= 0.0 ? 1.0 : referenceBottom / (referenceBottom - referenceTop);
                double meanStringDensity = 0.5 * (stringDensity[k] + stringDensity[k + 1]) * inside
                                         + flow.StringDensity[k] * Math.Max(submergedReference - inside, 0.0);
                double annulus = -outerArea * (AnnulusPressure[k + 1] - AnnulusPressure[k]);
                double interior = innerArea * meanStringDensity * g * (verticalDepth[k + 1] - verticalDepth[k]);
                // Shear on the surface of the part of the element below the outlet
                double middle = 0.5 * (depth[k] + depth[k + 1]);
                double submerged = depth[k] >= outlet ? 1.0 : depth[k + 1] <= outlet ? 0.0 : (depth[k + 1] - outlet) / (depth[k + 1] - depth[k]);
                double shear = submerged > 0.0 ? model.Circulation.StringSurfaceShearStressAt(Math.Max(middle, outlet + 0.5 * submerged * (depth[k + 1] - depth[k]))) : 0.0;
                SurfaceShearStress[k] = shear;
                double surface = shear * Math.Sqrt(4.0 * Math.PI * outerArea) * submerged * length;
                // Interior momentum relative to the pipe, ∫ρ·A_i·w dx, and its rate of change since the last update
                double momentum = length * innerArea * 0.5 * (stringDensity[k] * stringVelocity[k] + stringDensity[k + 1] * stringVelocity[k + 1]);
                double inertia = transient ? -(momentum - previousMomentum[k]) / dt : 0.0;
                previousMomentum[k] = momentum;

                double load = annulus + interior - reference + surface + inertia;
                ElementLoad[k] = load;
                lateralLoad[k] += 0.5 * load;
                lateralLoad[k + 1] += 0.5 * load;
                // Interior fluid carried along by the pipe
                double fluidMass = innerArea * meanStringDensity * length;
                lateralMass[k] += 0.5 * fluidMass;
                lateralMass[k + 1] += 0.5 * fluidMass;
                // Buoyant weight with the current densities minus that of the reference
                double meanAnnulusDensity = 0.5 * (annulusDensity[k] + annulusDensity[k + 1]);
                LateralWeightChange[k] = g * (innerArea * meanStringDensity - outerArea * meanAnnulusDensity) - referenceFluidWeight;
                // Poisson term over the compliance of the element, gathered per axial-torsional element
                double annulusChange = 0.5 * (AnnulusPressure[k] + AnnulusPressure[k + 1]) - 0.5 * (annulusReference[k] + annulusReference[k + 1]);
                double stringChange = 0.5 * (StringPressure[k] + StringPressure[k + 1]) - 0.5 * (stringReference[k] + stringReference[k + 1]);
                elementCompliance[drillString.LateralToAxialElement[k]] += (1.0 - 2.0 * poisson) * (annulusChange * outerArea - stringChange * innerArea)
                                                                           * length / (drillString.ElementYoungModuli[k] * drillString.ElementArea[k]);
            }
            for (int e = 0; e < axialElements; e++)
                ElementPoisson[e] = drillString.AxialElementYoungModuli[e] * drillString.AxialElementArea[e] / drillString.AxialElementLength[e] * elementCompliance[e];

            // Momentum fluxes: the inflow at the top of the hydraulic string, the jets at the bit
            double topVelocity = model.StringVelocityAt(Math.Max(depth[0], hydraulicTop));
            TopInflowForce = model.StringDensityAt(Math.Max(depth[0], hydraulicTop)) * drillString.ElementInnerArea[0] * topVelocity * topVelocity;
            double bitRate = model.BitMassRate;
            BitJetForce = -bitRate * bitRate / (model.BitInletDensity * model.BitNozzleArea);
            BitPumpOffForce = bitOnBottom ? -Math.Max(model.BitPressureDrop, 0.0) * BitPumpOffArea : 0.0;
            TopAnnulusForce = depth[0] > outlet
                ? -drillString.ElementOuterArea[0] * ((AnnulusPressure[0] - air) - flow.HydrostaticAnnulusPressure[0])
                : 0.0;
            lateralLoad[0] += TopInflowForce + TopAnnulusForce;
            lateralLoad[elements] += BitJetForce + BitPumpOffForce;

            drillString.ConsistentNodalLoad(lateralLoad, AxialNodalLoad);
            drillString.ConsistentNodalLoad(lateralMass, AxialFluidMass);
            previousTime = time;
            Time = time;
        }

        /// <summary>Sizes the arrays for the string and clears the accumulators; a new size forgets the momentum history.</summary>
        private void Allocate(int elements, int axialElements)
        {
            int nodes = elements + 1;
            if (previousMomentum.Length != elements)
            {
                previousMomentum = new double[elements];
                previousTime = double.NaN;
                lateralLoad = new double[nodes];
                lateralMass = new double[nodes];
                ElementLoad = new double[elements];
                SurfaceShearStress = new double[elements];
                LateralWeightChange = new double[elements];
                AnnulusPressure = new double[nodes];
                StringPressure = new double[nodes];
            }
            if (elementCompliance.Length != axialElements)
            {
                elementCompliance = new double[axialElements];
                ElementPoisson = new double[axialElements];
                AxialNodalLoad = new double[axialElements + 1];
                AxialFluidMass = new double[axialElements + 1];
            }
            Array.Clear(lateralLoad);
            Array.Clear(lateralMass);
            Array.Clear(elementCompliance);
        }
    }
}
