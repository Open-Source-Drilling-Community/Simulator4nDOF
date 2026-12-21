using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Carries the transient temperature of stage 12 through the network (derivation note D5): the thermal step of the
    /// conduits before each hydraulic step, the mixing of the nodes and the heating of the lumped elements after it.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Order.</b> Before the hydraulic step (<see cref="BeginStep"/>), every conduit advances its rock, exchanges heat
    /// with the conduits it surrounds and carries its temperature to the new level, so that the node solves of the step
    /// evaluate the end densities at the new temperature and the compatibility relations carry DT/Dt through s₁*. After it
    /// (<see cref="EndStep"/>), the conduits record Dp/Dt, and the nodes mix what flowed into them over the step, with the
    /// masses the network booked, as the composition of stage 11 does.
    /// </para>
    /// <para>
    /// <b>Nodes.</b> What flows into a node mixes by heat capacity, T = Σ m·c_p·T/Σ m·c_p, and leaves with that temperature;
    /// a pump injects at its own temperature (<see cref="HydraulicNode.SetExternalTemperature"/>). A node's storage keeps
    /// its own temperature, mixed with what it gains and given back with what it loses, like the dead volume of stage 11.
    /// </para>
    /// <para>
    /// <b>Lumped elements.</b> A lumped element is too short to exchange heat with the walls, but the energy equation across
    /// it gives the fluid c_p·ΔT = βT·g·Δz + (1 − βT)·Δp_f/ρ − w_shaft per unit mass (D5 eq. 2.7), with Δp_f = p_up −
    /// p_down + ρ·g·Δz the frictional pressure loss and w_shaft the work a mud motor gives its shaft: at the bit nozzles the
    /// mud heats by about (1 − βT)·Δp/(ρ·c_p), a few kelvin. It is booked as heat into the downstream node, m·(…) over the
    /// step, which needs no division by a mass rate that can vanish.
    /// </para>
    /// </remarks>
    internal sealed class ThermalTransport
    {
        // Sweeps over the nodes stop when no temperature moves by more than this [K]
        private const double SweepTolerance = 1e-12;

        private readonly HeatTransferSettings settings;
        private readonly ILiquidPvtModel pvt;
        private readonly FluidSet? fluids;
        private readonly ConduitBranch[] branches;
        private readonly HydraulicNode[] nodes;
        private readonly HydraulicLink[] links;
        private readonly int[] inletNode;
        private readonly int[] outletNode;
        private readonly int[] linkNode1;
        private readonly int[] linkNode2;
        // Counters at the start of the step, and the masses of the step: from each branch end into its node, along each
        // link from node 1 to node 2, from the outside into each node
        private readonly double[] inletBefore;
        private readonly double[] outletBefore;
        private readonly double[] linkBefore;
        private readonly double[] externalBefore;
        private readonly double[] inletIntoNode;
        private readonly double[] outletIntoNode;
        private readonly double[] linkMass;
        private readonly double[] externalMass;
        // Per link, the heat it gives the fluid over the step [J]; per node, the inflow that does not depend on other nodes
        // (Σ m·c_p·T and Σ m·c_p), and the outflow mass
        private readonly double[] linkHeat;
        private readonly double[] fixedEnergy;
        private readonly double[] fixedCapacity;
        private readonly double[] outflowMass;

        public ThermalTransport(HeatTransferSettings settings, ILiquidPvtModel pvt, FluidSet? fluids, ConduitBranch[] branches, HydraulicNode[] nodes, HydraulicLink[] links)
        {
            this.settings = settings;
            this.pvt = pvt;
            this.fluids = fluids;
            this.branches = branches;
            this.nodes = nodes;
            this.links = links;
            inletNode = new int[branches.Length];
            outletNode = new int[branches.Length];
            for (int n = 0; n < nodes.Length; n++)
            {
                foreach (var (branch, end) in nodes[n].Ends)
                {
                    int b = Array.IndexOf(branches, branch);
                    if (end == FlowPathEnd.Inlet)
                        inletNode[b] = n;
                    else
                        outletNode[b] = n;
                }
            }
            linkNode1 = links.Select(link => Array.IndexOf(nodes, link.Node1)).ToArray();
            linkNode2 = links.Select(link => Array.IndexOf(nodes, link.Node2)).ToArray();
            inletBefore = new double[branches.Length];
            outletBefore = new double[branches.Length];
            linkBefore = new double[links.Length];
            externalBefore = new double[nodes.Length];
            inletIntoNode = new double[branches.Length];
            outletIntoNode = new double[branches.Length];
            linkMass = new double[links.Length];
            externalMass = new double[nodes.Length];
            linkHeat = new double[links.Length];
            fixedEnergy = new double[nodes.Length];
            fixedCapacity = new double[nodes.Length];
            outflowMass = new double[nodes.Length];
            Balance = new NetworkHeatBalance(FluidHeat, RockHeat);
        }

        /// <summary>The heat balance since the state was set.</summary>
        public NetworkHeatBalance Balance { get; }

        /// <summary>A new state was set: the nodes start from the temperature they have, the counters from zero.</summary>
        public void Initialize()
        {
            foreach (HydraulicNode node in nodes)
                node.InitializeTemperature();
            Balance.Reset();
        }

        /// <summary>The network was rebuilt after an event: new nodes start from their temperature, the others keep theirs.</summary>
        public void Adopt()
        {
            foreach (HydraulicNode node in nodes)
            {
                if (!node.CarriesTemperature)
                    node.InitializeTemperature();
                else
                    node.RefreshLevelTemperature();
            }
        }

        /// <summary>The thermal step of the conduits, before the hydraulic step from <paramref name="time"/>.</summary>
        public void BeginStep(double timeStep, double time)
        {
            for (int b = 0; b < branches.Length; b++)
            {
                inletBefore[b] = branches[b].CumulativeInletMass;
                outletBefore[b] = branches[b].CumulativeOutletMass;
            }
            for (int l = 0; l < links.Length; l++)
                linkBefore[l] = links[l].CumulativeMass;
            for (int n = 0; n < nodes.Length; n++)
                externalBefore[n] = nodes[n].CumulativeExternalMass;

            // Rock and films first, in every conduit, since the exchange between two conduits needs the films of both
            foreach (ConduitBranch branch in branches)
                branch.BeginThermalStep(timeStep, time, Balance);
            foreach (ConduitBranch branch in branches)
                branch.ExchangeWithPartners();
            for (int b = 0; b < branches.Length; b++)
                branches[b].AdvanceTemperature(timeStep, nodes[inletNode[b]].FlowTemperature, nodes[outletNode[b]].FlowTemperature, Balance);
            foreach (HydraulicNode node in nodes)
                node.BeginThermalStep();
        }

        /// <summary>After the hydraulic step: Dp/Dt in the conduits, the heating of the lumped elements and the mixing of the nodes.</summary>
        public void EndStep(double timeStep)
        {
            foreach (ConduitBranch branch in branches)
                branch.EndThermalStep(timeStep);

            // 1. Masses of the step
            for (int b = 0; b < branches.Length; b++)
            {
                inletIntoNode[b] = -(branches[b].CumulativeInletMass - inletBefore[b]);
                outletIntoNode[b] = branches[b].CumulativeOutletMass - outletBefore[b];
            }
            for (int l = 0; l < links.Length; l++)
            {
                linkMass[l] = links[l].CumulativeMass - linkBefore[l];
                linkHeat[l] = LinkHeat(l, timeStep);
                Balance.DissipatedHeat += linkHeat[l];
            }

            // 2. The inflow of each node from its branch ends and the outside
            Array.Clear(fixedEnergy);
            Array.Clear(fixedCapacity);
            Array.Clear(outflowMass);
            for (int n = 0; n < nodes.Length; n++)
            {
                HydraulicNode node = nodes[n];
                externalMass[n] = node.CumulativeExternalMass - externalBefore[n];
                if (externalMass[n] > 0.0)
                {
                    double injected = node.ExternalTemperature ?? node.FlowTemperature;
                    double capacity = externalMass[n] * HeatCapacity(node, injected);
                    fixedEnergy[n] += capacity * injected;
                    fixedCapacity[n] += capacity;
                    Balance.ExternalHeat += capacity * injected;
                }
                else
                {
                    outflowMass[n] -= externalMass[n];
                }
            }
            for (int b = 0; b < branches.Length; b++)
            {
                AddBranchExchange(b, inletNode[b], inletIntoNode[b], FlowPathEnd.Inlet);
                AddBranchExchange(b, outletNode[b], outletIntoNode[b], FlowPathEnd.Outlet);
            }
            for (int l = 0; l < links.Length; l++)
                outflowMass[linkMass[l] >= 0.0 ? linkNode1[l] : linkNode2[l]] += Math.Abs(linkMass[l]);

            // 3. Mix every node, the links carrying the temperature of their upstream node and their heat, sweeping until
            //    nothing changes
            for (int sweep = 0; sweep <= nodes.Length; sweep++)
            {
                double change = 0.0;
                for (int n = 0; n < nodes.Length; n++)
                {
                    if (sweep > 0 && nodes[n].Links.Count == 0)
                        continue;
                    change = Math.Max(change, Mix(n));
                }
                if (change <= SweepTolerance)
                    break;
            }

            // 4. The storages take up what their node gained, or give back what it lost; the outside takes what leaves
            for (int n = 0; n < nodes.Length; n++)
            {
                HydraulicNode node = nodes[n];
                double inflow = FixedInflowMass(n) + LinkInflowMass(n);
                double gain = inflow - outflowMass[n];
                double stored = node.StorageMass;
                if (gain > 0.0 && stored > 0.0)
                {
                    double before = Math.Max(stored - gain, 0.0);
                    node.StorageTemperature = (before * node.StorageTemperature + gain * node.FlowTemperature) / (before + gain);
                }
                if (externalMass[n] < 0.0)
                    Balance.ExternalHeat += externalMass[n] * HeatCapacity(node, node.FlowTemperature) * node.FlowTemperature;
            }
        }

        /// <summary>Mass into node n from its branch ends and the outside over the step [kg].</summary>
        private double FixedInflowMass(int n)
        {
            double mass = externalMass[n] > 0.0 ? externalMass[n] : 0.0;
            for (int b = 0; b < branches.Length; b++)
            {
                if (inletNode[b] == n && inletIntoNode[b] > 0.0)
                    mass += inletIntoNode[b];
                if (outletNode[b] == n && outletIntoNode[b] > 0.0)
                    mass += outletIntoNode[b];
            }
            return mass;
        }

        /// <summary>Mass the links bring into node n over the step [kg].</summary>
        private double LinkInflowMass(int n)
        {
            double mass = 0.0;
            for (int l = 0; l < links.Length; l++)
            {
                if ((linkNode2[l] == n && linkMass[l] > 0.0) || (linkNode1[l] == n && linkMass[l] < 0.0))
                    mass += Math.Abs(linkMass[l]);
            }
            return mass;
        }

        /// <summary>What a branch end exchanged with its node over the step: an inflow at the end's temperature, or an outflow.</summary>
        private void AddBranchExchange(int b, int n, double intoNode, FlowPathEnd end)
        {
            if (intoNode > 0.0)
            {
                ConduitBranch branch = branches[b];
                double temperature = branch.EndTemperature(end);
                double capacity = intoNode * branch.EndHeatCapacity(end);
                fixedEnergy[n] += capacity * temperature;
                fixedCapacity[n] += capacity;
            }
            else
            {
                outflowMass[n] -= intoNode;
            }
        }

        /// <summary>
        /// The temperature of what flows through node n: its inflows, and what its storage gives back when the node loses
        /// mass, mixed by heat capacity; unchanged without inflow.
        /// </summary>
        /// <returns>The change of the temperature [K].</returns>
        private double Mix(int n)
        {
            HydraulicNode node = nodes[n];
            double energy = fixedEnergy[n], capacity = fixedCapacity[n], inflow = FixedInflowMass(n);
            for (int l = 0; l < links.Length; l++)
            {
                int from;
                if (linkNode2[l] == n && linkMass[l] > 0.0)
                    from = linkNode1[l];
                else if (linkNode1[l] == n && linkMass[l] < 0.0)
                    from = linkNode2[l];
                else
                    continue;
                HydraulicNode upstream = nodes[from];
                double carried = Math.Abs(linkMass[l]);
                double linkCapacity = carried * HeatCapacity(upstream, upstream.FlowTemperature);
                energy += linkCapacity * upstream.FlowTemperature + linkHeat[l];
                capacity += linkCapacity;
                inflow += carried;
            }
            double released = Math.Max(outflowMass[n] - inflow, 0.0);
            if (released > 0.0 && node.StorageTemperature > 0.0)
            {
                double storedCapacity = released * HeatCapacity(node, node.StorageTemperature);
                energy += storedCapacity * node.StorageTemperature;
                capacity += storedCapacity;
            }
            if (!(capacity > 0.0))
                return 0.0;
            double temperature = energy / capacity;
            double change = Math.Abs(temperature - node.FlowTemperature);
            node.SetFlowTemperature(temperature);
            return change;
        }

        /// <summary>
        /// Heat a lumped element gives the fluid over the step [J]: m·[(1 − βT)·Δp_f/ρ + βT·g·Δz] in the direction of the
        /// flow, less the work of a motor shaft, with the pressures of the new level and the frozen density of the step.
        /// </summary>
        private double LinkHeat(int l, double timeStep)
        {
            double mass = linkMass[l];
            if (mass == 0.0)
                return 0.0;
            HydraulicLink link = links[l];
            double density = link.Density;
            double temperature = link.Temperature;
            if (!(density > 0.0) || !(temperature > 0.0))
                return 0.0;
            double gravity = Constants.GravitationalAcceleration;
            double p1 = link.Node1.Pressure, p2 = link.Node2.Pressure;
            double dz = link.VerticalDepthChange;
            // In the direction of the flow: upstream minus downstream pressure plus the head ρ·g·Δz the flow descends
            bool forward = mass > 0.0;
            double descent = forward ? dz : -dz;
            double frictionLoss = (forward ? p1 - p2 : p2 - p1) + density * gravity * descent;
            double expansivityTemperature = -pvt.Evaluate(0.5 * (p1 + p2), temperature).DensityTemperatureDerivative / density * temperature;
            double perMass = 0.0;
            if (settings.ViscousDissipation)
                perMass += frictionLoss / density;
            if (settings.PressureWork)
                perMass += expansivityTemperature * (gravity * descent - frictionLoss / density);
            double heat = Math.Abs(mass) * perMass;
            if (settings.ViscousDissipation && forward && link.Element is PositiveDisplacementMotor motor)
            {
                var context = new LumpedElementContext
                {
                    Pressure1 = p1 + density * gravity * dz,
                    Pressure2 = p2,
                    Density = density,
                    Temperature = temperature
                };
                heat -= motor.ShaftPower(context) * timeStep;
            }
            return heat;
        }

        /// <summary>c_p of what flows through a node at a temperature [J/(kg·K)].</summary>
        private double HeatCapacity(HydraulicNode node, double temperature) =>
            fluids != null && node.CarriesComposition
                ? fluids.SpecificHeatCapacity(temperature, node.CompositionSpan, settings.Fluid)
                : settings.Fluid.SpecificHeatCapacity(temperature);

        /// <summary>Heat content of the fluid: the conduits and the node storages [J].</summary>
        private double FluidHeat()
        {
            double sum = 0.0;
            foreach (ConduitBranch branch in branches)
                sum += branch.FluidHeatContent;
            foreach (HydraulicNode node in nodes)
            {
                double stored = node.StorageMass;
                if (stored > 0.0 && node.StorageTemperature > 0.0)
                    sum += stored * HeatCapacity(node, node.StorageTemperature) * node.StorageTemperature;
            }
            return sum;
        }

        /// <summary>Heat content of the rock [J].</summary>
        private double RockHeat()
        {
            double sum = 0.0;
            foreach (ConduitBranch branch in branches)
                sum += branch.FormationHeatContent;
            return sum;
        }
    }
}
