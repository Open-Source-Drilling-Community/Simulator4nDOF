using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Carries the composition through the network after each hydraulic step (stage 11 of the integration plan, the last
    /// line of the step of section 3.4): the branches give and take batches at their ends, the nodes mix what flows into
    /// them, and the links carry the composition of their upstream node.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Masses exchanged.</b> Over a step, an end of a branch, a link or the outside of a node exchanges the mass that
    /// the network books for it: the increments of <see cref="ConduitBranch.CumulativeInletMass"/>,
    /// <see cref="ConduitBranch.CumulativeOutletMass"/>, <see cref="HydraulicLink.CumulativeMass"/> and
    /// <see cref="HydraulicNode.CumulativeExternalMass"/>, so that the mass of each fluid balances with the mass the
    /// network counts.
    /// </para>
    /// <para>
    /// <b>Nodes.</b> What flows into a node mixes by mass and leaves with that composition: eq. (92) of the paper, taken
    /// over the exchanges that actually flow into the node over the step, whichever their direction (section 8 of the
    /// plan). A node's storage (a short dead end such as the open hole lumped at the bit, half the volume of a lumped
    /// element) is a dead volume: it does not mix with the flow through the node, it only takes up the mass the node gains,
    /// with the composition flowing through, and gives back the mass the node loses, with its own composition. A stirred
    /// storage would smear a pill passing a lumped open hole over minutes. What a pressure condition lets in (the returns
    /// flowing back) has the composition the node had; what a mass-rate condition injects has the composition given to the
    /// node (<see cref="HydraulicNode.SetExternalComposition"/>), the pump's fluid.
    /// </para>
    /// <para>
    /// <b>Order.</b> The nodes joined by links depend on each other through the links' flow directions. They are mixed by
    /// sweeps in network order until no composition changes, at most once per node and once more: a chain of links with one
    /// flow direction needs one sweep in that direction.
    /// </para>
    /// </remarks>
    internal sealed class CompositionTransport
    {
        // Sweeps over the nodes stop when no mass fraction moves by more than this
        private const double SweepTolerance = 1e-15;

        private readonly FluidSet fluids;
        private readonly int fluidCount;
        private readonly ConduitBranch[] branches;
        private readonly HydraulicNode[] nodes;
        private readonly HydraulicLink[] links;
        // Index of the node at each end of each branch, of the two nodes of each link
        private readonly int[] inletNode;
        private readonly int[] outletNode;
        private readonly int[] linkNode1;
        private readonly int[] linkNode2;
        // Counters at the start of the step
        private readonly double[] inletBefore;
        private readonly double[] outletBefore;
        private readonly double[] linkBefore;
        private readonly double[] externalBefore;
        // Over the step: mass from each branch end into its node (negative: from the node into the branch), the composition
        // of what a branch gave its node, the mass a link carried from node 1 to node 2, the external mass into each node
        private readonly double[] inletIntoNode;
        private readonly double[] outletIntoNode;
        private readonly double[] inletGiven;
        private readonly double[] outletGiven;
        private readonly double[] linkMass;
        private readonly double[] externalMass;
        // Per node: the composition before the step, the inflow from branches and the outside (mass and composition sums),
        // the outflow, the mass and composition the storage gives back
        private readonly double[] previous;
        private readonly double[] fixedInflow;
        private readonly double[] fixedInflowMass;
        private readonly double[] outflowMass;
        private readonly double[] scratch;

        public CompositionTransport(FluidSet fluids, ConduitBranch[] branches, HydraulicNode[] nodes, HydraulicLink[] links)
        {
            this.fluids = fluids;
            fluidCount = fluids.Count;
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
            inletGiven = new double[branches.Length * fluidCount];
            outletGiven = new double[branches.Length * fluidCount];
            linkMass = new double[links.Length];
            externalMass = new double[nodes.Length];
            previous = new double[nodes.Length * fluidCount];
            fixedInflow = new double[nodes.Length * fluidCount];
            fixedInflowMass = new double[nodes.Length];
            outflowMass = new double[nodes.Length];
            scratch = new double[fluidCount];
        }

        /// <summary>Number of fluids.</summary>
        public int FluidCount => fluidCount;

        /// <summary>
        /// A new state was set (network synchronised): the branches rebuild their batches from their layouts with the masses of
        /// the state, and the nodes start from the composition of their first branch end (fluid 0 for a node without one).
        /// </summary>
        public void Initialize()
        {
            foreach (ConduitBranch branch in branches)
                branch.RebaseComposition();
            foreach (HydraulicNode node in nodes)
                InitializeNode(node);
        }

        /// <summary>
        /// The network was rebuilt after an event of a moving string: the nodes that already carry a composition keep it, the
        /// new ones start from their first branch end.
        /// </summary>
        public void Adopt()
        {
            foreach (HydraulicNode node in nodes)
            {
                if (!node.CarriesComposition)
                    InitializeNode(node);
            }
        }

        private void InitializeNode(HydraulicNode node)
        {
            if (node.Ends.Count > 0)
                node.InitializeComposition(fluids, node.Ends[0].Branch.EndComposition(node.Ends[0].End));
            else
                node.InitializeComposition(fluids, fluids.Pure(0));
        }

        /// <summary>Mass of each fluid in the network, the batches of the branches and the storage of the nodes [kg].</summary>
        public void FluidMasses(Span<double> masses)
        {
            masses.Clear();
            foreach (ConduitBranch branch in branches)
                branch.AddFluidMasses(masses);
            foreach (HydraulicNode node in nodes)
            {
                for (int k = 0; k < fluidCount; k++)
                    masses[k] += node.StoredFluidMass(k);
            }
        }

        /// <summary>Records the counters before a step.</summary>
        public void BeginStep()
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
        }

        /// <summary>Carries the composition over the step just committed.</summary>
        public void EndStep()
        {
            // 1. What each branch end exchanged with its node: the branch gives up what left it, with its composition
            for (int b = 0; b < branches.Length; b++)
            {
                ConduitBranch branch = branches[b];
                // Into the branch through the inlet is out of the inlet node; out through the outlet is into the outlet node
                inletIntoNode[b] = -(branch.CumulativeInletMass - inletBefore[b]);
                outletIntoNode[b] = branch.CumulativeOutletMass - outletBefore[b];
                if (inletIntoNode[b] > 0.0)
                    branch.TakeAtEnd(FlowPathEnd.Inlet, inletIntoNode[b], inletGiven.AsSpan(b * fluidCount, fluidCount));
                if (outletIntoNode[b] > 0.0)
                    branch.TakeAtEnd(FlowPathEnd.Outlet, outletIntoNode[b], outletGiven.AsSpan(b * fluidCount, fluidCount));
            }
            for (int l = 0; l < links.Length; l++)
                linkMass[l] = links[l].CumulativeMass - linkBefore[l];

            // 2. The inflow of each node that does not depend on other nodes: branch ends and the outside
            Array.Clear(fixedInflow);
            Array.Clear(fixedInflowMass);
            Array.Clear(outflowMass);
            for (int n = 0; n < nodes.Length; n++)
            {
                HydraulicNode node = nodes[n];
                node.CompositionSpan.CopyTo(previous.AsSpan(n * fluidCount, fluidCount));
                externalMass[n] = node.CumulativeExternalMass - externalBefore[n];
                if (externalMass[n] > 0.0)
                    AddInflow(n, externalMass[n], node.ExternalComposition ?? (ReadOnlySpan<double>)previous.AsSpan(n * fluidCount, fluidCount));
                else
                    outflowMass[n] -= externalMass[n];
            }
            for (int b = 0; b < branches.Length; b++)
            {
                if (inletIntoNode[b] > 0.0)
                    AddInflow(inletNode[b], inletIntoNode[b], inletGiven.AsSpan(b * fluidCount, fluidCount));
                else
                    outflowMass[inletNode[b]] -= inletIntoNode[b];
                if (outletIntoNode[b] > 0.0)
                    AddInflow(outletNode[b], outletIntoNode[b], outletGiven.AsSpan(b * fluidCount, fluidCount));
                else
                    outflowMass[outletNode[b]] -= outletIntoNode[b];
            }
            for (int l = 0; l < links.Length; l++)
            {
                // A link takes from its upstream node: an outflow there
                outflowMass[linkMass[l] >= 0.0 ? linkNode1[l] : linkNode2[l]] += Math.Abs(linkMass[l]);
            }

            // 3. Mix every node, the links carrying the composition of their upstream node, sweeping until nothing changes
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

            // 4. The storage takes up what the node gained, or gives back what it lost; the outside books its exchange
            for (int n = 0; n < nodes.Length; n++)
            {
                HydraulicNode node = nodes[n];
                double inflow = LinkInflow(n, fixedInflowMass[n], null);
                double gain = inflow - outflowMass[n];
                if (gain > 0.0)
                    node.AddStoredFluidMass(gain, node.CompositionSpan);
                else if (gain < 0.0)
                    node.AddStoredFluidMass(gain, node.StorageCompositionSpan);
                _ = node.StorageCompositionSpan;
                if (externalMass[n] > 0.0)
                    node.AddExternalFluidMass(externalMass[n], node.ExternalComposition ?? (ReadOnlySpan<double>)previous.AsSpan(n * fluidCount, fluidCount));
                else if (externalMass[n] < 0.0)
                    node.AddExternalFluidMass(externalMass[n], node.CompositionSpan);
            }

            // 5. The branches take what their nodes gave them, then lay their batches out again
            for (int b = 0; b < branches.Length; b++)
            {
                ConduitBranch branch = branches[b];
                if (inletIntoNode[b] < 0.0)
                    branch.GiveAtEnd(FlowPathEnd.Inlet, -inletIntoNode[b], nodes[inletNode[b]].CompositionSpan);
                if (outletIntoNode[b] < 0.0)
                    branch.GiveAtEnd(FlowPathEnd.Outlet, -outletIntoNode[b], nodes[outletNode[b]].CompositionSpan);
                branch.UpdateComposition();
            }
        }

        private void AddInflow(int n, double mass, ReadOnlySpan<double> composition)
        {
            fixedInflowMass[n] += mass;
            for (int k = 0; k < fluidCount; k++)
                fixedInflow[n * fluidCount + k] += mass * composition[k];
        }

        /// <summary>
        /// <paramref name="start"/> plus the mass the links bring into node n over the step; with <paramref name="sums"/>,
        /// also its fluids. The masses are added in the order of the sums, so that a pure inflow stays exactly pure.
        /// </summary>
        private double LinkInflow(int n, double start, double[]? sums)
        {
            double mass = start;
            for (int l = 0; l < links.Length; l++)
            {
                int from;
                if (linkNode2[l] == n && linkMass[l] > 0.0)
                    from = linkNode1[l];
                else if (linkNode1[l] == n && linkMass[l] < 0.0)
                    from = linkNode2[l];
                else
                    continue;
                double carried = Math.Abs(linkMass[l]);
                mass += carried;
                if (sums != null)
                {
                    Span<double> upstream = nodes[from].CompositionSpan;
                    for (int k = 0; k < fluidCount; k++)
                        sums[k] += carried * upstream[k];
                }
            }
            return mass;
        }

        /// <summary>
        /// The composition of what flows through node n: its inflows, and what its storage gives back when the node loses
        /// mass, mixed by mass; unchanged without inflow.
        /// </summary>
        /// <returns>The largest change of a mass fraction.</returns>
        private double Mix(int n)
        {
            HydraulicNode node = nodes[n];
            Array.Copy(fixedInflow, n * fluidCount, scratch, 0, fluidCount);
            double inflow = LinkInflow(n, fixedInflowMass[n], scratch);
            double released = Math.Max(outflowMass[n] - inflow, 0.0);
            double total = inflow + released;
            if (!(total > 0.0))
                return 0.0;
            ReadOnlySpan<double> stored = released > 0.0 ? node.StorageCompositionSpan : ReadOnlySpan<double>.Empty;
            Span<double> composition = node.CompositionSpan;
            double change = 0.0;
            for (int k = 0; k < fluidCount; k++)
            {
                double value = (scratch[k] + (released > 0.0 ? released * stored[k] : 0.0)) / total;
                change = Math.Max(change, Math.Abs(value - composition[k]));
                composition[k] = value;
            }
            return change;
        }
    }
}
