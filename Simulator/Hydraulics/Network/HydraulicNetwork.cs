namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Conduit branches, nodes and lumped links advanced together with one shared time step (section 3.4 and
    /// 3.5 of the integration plan). Branches are explicit and independent; the nodes are the only implicit
    /// part: a node without links is solved in closed form, and nodes joined by links are solved together by
    /// <see cref="NodeClusterSolver"/>.
    /// </summary>
    public sealed class HydraulicNetwork
    {
        private readonly ConduitBranch[] branches;
        private readonly HydraulicNode[] nodes;
        private readonly HydraulicLink[] links;
        private readonly HydraulicNode[] simpleNodes;
        private readonly NodeClusterSolver[] clusters;

        /// <param name="branches">Conduit branches.</param>
        /// <param name="nodes">Nodes; every branch end must be attached to exactly one of them.</param>
        /// <param name="targetCourantNumber">Cr_target in (0, 1] used by <see cref="Advance"/>.</param>
        /// <param name="startTime">Time of the initial state [s].</param>
        public HydraulicNetwork(IEnumerable<ConduitBranch> branches, IEnumerable<HydraulicNode> nodes,
            double targetCourantNumber = HydraulicTimeStepping.DefaultTargetCourantNumber, double startTime = 0.0)
            : this(branches, nodes, Array.Empty<HydraulicLink>(), targetCourantNumber, startTime)
        {
        }

        /// <param name="branches">Conduit branches.</param>
        /// <param name="nodes">Nodes; every branch end must be attached to exactly one of them.</param>
        /// <param name="links">Lumped elements between nodes of the network.</param>
        /// <param name="targetCourantNumber">Cr_target in (0, 1] used by <see cref="Advance"/>.</param>
        /// <param name="startTime">Time of the initial state [s].</param>
        public HydraulicNetwork(IEnumerable<ConduitBranch> branches, IEnumerable<HydraulicNode> nodes, IEnumerable<HydraulicLink> links,
            double targetCourantNumber = HydraulicTimeStepping.DefaultTargetCourantNumber, double startTime = 0.0)
        {
            ArgumentNullException.ThrowIfNull(branches);
            ArgumentNullException.ThrowIfNull(nodes);
            ArgumentNullException.ThrowIfNull(links);
            this.branches = branches.ToArray();
            this.nodes = nodes.ToArray();
            this.links = links.ToArray();
            HydraulicTimeStepping.ValidateCourantNumber(targetCourantNumber);
            if (!double.IsFinite(startTime))
                throw new ArgumentOutOfRangeException(nameof(startTime), "The start time must be finite.");
            TargetCourantNumber = targetCourantNumber;
            ValidateTopology();
            (simpleNodes, clusters) = BuildClusters();
            Synchronize(startTime);
        }

        /// <summary>Conduit branches.</summary>
        public IReadOnlyList<ConduitBranch> Branches => branches;

        /// <summary>Nodes.</summary>
        public IReadOnlyList<HydraulicNode> Nodes => nodes;

        /// <summary>Lumped elements between nodes.</summary>
        public IReadOnlyList<HydraulicLink> Links => links;

        /// <summary>Groups of nodes joined by links, each solved by Newton.</summary>
        public IReadOnlyList<NodeClusterSolver> Clusters => clusters;

        /// <summary>Cr_target used by <see cref="Advance"/>.</summary>
        public double TargetCourantNumber { get; }

        /// <summary>Time of the current level [s].</summary>
        public double Time { get; private set; }

        /// <summary>Number of sub-steps taken by the last call to <see cref="Advance"/>.</summary>
        public int LastSubStepCount { get; private set; }

        /// <summary>
        /// Mass in the network [kg]: the inventories of the branches (half weights at their ends) plus the
        /// storage of the nodes (section 7 of the plan).
        /// </summary>
        public double Mass
        {
            get
            {
                double mass = 0.0;
                foreach (ConduitBranch branch in branches)
                    mass += branch.Mass;
                foreach (HydraulicNode node in nodes)
                    mass += node.StorageMass;
                return mass;
            }
        }

        /// <summary>
        /// Sets the derived quantities of the current state after the branches were initialised: the link
        /// mass rates from the node pressures, the storage volumes and external rates of the nodes, and the
        /// time. Cumulative masses restart from zero.
        /// </summary>
        /// <param name="time">Time of the state [s].</param>
        public void Synchronize(double time)
        {
            if (!double.IsFinite(time))
                throw new ArgumentOutOfRangeException(nameof(time), "The time must be finite.");
            Time = time;
            foreach (HydraulicNode node in nodes)
            {
                if (node.HoldsOwnPressure && !(node.Pressure > 0.0))
                    throw new InvalidOperationException($"Node '{node.Name}' has no branch end: set its pressure with InitializePressure before synchronising.");
            }
            foreach (HydraulicLink link in links)
                link.SynchronizeMassRate();
            foreach (HydraulicNode node in nodes)
                node.Synchronize(time);
        }

        /// <summary>Largest time step at <see cref="TargetCourantNumber"/> for the current state: Cr·min(Δs/max(|u| + c)) [s].</summary>
        public double MaximumStableTimeStep()
        {
            double step = double.PositiveInfinity;
            foreach (ConduitBranch branch in branches)
                step = Math.Min(step, branch.IntervalLength / branch.MaximumCharacteristicSpeed);
            return TargetCourantNumber * step;
        }

        /// <summary>One hydraulic step of <paramref name="timeStep"/> [s].</summary>
        /// <exception cref="InvalidOperationException">The step violates the CFL condition somewhere.</exception>
        public void Step(double timeStep)
        {
            if (!(timeStep > 0.0) || double.IsInfinity(timeStep))
                throw new ArgumentOutOfRangeException(nameof(timeStep), "The time step must be positive and finite.");
            double newTime = Time + timeStep;
            foreach (ConduitBranch branch in branches)
                branch.ComputeCharacteristics(timeStep);
            foreach (ConduitBranch branch in branches)
                branch.UpdateInterior(timeStep);
            foreach (HydraulicNode node in simpleNodes)
                node.Solve(newTime, timeStep);
            foreach (NodeClusterSolver cluster in clusters)
                cluster.Solve(newTime, timeStep);
            foreach (ConduitBranch branch in branches)
                branch.Commit(timeStep, newTime);
            foreach (HydraulicLink link in links)
                link.Commit(timeStep);
            foreach (HydraulicNode node in nodes)
                node.Commit(timeStep);
            Time = newTime;
        }

        /// <summary>
        /// Advances by <paramref name="duration"/> [s], for example one outer step of the simulator, in
        /// sub-steps that respect the CFL condition at <see cref="TargetCourantNumber"/>. The limit is
        /// re-evaluated before every sub-step, and the remaining time is split again when it tightens.
        /// </summary>
        /// <returns>The number of sub-steps.</returns>
        public int Advance(double duration)
        {
            if (!(duration >= 0.0) || double.IsInfinity(duration))
                throw new ArgumentOutOfRangeException(nameof(duration), "The duration must be non-negative and finite.");
            int count = 0;
            double remaining = duration;
            while (remaining > 0.0)
            {
                int pieces = HydraulicTimeStepping.SubStepCount(remaining, MaximumStableTimeStep());
                double step = pieces == 1 ? remaining : remaining / pieces;
                Step(step);
                count++;
                if (pieces == 1)
                    break;
                remaining -= step;
            }
            LastSubStepCount = count;
            return count;
        }

        private void ValidateTopology()
        {
            var attached = new Dictionary<(ConduitBranch, FlowPathEnd), string>();
            foreach (HydraulicNode node in nodes)
            {
                if (node.Ends.Count == 0 && (node.Links.Count == 0 || !node.HasOwnFluid))
                    throw new ArgumentException($"Node '{node.Name}' has no branch attached; a node that only links join needs its fluid (WithFluid).");
                foreach (var (branch, end) in node.Ends)
                {
                    if (!branches.Contains(branch))
                        throw new ArgumentException($"Node '{node.Name}' is attached to branch '{branch.Name}', which is not in the network.");
                    if (attached.TryGetValue((branch, end), out string? other))
                        throw new ArgumentException($"The {end} of branch '{branch.Name}' is attached to both '{other}' and '{node.Name}'.");
                    attached[(branch, end)] = node.Name;
                }
                foreach (HydraulicLink link in node.Links)
                {
                    if (!links.Contains(link))
                        throw new ArgumentException($"Node '{node.Name}' is attached to link '{link.Name}', which is not in the network.");
                }
            }
            foreach (ConduitBranch branch in branches)
            {
                foreach (FlowPathEnd end in new[] { FlowPathEnd.Inlet, FlowPathEnd.Outlet })
                {
                    if (!attached.ContainsKey((branch, end)))
                        throw new ArgumentException($"The {end} of branch '{branch.Name}' is not attached to any node.");
                }
            }
            foreach (HydraulicLink link in links)
            {
                if (!nodes.Contains(link.Node1) || !nodes.Contains(link.Node2))
                    throw new ArgumentException($"Link '{link.Name}' joins a node that is not in the network.");
            }
        }

        /// <summary>Nodes without links, and the connected groups of nodes joined by links.</summary>
        private (HydraulicNode[] SimpleNodes, NodeClusterSolver[] Clusters) BuildClusters()
        {
            var parent = Enumerable.Range(0, nodes.Length).ToArray();
            int Find(int i) => parent[i] == i ? i : parent[i] = Find(parent[i]);
            foreach (HydraulicLink link in links)
            {
                int a = Find(Array.IndexOf(nodes, link.Node1));
                int b = Find(Array.IndexOf(nodes, link.Node2));
                if (a != b)
                    parent[a] = b;
            }
            var simple = nodes.Where(node => node.Links.Count == 0).ToArray();
            var groups = Enumerable.Range(0, nodes.Length)
                .Where(i => nodes[i].Links.Count > 0)
                .GroupBy(Find)
                .Select(group =>
                {
                    HydraulicNode[] members = group.Select(i => nodes[i]).ToArray();
                    HydraulicLink[] memberLinks = links.Where(link => members.Contains(link.Node1)).ToArray();
                    return new NodeClusterSolver(members, memberLinks);
                })
                .ToArray();
            return (simple, groups);
        }
    }
}
