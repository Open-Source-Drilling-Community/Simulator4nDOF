using GelState = OSDC.DotnetLibraries.Drilling.Rheology.GelState;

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
        // The parts of the network, copied from the constructor's arguments
        private readonly ConduitBranch[] branches;
        private readonly HydraulicNode[] nodes;
        private readonly HydraulicLink[] links;
        // The nodes sorted by how their pressure is solved: alone with the closed-form node formula (no link
        // attached), or together with the other nodes of their cluster by Newton (joined by links)
        private readonly HydraulicNode[] simpleNodes;
        private readonly NodeClusterSolver[] clusters;
        // Stage 11: carries the composition after each step; null with a single fluid
        private readonly CompositionTransport? transport;
        // Stage 12: carries the transient temperature around each step; null with a prescribed temperature
        private readonly ThermalTransport? thermal;
        // True when the drilling fluid gels at rest (HydraulicSubModels.Gel)
        private readonly bool gelling;

        /// <summary>A network of conduit branches and nodes, without lumped elements.</summary>
        /// <param name="branches">Conduit branches.</param>
        /// <param name="nodes">Nodes; every branch end must be attached to exactly one of them.</param>
        /// <param name="targetCourantNumber">Cr_target in (0, 1] used by <see cref="Advance"/>.</param>
        /// <param name="startTime">Time of the initial state [s].</param>
        public HydraulicNetwork(IEnumerable<ConduitBranch> branches, IEnumerable<HydraulicNode> nodes,
            double targetCourantNumber = HydraulicTimeStepping.DefaultTargetCourantNumber, double startTime = 0.0)
            : this(branches, nodes, Array.Empty<HydraulicLink>(), targetCourantNumber, startTime)
        {
            // No links: every node is solved alone, in closed form
        }

        /// <summary>A network of conduit branches, nodes and lumped elements between nodes.</summary>
        /// <param name="branches">Conduit branches.</param>
        /// <param name="nodes">Nodes; every branch end must be attached to exactly one of them.</param>
        /// <param name="links">Lumped elements between nodes of the network.</param>
        /// <param name="targetCourantNumber">Cr_target in (0, 1] used by <see cref="Advance"/>.</param>
        /// <param name="startTime">Time of the initial state [s].</param>
        public HydraulicNetwork(IEnumerable<ConduitBranch> branches, IEnumerable<HydraulicNode> nodes, IEnumerable<HydraulicLink> links,
            double targetCourantNumber = HydraulicTimeStepping.DefaultTargetCourantNumber, double startTime = 0.0)
            : this(branches, nodes, links, targetCourantNumber, startTime, synchronize: true)
        {
            // A new network: the derived quantities of the initial state are set
        }

        /// <summary>
        /// The network of a stage 6 event, after the branches of a moving geometry were replaced: the nodes and
        /// links keep their state (rates, counters, cavities, storage), only the topology is checked and the
        /// clusters rebuilt.
        /// </summary>
        internal static HydraulicNetwork Rebuild(IEnumerable<ConduitBranch> branches, IEnumerable<HydraulicNode> nodes, IEnumerable<HydraulicLink> links,
            double targetCourantNumber, double time) =>
            new(branches, nodes, links, targetCourantNumber, time, synchronize: false);

        private HydraulicNetwork(IEnumerable<ConduitBranch> branches, IEnumerable<HydraulicNode> nodes, IEnumerable<HydraulicLink> links,
            double targetCourantNumber, double startTime, bool synchronize)
        {
            // Every collection must be given (an empty list of links is allowed)
            ArgumentNullException.ThrowIfNull(branches);
            ArgumentNullException.ThrowIfNull(nodes);
            ArgumentNullException.ThrowIfNull(links);
            // Copy into arrays, so that later changes to the caller's collections do not alter the network
            this.branches = branches.ToArray();
            this.nodes = nodes.ToArray();
            this.links = links.ToArray();
            // Cr_target must lie in (0, 1], the stability range of the explicit branches
            HydraulicTimeStepping.ValidateCourantNumber(targetCourantNumber);
            if (!double.IsFinite(startTime))
                throw new ArgumentOutOfRangeException(nameof(startTime), "The start time must be finite.");
            TargetCourantNumber = targetCourantNumber;
            // Check that the parts form a consistent network: every branch end on exactly one node, every node
            // and link known to the network
            ValidateTopology();
            // Sort the nodes into those solved alone and the clusters that links join (union-find)
            (simpleNodes, clusters) = BuildClusters();
            // Stage 11: several fluids, so the branches carry a composition that the network moves from step to step
            ConduitBranch? carrier = this.branches.FirstOrDefault(branch => branch.CarriesComposition);
            if (carrier != null)
            {
                if (this.branches.Any(branch => !branch.CarriesComposition || !ReferenceEquals(branch.Fluids, carrier.Fluids)))
                    throw new ArgumentException("Every branch of a network must carry the same fluids.");
                transport = new CompositionTransport(carrier.Fluids!, this.branches, this.nodes, this.links);
            }
            // Stage 12: a transient temperature, which every branch must carry with the same settings
            ConduitBranch? heated = this.branches.FirstOrDefault(branch => branch.HasTransientTemperature);
            if (heated != null)
            {
                if (this.branches.Any(branch => !ReferenceEquals(branch.HeatTransfer, heated.HeatTransfer)))
                    throw new ArgumentException("Every branch of a network must carry the same transient temperature (HydraulicSubModels.HeatTransfer).");
                thermal = new ThermalTransport(heated.HeatTransfer!, heated.FluidPvt, heated.Fluids, this.branches, this.nodes, this.links);
            }
            // Gelling, which every branch must have with the same settings
            gelling = this.branches.Any(branch => branch.CarriesGel);
            if (gelling && this.branches.Any(branch => !branch.CarriesGel))
                throw new ArgumentException("Every branch of a network must carry the same gel (HydraulicSubModels.Gel).");
            // Derived quantities of the initial state: link rates, node storage and external rates, time
            if (synchronize)
            {
                Synchronize(startTime);
            }
            else
            {
                Time = startTime;
                // The nodes keep their composition and temperature; new ones start from their first branch end
                transport?.Adopt();
                thermal?.Adopt();
            }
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
                // Liquid in the conduits: Σ ρ·A·Δs over each branch, less the liquid its cavities displace
                double mass = 0.0;
                foreach (ConduitBranch branch in branches)
                    mass += branch.Mass;
                // Liquid in the storage volumes of the nodes, which include half the volume of each attached
                // lumped element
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
            // A node that only links join has no branch end to take its pressure from, so it must have been
            // given one with InitializePressure (the negated test also rejects NaN)
            foreach (HydraulicNode node in nodes)
            {
                if (node.HoldsOwnPressure && !(node.Pressure > 0.0))
                    throw new InvalidOperationException($"Node '{node.Name}' has no branch end: set its pressure with InitializePressure before synchronising.");
            }
            // Links first: their element laws at the current node pressures give the mass rates, which the
            // nodes need to balance their flows
            foreach (HydraulicLink link in links)
                link.SynchronizeMassRate();
            // Then the nodes: storage volume (their own plus half of each attached element), external rate of
            // the current level (prescribed, or the one that balances the network flows), counters and cavities
            // reset
            foreach (HydraulicNode node in nodes)
                node.Synchronize(time);
            // Stage 11: the batches take the masses of the state, the nodes the composition of their first branch end
            transport?.Initialize();
            // Stage 12: the nodes start from the temperature of their first branch end, the heat balance from zero
            thermal?.Initialize();
        }

        /// <summary>True when the network carries a transient temperature (stage 12).</summary>
        public bool HasTransientTemperature => thermal != null;

        /// <summary>The heat balance since the state was set (stage 12); null with a prescribed temperature.</summary>
        public NetworkHeatBalance? HeatBalance => thermal?.Balance;

        /// <summary>Number of fluids the network carries (stage 11); 1 with a single fluid.</summary>
        public int FluidCount => transport?.FluidCount ?? 1;

        /// <summary>
        /// Mass of fluid <paramref name="fluid"/> in the network [kg] (stage 11): in the batches of the branches and the storage
        /// of the nodes. With a single fluid, <see cref="Mass"/>.
        /// </summary>
        public double FluidMass(int fluid)
        {
            if (transport == null)
                return fluid == 0 ? Mass : 0.0;
            Span<double> masses = stackalloc double[transport.FluidCount];
            transport.FluidMasses(masses);
            return masses[fluid];
        }

        /// <summary>Largest time step at <see cref="TargetCourantNumber"/> for the current state: Cr·min(Δs/max(|u| + c)) [s].</summary>
        public double MaximumStableTimeStep()
        {
            // The tightest branch sets the limit: the time a characteristic needs to cross one interval
            double step = double.PositiveInfinity;
            foreach (ConduitBranch branch in branches)
                step = Math.Min(step, branch.CourantLimitedTimeStep());
            // Scaled by Cr_target ≤ 1, so that the feet of the characteristics stay within the intervals next
            // to the points they reach
            return TargetCourantNumber * step;
        }

        /// <summary>One hydraulic step of <paramref name="timeStep"/> [s].</summary>
        /// <exception cref="InvalidOperationException">The step violates the CFL condition somewhere.</exception>
        public void Step(double timeStep)
        {
            if (!(timeStep > 0.0) || double.IsInfinity(timeStep))
                throw new ArgumentOutOfRangeException(nameof(timeStep), "The time step must be positive and finite.");
            double newTime = Time + timeStep;
            transport?.BeginStep();
            // Stage 12: the temperature of the new level first, so that the nodes solve with the densities at that
            // temperature and the characteristics carry DT/Dt
            thermal?.BeginStep(timeStep, Time);
            // 0. Interval sources of a moving geometry (stage 6), from the volumes of the two levels
            foreach (ConduitBranch branch in branches)
                branch.PrepareStep(timeStep);
            // 1. Explicit part, branch by branch: the characteristic constants C⁺ and C⁻ of the new level, from
            //    the current level interpolated at the feet (a foot outside its interval breaks the CFL condition
            //    and throws)
            foreach (ConduitBranch branch in branches)
                branch.ComputeCharacteristics(timeStep);
            // 2. Interior points of every branch: intersection of the two characteristics, with the discrete
            //    vapour cavity model where the pressure would fall below the vapour pressure
            foreach (ConduitBranch branch in branches)
                branch.UpdateInterior(timeStep);
            // 3. Implicit part, the node pressures of the new level: the closed-form node formula for the nodes
            //    without links...
            foreach (HydraulicNode node in simpleNodes)
                node.Solve(newTime, timeStep);
            // ...and Newton on each cluster of nodes joined by links
            foreach (NodeClusterSolver cluster in clusters)
                cluster.Solve(newTime, timeStep);
            // The gel of a mud at rest or in flow over the step, before the friction of the new level needs it
            if (gelling)
                AdvanceGel(timeStep);
            // 4. Only once every node is solved, since the node solves read the current level, the new level
            //    becomes current: the branches evaluate their properties and sources at the new time...
            foreach (ConduitBranch branch in branches)
                branch.Commit(timeStep, newTime);
            // ...the links add the mass they carried over the step and take their new rate...
            foreach (HydraulicLink link in links)
                link.Commit(timeStep);
            // ...and the nodes their external mass, their cavity and, for link-only nodes, their pressure
            foreach (HydraulicNode node in nodes)
                node.Commit(timeStep);
            // 5. Stage 11: the composition moves with the masses the step carried
            transport?.EndStep();
            // 6. Stage 12: Dp/Dt for the next step, the heat of the lumped elements and the mixing of the nodes
            thermal?.EndStep(timeStep);
            Time = newTime;
        }

        /// <summary>
        /// Moves and ages the gel of the branches. Mud that enters a branch carries the mean gel of what flows into its node; what
        /// comes from a link or from outside has none.
        /// </summary>
        private void AdvanceGel(double timeStep)
        {
            foreach (HydraulicNode node in nodes)
            {
                double total = Math.Max(node.ExternalMassRate, 0.0), fast = 0.0, slow = 0.0;
                foreach (HydraulicLink link in node.Links)
                    total += Math.Max(ReferenceEquals(link.Node2, node) ? link.MassRate : -link.MassRate, 0.0);
                foreach (var (branch, end) in node.Ends)
                {
                    double inflow = end == FlowPathEnd.Outlet ? branch.OutletMassRate : -branch.InletMassRate;
                    if (!(inflow > 0.0))
                        continue;
                    GelState state = branch.GelStateOf(end == FlowPathEnd.Outlet ? branch.IntervalCount - 1 : 0);
                    total += inflow;
                    fast += inflow * state.Fast;
                    slow += inflow * state.Slow;
                }
                GelState mixed = total > 0.0 ? new GelState(fast / total, slow / total) : default;
                foreach (var (branch, end) in node.Ends)
                    branch.SetInflowGel(end, mixed);
            }
            foreach (ConduitBranch branch in branches)
                branch.AdvanceGel(timeStep);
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
                // Fewest equal pieces of the remaining time that respect the CFL limit of the current state
                int pieces = HydraulicTimeStepping.SubStepCount(remaining, MaximumStableTimeStep());
                // One piece: take exactly the remaining time, so that no round-off remainder is left over
                double step = pieces == 1 ? remaining : remaining / pieces;
                Step(step);
                count++;
                if (pieces == 1)
                    break;
                // Several pieces: take only the first, since the speeds |u| + c change with the state; the limit
                // is evaluated again for the rest
                remaining -= step;
            }
            LastSubStepCount = count;
            return count;
        }

        /// <summary>Checks that the branches, nodes and links form a consistent network.</summary>
        private void ValidateTopology()
        {
            // Which node each branch end is attached to, to detect an end claimed by two nodes
            var attached = new Dictionary<(ConduitBranch, FlowPathEnd), string>();
            foreach (HydraulicNode node in nodes)
            {
                // A node without branch ends must be joined by links and hold its own fluid (WithFluid), since it
                // has no branch to take its density from
                if (node.Ends.Count == 0 && (node.Links.Count == 0 || !node.HasOwnFluid))
                    throw new ArgumentException($"Node '{node.Name}' has no branch attached; a node that only links join needs its fluid (WithFluid).");
                // Every end of the node must belong to a branch of the network and be attached to no other node
                foreach (var (branch, end) in node.Ends)
                {
                    if (!branches.Contains(branch))
                        throw new ArgumentException($"Node '{node.Name}' is attached to branch '{branch.Name}', which is not in the network.");
                    if (attached.TryGetValue((branch, end), out string? other))
                        throw new ArgumentException($"The {end} of branch '{branch.Name}' is attached to both '{other}' and '{node.Name}'.");
                    attached[(branch, end)] = node.Name;
                }
                // Every link that joins the node must be part of the network
                foreach (HydraulicLink link in node.Links)
                {
                    if (!links.Contains(link))
                        throw new ArgumentException($"Node '{node.Name}' is attached to link '{link.Name}', which is not in the network.");
                }
            }
            // Both ends of every branch need a node, which sets their pressure
            foreach (ConduitBranch branch in branches)
            {
                foreach (FlowPathEnd end in new[] { FlowPathEnd.Inlet, FlowPathEnd.Outlet })
                {
                    if (!attached.ContainsKey((branch, end)))
                        throw new ArgumentException($"The {end} of branch '{branch.Name}' is not attached to any node.");
                }
            }
            // Both nodes of every link must be in the network
            foreach (HydraulicLink link in links)
            {
                if (!nodes.Contains(link.Node1) || !nodes.Contains(link.Node2))
                    throw new ArgumentException($"Link '{link.Name}' joins a node that is not in the network.");
            }
        }

        /// <summary>Nodes without links, and the connected groups of nodes joined by links.</summary>
        private (HydraulicNode[] SimpleNodes, NodeClusterSolver[] Clusters) BuildClusters()
        {
            // Union-find over the node indices: every node starts as its own group
            var parent = Enumerable.Range(0, nodes.Length).ToArray();
            // Root of a node's group, with path compression (each visited node is re-attached to the root)
            int Find(int i) => parent[i] == i ? i : parent[i] = Find(parent[i]);
            // Every link merges the groups of its two nodes
            foreach (HydraulicLink link in links)
            {
                int a = Find(Array.IndexOf(nodes, link.Node1));
                int b = Find(Array.IndexOf(nodes, link.Node2));
                if (a != b)
                    parent[a] = b;
            }
            // Nodes without links are solved alone, with the closed-form node formula
            var simple = nodes.Where(node => node.Links.Count == 0).ToArray();
            // Nodes with links, grouped by the root of their group: one Newton solver per group, with the links
            // that start in it (their other node is in the same group, since the link merged the two)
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
