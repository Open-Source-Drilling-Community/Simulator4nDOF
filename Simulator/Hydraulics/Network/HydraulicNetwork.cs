namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Conduit branches and the nodes that join them, advanced with one shared, explicit hydraulic time step
    /// (sections 3.4 and 3.5 of the integration plan). Stage 1 uses it for a single conduit with a boundary
    /// node at each end; lumped elements and node clusters come with stage 2.
    /// </summary>
    /// <remarks>
    /// One step: every branch computes its characteristic constants and its interior points from the
    /// previous level, every node solves its pressure and sets the branch ends, and every branch commits the
    /// new level and evaluates its properties there. Set the branch states before stepping.
    /// </remarks>
    public sealed class HydraulicNetwork
    {
        private readonly ConduitBranch[] branches;
        private readonly HydraulicNode[] nodes;

        /// <param name="branches">Conduit branches.</param>
        /// <param name="nodes">Nodes; every branch end must be attached to exactly one of them.</param>
        /// <param name="targetCourantNumber">Cr_target in (0, 1] used by <see cref="Advance"/>.</param>
        /// <param name="startTime">Time of the initial state [s].</param>
        public HydraulicNetwork(IEnumerable<ConduitBranch> branches, IEnumerable<HydraulicNode> nodes,
            double targetCourantNumber = HydraulicTimeStepping.DefaultTargetCourantNumber, double startTime = 0.0)
        {
            ArgumentNullException.ThrowIfNull(branches);
            ArgumentNullException.ThrowIfNull(nodes);
            this.branches = branches.ToArray();
            this.nodes = nodes.ToArray();
            HydraulicTimeStepping.ValidateCourantNumber(targetCourantNumber);
            if (!double.IsFinite(startTime))
                throw new ArgumentOutOfRangeException(nameof(startTime), "The start time must be finite.");
            TargetCourantNumber = targetCourantNumber;
            Time = startTime;
            ValidateTopology();
        }

        /// <summary>Conduit branches.</summary>
        public IReadOnlyList<ConduitBranch> Branches => branches;

        /// <summary>Nodes.</summary>
        public IReadOnlyList<HydraulicNode> Nodes => nodes;

        /// <summary>Cr_target used by <see cref="Advance"/>.</summary>
        public double TargetCourantNumber { get; }

        /// <summary>Time of the current level [s].</summary>
        public double Time { get; private set; }

        /// <summary>Number of sub-steps taken by the last call to <see cref="Advance"/>.</summary>
        public int LastSubStepCount { get; private set; }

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
                branch.UpdateInterior();
            foreach (HydraulicNode node in nodes)
                node.Solve(newTime);
            foreach (ConduitBranch branch in branches)
                branch.Commit(timeStep, newTime);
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
                if (node.Ends.Count == 0)
                    throw new ArgumentException($"Node '{node.Name}' has no branch attached.");
                foreach (var (branch, end) in node.Ends)
                {
                    if (!branches.Contains(branch))
                        throw new ArgumentException($"Node '{node.Name}' is attached to branch '{branch.Name}', which is not in the network.");
                    if (attached.TryGetValue((branch, end), out string? other))
                        throw new ArgumentException($"The {end} of branch '{branch.Name}' is attached to both '{other}' and '{node.Name}'.");
                    attached[(branch, end)] = node.Name;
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
        }
    }
}
