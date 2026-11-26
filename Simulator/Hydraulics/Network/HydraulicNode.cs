using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Junction or boundary node where branch ends meet (section 3.4 of the integration plan). A node with
    /// one branch end is a boundary; a node without a boundary condition, or with a closed end, has no
    /// external mass rate.
    /// </summary>
    /// <remarks>
    /// <para>
    /// With a mass-rate condition, or none, the node pressure follows from mass conservation without
    /// storage (eq. 87–91 with the sign fix of section 8 of the plan):
    /// p_n = (Σ_out w_b·C⁺_b − Σ_in w_b·C⁻_b + ṁ_ext) / Σ_all w_b·Y_b, with w_b = ρ_b·A_b. "out" are the
    /// branches whose outlet (s = L) is at the node, "in" those whose inlet (s = 0) is. ρ_b is the density
    /// at the branch end at the new node pressure, found by a short fixed-point iteration, so that the mass
    /// rates ρ·A·u at the ends balance ṁ_ext. With one branch this reduces to the boundary conditions of
    /// stage 1: p₀ = Z_B·(u₀ − C⁻₀) at an inlet and p_N = Z_A·(C⁺_N − u_N) at an outlet.
    /// </para>
    /// <para>
    /// With a pressure condition the node pressure is prescribed and each branch end takes its velocity from
    /// its own characteristic.
    /// </para>
    /// </remarks>
    public sealed class HydraulicNode
    {
        private const int MaximumDensityIterations = 8;
        private const double DensityIterationTolerance = 1e-14;

        private readonly List<(ConduitBranch Branch, FlowPathEnd End)> ends = new();

        /// <param name="name">Name used in messages and outputs.</param>
        /// <param name="boundaryCondition">Prescribed mass rate or pressure; null for a junction without external flow.</param>
        public HydraulicNode(string name, IHydraulicBoundaryCondition? boundaryCondition = null)
        {
            Name = name ?? throw new ArgumentNullException(nameof(name));
            BoundaryCondition = boundaryCondition;
        }

        /// <summary>Name of the node.</summary>
        public string Name { get; }

        /// <summary>Prescribed mass rate or pressure; null for a junction without external flow.</summary>
        public IHydraulicBoundaryCondition? BoundaryCondition { get; }

        /// <summary>Branch ends attached to the node.</summary>
        public IReadOnlyList<(ConduitBranch Branch, FlowPathEnd End)> Ends => ends;

        /// <summary>Attaches a branch end to the node.</summary>
        /// <returns>This node, for chaining.</returns>
        public HydraulicNode Connect(ConduitBranch branch, FlowPathEnd end)
        {
            ArgumentNullException.ThrowIfNull(branch);
            foreach (var (attached, attachedEnd) in ends)
            {
                if (ReferenceEquals(attached, branch) && attachedEnd == end)
                    throw new ArgumentException($"The {end} of branch '{branch.Name}' is already attached to node '{Name}'.");
            }
            ends.Add((branch, end));
            return this;
        }

        /// <summary>Absolute pressure at the node [Pa], at the current level.</summary>
        public double Pressure => ends.Count > 0 ? ends[0].Branch.EndPressure(ends[0].End) : double.NaN;

        /// <summary>
        /// External mass rate into the node [kg/s], at the current level: the prescribed rate of a mass-rate
        /// node, or the rate that a pressure node exchanges with the outside.
        /// </summary>
        public double ExternalMassRate
        {
            get
            {
                double balance = 0.0;
                foreach (var (branch, end) in ends)
                    balance += end == FlowPathEnd.Inlet ? branch.InletMassRate : -branch.OutletMassRate;
                return balance;
            }
        }

        /// <summary>Solves the node pressure at the new level and sets the attached branch ends.</summary>
        /// <param name="time">Time of the new level [s].</param>
        internal void Solve(double time)
        {
            if (BoundaryCondition is { Kind: HydraulicBoundaryKind.Pressure })
            {
                double prescribed = BoundaryCondition.Evaluate(time);
                if (!(prescribed > 0.0) || double.IsInfinity(prescribed))
                    throw new InvalidOperationException($"Node '{Name}': the prescribed pressure {prescribed} Pa at t = {time} s is not a positive absolute pressure.");
                foreach (var (branch, end) in ends)
                    branch.SetEndPressure(end, prescribed);
                return;
            }

            double externalMassRate = BoundaryCondition?.Evaluate(time) ?? 0.0;
            if (!double.IsFinite(externalMassRate))
                throw new InvalidOperationException($"Node '{Name}': the prescribed mass rate at t = {time} s is not finite.");

            // Start from the end densities of the previous level
            Span<double> endDensity = ends.Count <= 16 ? stackalloc double[ends.Count] : new double[ends.Count];
            for (int k = 0; k < ends.Count; k++)
                endDensity[k] = ends[k].Branch.Density[ends[k].End == FlowPathEnd.Outlet ? ends[k].Branch.IntervalCount : 0];

            double nodePressure = double.NaN;
            for (int iteration = 0; iteration < MaximumDensityIterations; iteration++)
            {
                double numerator = externalMassRate;
                double denominator = 0.0;
                for (int k = 0; k < ends.Count; k++)
                {
                    var (branch, end) = ends[k];
                    (double constant, double admittance) = branch.EndCharacteristic(end);
                    double weight = endDensity[k] * branch.Area;
                    numerator += end == FlowPathEnd.Outlet ? weight * constant : -weight * constant;
                    denominator += weight * admittance;
                }
                double previous = nodePressure;
                nodePressure = numerator / denominator;
                if (!(nodePressure > 0.0) || double.IsInfinity(nodePressure))
                    throw new InvalidOperationException($"Node '{Name}': the pressure {nodePressure} Pa at t = {time} s is not a positive absolute pressure.");
                if (Math.Abs(nodePressure - previous) <= DensityIterationTolerance * nodePressure)
                    break;
                for (int k = 0; k < ends.Count; k++)
                    endDensity[k] = ends[k].Branch.EndDensity(ends[k].End, nodePressure);
            }
            foreach (var (branch, end) in ends)
                branch.SetEndPressure(end, nodePressure);
        }
    }
}
