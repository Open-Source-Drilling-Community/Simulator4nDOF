using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Solves the pressures of nodes joined by lumped elements together, by Newton's method (eq. 97 of
    /// Cayeux, OMAE2026-176602, with +ṁ_b(p₁, p₂) in the equation of the second node, section 8 of the plan).
    /// </summary>
    /// <remarks>
    /// <para>
    /// For every node n whose pressure is not prescribed, mass conservation at the new level reads
    /// F_n = Σ_out w·(C⁺ − p_n·Y⁺) − Σ_in w·(C⁻ + p_n·Y⁻) + Σ_links ±ṁ_l + ṁ_ext − V·(ρ(p_n) − ρ_old)/Δt = 0,
    /// with w = ρ_end·A the end weights of the attached branches, +ṁ_l for links ending at n and −ṁ_l for
    /// links starting there. The Jacobian is exact for the links and the storage; the end densities are
    /// updated from the current iterate (a fixed point inside Newton), as in the single-node formula.
    /// </para>
    /// <para>
    /// The fluid properties of each link are frozen at the previous level for the step, so the element laws
    /// and their derivatives are consistent within the iteration. Nodes with a prescribed pressure take part
    /// as fixed values. A node whose pressure would fall below the vapour pressure is held there with a vapour
    /// cavity, as in <see cref="HydraulicNode"/>, and the others are solved again; a cavity that refills
    /// collapses. The clusters are small (a few nodes), so the linear systems are solved densely.
    /// </para>
    /// </remarks>
    public sealed class NodeClusterSolver
    {
        private const int MaximumIterations = 60;
        private const int MaximumCavitationPasses = 6;

        private readonly HydraulicNode[] nodes;
        private readonly HydraulicLink[] links;
        private readonly int[] unknownIndex;
        private readonly int[] linkNode1;
        private readonly int[] linkNode2;
        private readonly bool[] atVapour;
        private readonly double[] pressure;
        private readonly double[] oldDensity;
        private readonly double[] externalMassRate;
        private readonly double[][] endDensity;
        private readonly double[,] jacobian;
        private readonly double[] residual;
        private readonly double[] step;
        private readonly double[] inflow;
        private int unknownCount;

        /// <param name="nodes">Nodes of the cluster.</param>
        /// <param name="links">Links between them.</param>
        public NodeClusterSolver(IEnumerable<HydraulicNode> nodes, IEnumerable<HydraulicLink> links)
        {
            this.nodes = nodes.ToArray();
            this.links = links.ToArray();
            unknownIndex = new int[this.nodes.Length];
            atVapour = new bool[this.nodes.Length];
            linkNode1 = this.links.Select(link => Array.IndexOf(this.nodes, link.Node1)).ToArray();
            linkNode2 = this.links.Select(link => Array.IndexOf(this.nodes, link.Node2)).ToArray();
            if (linkNode1.Any(i => i < 0) || linkNode2.Any(i => i < 0))
                throw new ArgumentException("A link of the cluster joins a node outside it.");
            pressure = new double[this.nodes.Length];
            oldDensity = new double[this.nodes.Length];
            externalMassRate = new double[this.nodes.Length];
            endDensity = this.nodes.Select(node => new double[node.Ends.Count]).ToArray();
            int candidates = this.nodes.Count(node => !node.HasPrescribedPressure);
            jacobian = new double[candidates, candidates];
            residual = new double[candidates];
            step = new double[candidates];
            inflow = new double[this.nodes.Length];
        }

        /// <summary>Nodes of the cluster.</summary>
        public IReadOnlyList<HydraulicNode> Nodes => nodes;

        /// <summary>Links of the cluster.</summary>
        public IReadOnlyList<HydraulicLink> Links => links;

        /// <summary>Newton iterations taken by the last solve, all cavitation passes together.</summary>
        public int LastIterationCount { get; private set; }

        /// <summary>Solves the node pressures of the new level and sets the branch ends, link rates and external rates.</summary>
        /// <param name="time">Time of the new level [s].</param>
        /// <param name="timeStep">Δt [s].</param>
        public void Solve(double time, double timeStep)
        {
            for (int i = 0; i < nodes.Length; i++)
            {
                HydraulicNode node = nodes[i];
                oldDensity[i] = node.Density;
                pressure[i] = node.Pressure;
                externalMassRate[i] = 0.0;
                atVapour[i] = node.CavityVolume > 0.0;
                if (node.HasPrescribedPressure)
                {
                    double prescribed = node.BoundaryCondition!.Evaluate(time);
                    if (!(prescribed > 0.0) || double.IsInfinity(prescribed))
                        throw new InvalidOperationException($"Node '{node.Name}': the prescribed pressure {prescribed} Pa at t = {time} s is not a positive absolute pressure.");
                    pressure[i] = prescribed;
                    atVapour[i] = false;
                }
                else if (node.BoundaryCondition is { Kind: HydraulicBoundaryKind.MassRate })
                {
                    externalMassRate[i] = node.BoundaryCondition.Evaluate(time);
                    if (!double.IsFinite(externalMassRate[i]))
                        throw new InvalidOperationException($"Node '{node.Name}': the prescribed mass rate at t = {time} s is not finite.");
                }
                for (int k = 0; k < node.Ends.Count; k++)
                {
                    var (branch, end) = node.Ends[k];
                    endDensity[i][k] = branch.Density[end == FlowPathEnd.Outlet ? branch.IntervalCount : 0];
                }
            }
            foreach (HydraulicLink link in links)
                link.FreezeProperties();

            LastIterationCount = 0;
            for (int pass = 0; pass < MaximumCavitationPasses; pass++)
            {
                unknownCount = 0;
                for (int i = 0; i < nodes.Length; i++)
                {
                    unknownIndex[i] = nodes[i].HasPrescribedPressure || atVapour[i] ? -1 : unknownCount++;
                    if (atVapour[i])
                        pressure[i] = nodes[i].VapourPressure;
                }
                if (unknownCount > 0)
                    Iterate(time, timeStep);
                if (!UpdateCavities(timeStep))
                    break;
            }
            Finish(timeStep);
        }

        /// <summary>Marks the nodes that cavitate or whose cavity collapses; true when the set changed.</summary>
        private bool UpdateCavities(double timeStep)
        {
            bool changed = false;
            ComputeInflows();
            for (int i = 0; i < nodes.Length; i++)
            {
                HydraulicNode node = nodes[i];
                if (node.HasPrescribedPressure)
                    continue;
                if (atVapour[i])
                {
                    if (!(node.CavityCandidate(inflow[i], externalMassRate[i], oldDensity[i], timeStep).Volume > 0.0))
                    {
                        atVapour[i] = false;   // refilled: the cavity collapses
                        changed = true;
                    }
                }
                else if (pressure[i] < node.VapourPressure)
                {
                    atVapour[i] = true;
                    changed = true;
                }
            }
            return changed;
        }

        private void Iterate(double time, double timeStep)
        {
            for (int iteration = 1; iteration <= MaximumIterations; iteration++)
            {
                Assemble(timeStep);
                for (int r = 0; r < unknownCount; r++)
                    step[r] = -residual[r];
                SolveDense(jacobian, step, unknownCount);

                // Keep the pressures positive: never let a node lose more than half its pressure in one step.
                double scale = 1.0;
                for (int i = 0; i < nodes.Length; i++)
                {
                    int r = unknownIndex[i];
                    if (r >= 0 && step[r] < -0.5 * pressure[i])
                        scale = Math.Min(scale, -0.5 * pressure[i] / step[r]);
                }
                bool converged = iteration > 1;
                for (int i = 0; i < nodes.Length; i++)
                {
                    int r = unknownIndex[i];
                    if (r < 0)
                        continue;
                    double change = scale * step[r];
                    if (!double.IsFinite(change))
                        throw new InvalidOperationException($"Node '{nodes[i].Name}': the cluster solve diverged at t = {time} s.");
                    pressure[i] += change;
                    if (Math.Abs(change) > 1e-13 * Math.Abs(pressure[i]) + 1e-9)
                        converged = false;
                }
                // Densities at the branch ends follow the new iterate
                for (int i = 0; i < nodes.Length; i++)
                {
                    HydraulicNode node = nodes[i];
                    for (int k = 0; k < node.Ends.Count; k++)
                        endDensity[i][k] = node.Ends[k].Branch.EndDensity(node.Ends[k].End, pressure[i]);
                }
                LastIterationCount++;
                if (converged && scale == 1.0)
                    return;
                // A node far below the vapour pressure cavitates: stop and let the outer pass fix it there
                for (int i = 0; i < nodes.Length; i++)
                {
                    if (unknownIndex[i] >= 0 && pressure[i] < 0.5 * nodes[i].VapourPressure && scale < 1.0)
                        return;
                }
            }
            throw new InvalidOperationException(
                $"The pressures of nodes {string.Join(", ", nodes.Select(node => $"'{node.Name}'"))} did not converge in {MaximumIterations} Newton iterations at t = {time} s.");
        }

        /// <summary>Residuals F and Jacobian ∂F/∂p of the unknown nodes at the current iterate.</summary>
        private void Assemble(double timeStep)
        {
            for (int r = 0; r < unknownCount; r++)
            {
                residual[r] = 0.0;
                for (int c = 0; c < unknownCount; c++)
                    jacobian[r, c] = 0.0;
            }
            for (int i = 0; i < nodes.Length; i++)
            {
                int r = unknownIndex[i];
                if (r < 0)
                    continue;
                HydraulicNode node = nodes[i];
                double f = externalMassRate[i];
                double diagonal = 0.0;
                for (int k = 0; k < node.Ends.Count; k++)
                {
                    var (branch, end) = node.Ends[k];
                    (double constant, double admittance) = branch.EndCharacteristic(end);
                    double weight = endDensity[i][k] * branch.Area;
                    f += end == FlowPathEnd.Outlet
                        ? weight * (constant - pressure[i] * admittance)
                        : -weight * (constant + pressure[i] * admittance);
                    diagonal -= weight * admittance;
                }
                (double storageRate, double storageDerivative) = node.Storage(pressure[i], oldDensity[i], timeStep);
                residual[r] = f - storageRate;
                jacobian[r, r] = diagonal - storageDerivative;
            }
            for (int l = 0; l < links.Length; l++)
            {
                int a = linkNode1[l], b = linkNode2[l];
                LumpedElementFlow flow = links[l].Evaluate(pressure[a], pressure[b]);
                int ra = unknownIndex[a], rb = unknownIndex[b];
                if (ra >= 0)
                {
                    residual[ra] -= flow.MassRate;
                    jacobian[ra, ra] -= flow.MassRateDerivativePressure1;
                    if (rb >= 0)
                        jacobian[ra, rb] -= flow.MassRateDerivativePressure2;
                }
                if (rb >= 0)
                {
                    residual[rb] += flow.MassRate;
                    jacobian[rb, rb] += flow.MassRateDerivativePressure2;
                    if (ra >= 0)
                        jacobian[rb, ra] += flow.MassRateDerivativePressure1;
                }
            }
        }

        /// <summary>Mass rates into every node from its branch ends and links at the current pressures.</summary>
        private void ComputeInflows()
        {
            for (int i = 0; i < nodes.Length; i++)
                inflow[i] = nodes[i].BranchInflowAt(pressure[i]);
            for (int l = 0; l < links.Length; l++)
            {
                double massRate = links[l].Evaluate(pressure[linkNode1[l]], pressure[linkNode2[l]]).MassRate;
                inflow[linkNode1[l]] -= massRate;
                inflow[linkNode2[l]] += massRate;
            }
        }

        /// <summary>Sets the branch ends, the link rates, the cavities and the external rates of the new level.</summary>
        private void Finish(double timeStep)
        {
            Array.Clear(inflow);
            for (int i = 0; i < nodes.Length; i++)
            {
                if (nodes[i].HoldsOwnPressure)
                    nodes[i].SetNextPressure(pressure[i]);
                foreach (var (branch, end) in nodes[i].Ends)
                {
                    double velocity = branch.SetEndPressure(end, pressure[i]);
                    double massRate = branch.EndDensity(end, pressure[i]) * branch.Area * velocity;
                    inflow[i] += end == FlowPathEnd.Outlet ? massRate : -massRate;
                }
            }
            for (int l = 0; l < links.Length; l++)
            {
                double massRate = links[l].Evaluate(pressure[linkNode1[l]], pressure[linkNode2[l]]).MassRate;
                links[l].NextMassRate = massRate;
                inflow[linkNode1[l]] -= massRate;
                inflow[linkNode2[l]] += massRate;
            }
            for (int i = 0; i < nodes.Length; i++)
            {
                HydraulicNode node = nodes[i];
                if (atVapour[i])
                {
                    (double volume, double rate) = node.CavityCandidate(inflow[i], externalMassRate[i], oldDensity[i], timeStep);
                    node.SetNextCavity(Math.Max(volume, 0.0), volume > 0.0 ? rate : 0.0);
                }
                else
                {
                    node.SetNextCavity(0.0, 0.0);
                    if (!(pressure[i] > 0.0))
                        throw new InvalidOperationException($"Node '{node.Name}': the pressure {pressure[i]} Pa is not a positive absolute pressure.");
                }
                double storageRate = node.Storage(pressure[i], oldDensity[i], timeStep).Rate;
                node.SetNextExternalMassRate(node.HasPrescribedPressure ? storageRate - inflow[i] : externalMassRate[i]);
            }
        }

        /// <summary>Solves A·x = b in place (b becomes x) by Gaussian elimination with partial pivoting.</summary>
        private static void SolveDense(double[,] a, double[] b, int n)
        {
            for (int column = 0; column < n; column++)
            {
                int pivot = column;
                for (int row = column + 1; row < n; row++)
                {
                    if (Math.Abs(a[row, column]) > Math.Abs(a[pivot, column]))
                        pivot = row;
                }
                if (a[pivot, column] == 0.0)
                    throw new InvalidOperationException("The Jacobian of a node cluster is singular.");
                if (pivot != column)
                {
                    for (int k = column; k < n; k++)
                        (a[column, k], a[pivot, k]) = (a[pivot, k], a[column, k]);
                    (b[column], b[pivot]) = (b[pivot], b[column]);
                }
                for (int row = column + 1; row < n; row++)
                {
                    double factor = a[row, column] / a[column, column];
                    if (factor == 0.0)
                        continue;
                    for (int k = column; k < n; k++)
                        a[row, k] -= factor * a[column, k];
                    b[row] -= factor * b[column];
                }
            }
            for (int row = n - 1; row >= 0; row--)
            {
                double sum = b[row];
                for (int k = row + 1; k < n; k++)
                    sum -= a[row, k] * b[k];
                b[row] = sum / a[row, row];
            }
        }
    }
}
