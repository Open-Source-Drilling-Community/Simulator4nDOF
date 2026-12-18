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
    /// <para>
    /// Newton stops when a full step changes every pressure by less than 10⁻¹³ of it plus 10⁻⁹ Pa, or when every
    /// residual is down to the round-off of the terms it sums. Without the second test, round-off can keep a
    /// cluster near atmospheric pressure stepping forever.
    /// </para>
    /// <para>
    /// A step that makes the residuals larger (in the Euclidean norm of the mass balances) is halved until they
    /// decrease: a backtracking line search. Smooth element laws never need it, so their iterates are those of the
    /// plain Newton method; a law whose conductance changes by orders of magnitude over a small pressure
    /// difference, such as a check valve that closes (stage 6), would otherwise make the iterates bounce between
    /// its two branches.
    /// </para>
    /// <para>
    /// A step that turns back the last full step without being much shorter is halved too. Newton's method bounces
    /// between two iterates around the root of a law like the regularised square root of an orifice near zero flow,
    /// while the residuals only decrease slowly, so the line search does not see it; half the step lands near the
    /// midpoint of the two iterates, close to the root.
    /// </para>
    /// </remarks>
    public sealed class NodeClusterSolver
    {
        // Newton iterations allowed per pass, and passes allowed to settle which nodes hold a cavity
        private const int MaximumIterations = 60;
        private const int MaximumCavitationPasses = 6;
        // Halvings of one Newton step allowed by the line search
        private const int MaximumBacktracks = 40;
        // Machine ε of double (not double.Epsilon, the smallest denormal), and the number of rounding errors of
        // the summed terms within which a residual counts as zero
        private const double MachineEpsilon = 2.220446049250313e-16;
        private const double RoundOffMultiple = 64.0;

        // The nodes and links of the cluster, and for each link the indices of its two nodes in "nodes"
        private readonly HydraulicNode[] nodes;
        private readonly HydraulicLink[] links;
        private readonly int[] unknownIndex;
        private readonly int[] linkNode1;
        private readonly int[] linkNode2;
        // Per node: held at the vapour pressure (cavity), trial pressure, density of the current level,
        // prescribed external rate, and the densities at its branch ends
        private readonly bool[] atVapour;
        private readonly double[] pressure;
        private readonly double[] oldDensity;
        private readonly double[] externalMassRate;
        private readonly double[][] endDensity;
        // Work arrays of the Newton step (allocated once, sized for the largest number of unknowns)
        private readonly double[,] jacobian;
        private readonly double[] residual;
        // Sum of the magnitudes of the terms of each residual, which sets how small round-off lets it get
        private readonly double[] residualScale;
        private readonly double[] step;
        // The step applied at the last iteration, to recognise a Newton cycle
        private readonly double[] appliedStep;
        private readonly double[] inflow;
        // Pressures before the last step, for the line search
        private readonly double[] previousPressure;
        private int unknownCount;

        /// <param name="nodes">Nodes of the cluster.</param>
        /// <param name="links">Links between them.</param>
        public NodeClusterSolver(IEnumerable<HydraulicNode> nodes, IEnumerable<HydraulicLink> links)
        {
            this.nodes = nodes.ToArray();
            this.links = links.ToArray();
            unknownIndex = new int[this.nodes.Length];
            atVapour = new bool[this.nodes.Length];
            // Position of each link's two nodes in the node array, so that the solve works with indices
            linkNode1 = this.links.Select(link => Array.IndexOf(this.nodes, link.Node1)).ToArray();
            linkNode2 = this.links.Select(link => Array.IndexOf(this.nodes, link.Node2)).ToArray();
            if (linkNode1.Any(i => i < 0) || linkNode2.Any(i => i < 0))
                throw new ArgumentException("A link of the cluster joins a node outside it.");
            pressure = new double[this.nodes.Length];
            oldDensity = new double[this.nodes.Length];
            externalMassRate = new double[this.nodes.Length];
            endDensity = this.nodes.Select(node => new double[node.Ends.Count]).ToArray();
            // At most every node whose pressure is not prescribed is an unknown
            int candidates = this.nodes.Count(node => !node.HasPrescribedPressure);
            jacobian = new double[candidates, candidates];
            residual = new double[candidates];
            residualScale = new double[candidates];
            step = new double[candidates];
            appliedStep = new double[candidates];
            inflow = new double[this.nodes.Length];
            previousPressure = new double[this.nodes.Length];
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
            // Initial guess and data of every node
            for (int i = 0; i < nodes.Length; i++)
            {
                HydraulicNode node = nodes[i];
                // Density of the current level (reference of the storage term) and the current pressure as the
                // starting iterate
                oldDensity[i] = node.StorageReferenceDensity;
                pressure[i] = node.Pressure;
                externalMassRate[i] = 0.0;
                // A node that holds a cavity starts at the vapour pressure
                atVapour[i] = node.CavityVolume > 0.0;
                if (node.HasPrescribedPressure)
                {
                    // Pressure node: a fixed value of the system, never an unknown, never a cavity
                    double prescribed = node.BoundaryCondition!.Evaluate(time);
                    if (!(prescribed > 0.0) || double.IsInfinity(prescribed))
                        throw new InvalidOperationException($"Node '{node.Name}': the prescribed pressure {prescribed} Pa at t = {time} s is not a positive absolute pressure.");
                    pressure[i] = prescribed;
                    atVapour[i] = false;
                }
                else if (node.BoundaryCondition is { Kind: HydraulicBoundaryKind.MassRate })
                {
                    // Mass-rate node: the prescribed external rate enters its balance
                    externalMassRate[i] = node.BoundaryCondition.Evaluate(time);
                    if (!double.IsFinite(externalMassRate[i]))
                        throw new InvalidOperationException($"Node '{node.Name}': the prescribed mass rate at t = {time} s is not finite.");
                }
                // End densities of the previous level as the first estimate of the weights w = ρ_end·A
                for (int k = 0; k < node.Ends.Count; k++)
                {
                    var (branch, end) = node.Ends[k];
                    endDensity[i][k] = branch.Density[end == FlowPathEnd.Outlet ? branch.IntervalCount : 0];
                }
            }
            // Density and temperature of the fluid in each element, fixed for the whole step
            foreach (HydraulicLink link in links)
                link.FreezeProperties();

            LastIterationCount = 0;
            // Passes: solve with the current set of cavitating nodes, then update that set; stop when it no
            // longer changes
            for (int pass = 0; pass < MaximumCavitationPasses; pass++)
            {
                // Number the unknowns: nodes that are neither prescribed nor held at the vapour pressure
                unknownCount = 0;
                for (int i = 0; i < nodes.Length; i++)
                {
                    unknownIndex[i] = nodes[i].HasPrescribedPressure || atVapour[i] ? -1 : unknownCount++;
                    if (atVapour[i])
                        pressure[i] = nodes[i].VapourPressure;
                }
                // Newton on the unknown pressures
                if (unknownCount > 0)
                    Iterate(time, timeStep);
                // Nodes that fell below the vapour pressure start a cavity; refilled cavities collapse
                if (!UpdateCavities(timeStep))
                    break;
            }
            // Write the solution into the branch ends, the links and the nodes
            Finish(timeStep);
        }

        /// <summary>Marks the nodes that cavitate or whose cavity collapses; true when the set changed.</summary>
        private bool UpdateCavities(double timeStep)
        {
            bool changed = false;
            // Flows into every node at the current pressures
            ComputeInflows();
            for (int i = 0; i < nodes.Length; i++)
            {
                HydraulicNode node = nodes[i];
                if (node.HasPrescribedPressure)
                    continue;
                if (atVapour[i])
                {
                    // A node held at the vapour pressure: if its cavity volume would not stay positive, the
                    // cavity has been refilled and the node is liquid again
                    if (!(node.CavityCandidate(inflow[i], externalMassRate[i], oldDensity[i], timeStep).Volume > 0.0))
                    {
                        atVapour[i] = false;   // refilled: the cavity collapses
                        changed = true;
                    }
                }
                else if (pressure[i] < node.VapourPressure)
                {
                    // The liquid solution fell below the vapour pressure: the column separates at this node
                    atVapour[i] = true;
                    changed = true;
                }
            }
            return changed;
        }

        private void Iterate(double time, double timeStep)
        {
            // Norm of the residuals before the last step, and the fraction of that step that was taken
            double previousNorm = double.PositiveInfinity;
            double lastScale = 0.0;
            for (int iteration = 1; iteration <= MaximumIterations; iteration++)
            {
                // Residuals F and Jacobian J at the current iterate
                Assemble(timeStep);
                // Converged at the round-off floor: every residual is within a few rounding errors of the terms it
                // sums, so the Newton step would be round-off too. The pressure test below cannot always see this.
                // When the nodes of a cluster move together and only their storage V/c² and their branch admittances
                // hold that common motion, the round-off of F becomes pressure steps of up to about ε·ρ·c² ≈ 10⁻⁶ Pa.
                // Near atmospheric pressure that exceeds the 10⁻¹³·p tolerance at every iteration (a pump node joined
                // to the string by a lumped link, at rest). Never on the first iteration, whose end densities were
                // those of the previous level.
                if (iteration > 1 && ResidualsAtRoundOff())
                    return;
                // Line search: the last step made the residuals larger, so go back and take half of it, until they
                // decrease (or the step has become negligible). Not after the first step, whose residuals were
                // assembled with the end densities of the previous level and so are not comparable.
                double norm = ResidualNorm();
                for (int backtrack = 0; iteration > 2 && norm > previousNorm && backtrack < MaximumBacktracks; backtrack++)
                {
                    lastScale *= 0.5;
                    for (int i = 0; i < nodes.Length; i++)
                    {
                        int r = unknownIndex[i];
                        if (r >= 0)
                        {
                            pressure[i] = previousPressure[i] + lastScale * step[r];
                            appliedStep[r] = lastScale * step[r];
                        }
                    }
                    UpdateEndDensities();
                    Assemble(timeStep);
                    norm = ResidualNorm();
                    LastIterationCount++;
                }
                previousNorm = norm;
                // Newton step δ solving J·δ = −F
                for (int r = 0; r < unknownCount; r++)
                    step[r] = -residual[r];
                SolveDense(jacobian, step, unknownCount);

                // A two-cycle: near zero flow through a link whose law is quadratic (an orifice, a tool), the flow grows like
                // √|Δp|, and Newton on the pressures overshoots to about −Δp, so that the iterates swing from one side of
                // the root to the other with slowly shrinking steps, the residual decreasing too slowly for the line search
                // above to act. On √|Δp| a Newton step is exactly −2·Δp, so half the step lands on the root: take half when
                // the step turns back against the previous one with more than half its length. Converging iterations, whose
                // steps shrink much faster than that, never see it.
                double damping = iteration > 2 && IsNewtonCycle() ? 0.5 : 1.0;
                // Keep the pressures positive: never let a node lose more than half its pressure in one step.
                double scale = damping;
                for (int i = 0; i < nodes.Length; i++)
                {
                    int r = unknownIndex[i];
                    if (r >= 0 && step[r] < -0.5 * pressure[i])
                        scale = Math.Min(scale, -0.5 * pressure[i] / step[r]);
                }
                bool limited = scale < damping;
                // Apply the (possibly scaled) step; converged when every change is negligible, but never on the
                // first iteration, whose densities were those of the previous level
                bool converged = iteration > 1;
                lastScale = scale;
                for (int r = 0; r < unknownCount; r++)
                    appliedStep[r] = scale * step[r];
                for (int i = 0; i < nodes.Length; i++)
                {
                    int r = unknownIndex[i];
                    if (r < 0)
                        continue;
                    previousPressure[i] = pressure[i];
                    double change = scale * step[r];
                    appliedStep[r] = change;
                    if (!double.IsFinite(change))
                        throw new InvalidOperationException($"Node '{nodes[i].Name}': the cluster solve diverged at t = {time} s.");
                    pressure[i] += change;
                    // Tolerance: 10⁻¹³ of the pressure plus 10⁻⁹ Pa
                    if (Math.Abs(change) > 1e-13 * Math.Abs(pressure[i]) + 1e-9)
                        converged = false;
                }
                // Densities at the branch ends follow the new iterate
                UpdateEndDensities();
                LastIterationCount++;
                // Done once a step not cut by the positivity limit changed nothing
                if (converged && !limited)
                    return;
                // A node far below the vapour pressure cavitates: stop and let the outer pass fix it there
                for (int i = 0; i < nodes.Length; i++)
                {
                    if (unknownIndex[i] >= 0 && pressure[i] < 0.5 * nodes[i].VapourPressure && limited)
                        return;
                }
            }
            throw new InvalidOperationException(
                $"The pressures of nodes {string.Join(", ", nodes.Select(node => $"'{node.Name}'"))} did not converge in {MaximumIterations} Newton iterations at t = {time} s.");
        }

        /// <summary>
        /// True when the Newton step points back against the step applied at the last iteration (cosine below −½) and
        /// is more than half as long: the iterates swing around the root.
        /// </summary>
        private bool IsNewtonCycle()
        {
            double dot = 0.0, length = 0.0, previousLength = 0.0;
            for (int r = 0; r < unknownCount; r++)
            {
                dot += step[r] * appliedStep[r];
                length += step[r] * step[r];
                previousLength += appliedStep[r] * appliedStep[r];
            }
            return dot < -0.5 * Math.Sqrt(length * previousLength) && length > 0.25 * previousLength;
        }

        /// <summary>Densities at the branch ends at the current iterate.</summary>
        private void UpdateEndDensities()
        {
            for (int i = 0; i < nodes.Length; i++)
            {
                HydraulicNode node = nodes[i];
                for (int k = 0; k < node.Ends.Count; k++)
                    endDensity[i][k] = node.Ends[k].Branch.EndDensity(node.Ends[k].End, pressure[i]);
            }
        }

        /// <summary>Euclidean norm of the residuals of the last assembly [kg/s].</summary>
        private double ResidualNorm()
        {
            double sum = 0.0;
            for (int r = 0; r < unknownCount; r++)
                sum += residual[r] * residual[r];
            return Math.Sqrt(sum);
        }

        /// <summary>Residuals F and Jacobian ∂F/∂p of the unknown nodes at the current iterate.</summary>
        private void Assemble(double timeStep)
        {
            // Clear the part of the system that the unknowns of this pass use
            for (int r = 0; r < unknownCount; r++)
            {
                residual[r] = 0.0;
                residualScale[r] = 0.0;
                for (int c = 0; c < unknownCount; c++)
                    jacobian[r, c] = 0.0;
            }
            // Branch ends and storage: they only involve the node's own pressure (diagonal of J)
            for (int i = 0; i < nodes.Length; i++)
            {
                int r = unknownIndex[i];
                if (r < 0)
                    continue;
                HydraulicNode node = nodes[i];
                // Start the balance with the prescribed external rate
                double f = externalMassRate[i];
                double diagonal = 0.0;
                // Magnitudes of the terms summed into F, for its round-off
                double magnitude = Math.Abs(externalMassRate[i]);
                for (int k = 0; k < node.Ends.Count; k++)
                {
                    // Mass rate into the node from this end, w·u with u from the end's characteristic:
                    // +w·(C⁺ − p·Y⁺) from an outlet, −w·(C⁻ + p·Y⁻) towards an inlet; both lower F when p rises,
                    // by w·Y
                    var (branch, end) = node.Ends[k];
                    (double constant, double admittance) = branch.EndCharacteristic(end);
                    double weight = endDensity[i][k] * branch.EndStepArea(end);
                    f += end == FlowPathEnd.Outlet
                        ? weight * (constant - pressure[i] * admittance)
                        : -weight * (constant + pressure[i] * admittance);
                    diagonal -= weight * admittance;
                    magnitude += weight * (Math.Abs(constant) + Math.Abs(pressure[i] * admittance));
                }
                // The storage takes V·(ρ(p) − ρ_old)/Δt, which rises with p by V·(∂ρ/∂p)/Δt
                (double storageRate, double storageDerivative) = node.Storage(pressure[i], oldDensity[i], timeStep);
                residual[r] = f - storageRate;
                jacobian[r, r] = diagonal - storageDerivative;
                // The storage rate is the small difference of V·ρ(p)/Δt and V·ρ_old/Δt, two large terms
                if (node.HasStorage)
                    magnitude += 2.0 * Math.Max(node.EffectiveStorageVolume, node.NextEffectiveStorageVolume) * Math.Abs(oldDensity[i]) / timeStep;
                residualScale[r] = magnitude;
            }
            // Links: the element's mass rate ṁ(p₁, p₂) leaves node 1 and enters node 2; its derivatives fill the
            // diagonal and the off-diagonal terms that couple the two nodes
            for (int l = 0; l < links.Length; l++)
            {
                int a = linkNode1[l], b = linkNode2[l];
                LumpedElementFlow flow = links[l].Evaluate(pressure[a], pressure[b]);
                int ra = unknownIndex[a], rb = unknownIndex[b];
                // Round-off of ṁ: mostly that of Δp = p₁ + ρ·g·Δz − p₂, near rest the small difference of two large
                // pressures, carried through the element's dṁ/dΔp
                double linkMagnitude = Math.Abs(flow.MassRate)
                    + Math.Abs(flow.MassRateDerivativePressure1 * pressure[a])
                    + Math.Abs(flow.MassRateDerivativePressure2 * pressure[b]);
                if (ra >= 0)
                {
                    // Node 1 loses ṁ: −ṁ in its balance, −∂ṁ/∂p₁ and −∂ṁ/∂p₂ in its row
                    residual[ra] -= flow.MassRate;
                    residualScale[ra] += linkMagnitude;
                    jacobian[ra, ra] -= flow.MassRateDerivativePressure1;
                    if (rb >= 0)
                        jacobian[ra, rb] -= flow.MassRateDerivativePressure2;
                }
                if (rb >= 0)
                {
                    // Node 2 gains ṁ (the "+ṁ_b" of the corrected eq. 97): +ṁ, +∂ṁ/∂p₂ and +∂ṁ/∂p₁ in its row
                    residual[rb] += flow.MassRate;
                    residualScale[rb] += linkMagnitude;
                    jacobian[rb, rb] += flow.MassRateDerivativePressure2;
                    if (ra >= 0)
                        jacobian[rb, ra] += flow.MassRateDerivativePressure1;
                }
            }
        }

        /// <summary>
        /// True when every residual of the last assembly is within <see cref="RoundOffMultiple"/> rounding errors
        /// of the sum of the magnitudes of its terms, the smallest that floating point can resolve it to.
        /// </summary>
        private bool ResidualsAtRoundOff()
        {
            for (int r = 0; r < unknownCount; r++)
            {
                // The negated test also rejects a NaN residual, which the step check then reports as a divergence
                if (!(Math.Abs(residual[r]) <= RoundOffMultiple * MachineEpsilon * residualScale[r]))
                    return false;
            }
            return true;
        }

        /// <summary>Mass rates into every node from its branch ends and links at the current pressures.</summary>
        private void ComputeInflows()
        {
            // Branch ends, from their characteristics at the node pressures
            for (int i = 0; i < nodes.Length; i++)
                inflow[i] = nodes[i].BranchInflowAt(pressure[i]);
            // Links, from node 1 to node 2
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
                // A node without branch ends stores its new pressure itself
                if (nodes[i].HoldsOwnPressure)
                    nodes[i].SetNextPressure(pressure[i]);
                // Every branch end takes the node pressure and its velocity from its characteristic; sum what
                // the ends bring into the node
                foreach (var (branch, end) in nodes[i].Ends)
                {
                    double velocity = branch.SetEndPressure(end, pressure[i]);
                    double massRate = branch.EndDensity(end, pressure[i]) * branch.EndStepArea(end) * velocity;
                    inflow[i] += end == FlowPathEnd.Outlet ? massRate : -massRate;
                }
            }
            // Mass rate of every link at the solved pressures: stored as its new level, and added to the balances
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
                    // Cavity of the new level from the final flows (never negative)
                    (double volume, double rate) = node.CavityCandidate(inflow[i], externalMassRate[i], oldDensity[i], timeStep);
                    node.SetNextCavity(Math.Max(volume, 0.0), volume > 0.0 ? rate : 0.0);
                }
                else
                {
                    // Liquid node: no cavity, and the pressure must be a positive absolute pressure
                    node.SetNextCavity(0.0, 0.0);
                    if (!(pressure[i] > 0.0))
                        throw new InvalidOperationException($"Node '{node.Name}': the pressure {pressure[i]} Pa is not a positive absolute pressure.");
                }
                // External rate of the new level: computed from the balance for a pressure node (storage minus
                // inflow), prescribed for the others
                double storageRate = node.Storage(pressure[i], oldDensity[i], timeStep).Rate;
                node.SetNextExternalMassRate(node.HasPrescribedPressure ? storageRate - inflow[i] : externalMassRate[i]);
            }
        }

        /// <summary>Solves A·x = b in place (b becomes x) by Gaussian elimination with partial pivoting.</summary>
        private static void SolveDense(double[,] a, double[] b, int n)
        {
            // Forward elimination, column by column
            for (int column = 0; column < n; column++)
            {
                // Partial pivoting: the row with the largest entry in this column, for stability
                int pivot = column;
                for (int row = column + 1; row < n; row++)
                {
                    if (Math.Abs(a[row, column]) > Math.Abs(a[pivot, column]))
                        pivot = row;
                }
                if (a[pivot, column] == 0.0)
                    throw new InvalidOperationException("The Jacobian of a node cluster is singular.");
                // Swap the pivot row into place, in the matrix and the right-hand side
                if (pivot != column)
                {
                    for (int k = column; k < n; k++)
                        (a[column, k], a[pivot, k]) = (a[pivot, k], a[column, k]);
                    (b[column], b[pivot]) = (b[pivot], b[column]);
                }
                // Eliminate the column below the pivot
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
            // Back substitution, from the last row up; b holds the solution at the end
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
