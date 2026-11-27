using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Junction or boundary node where branch ends meet (section 3.4 of the integration plan). A node with
    /// one branch end is a boundary; a node without a boundary condition, or with a closed end, has no
    /// external mass rate. Lumped elements (<see cref="HydraulicLink"/>) may join it to other nodes, and it may
    /// hold a lumped storage volume.
    /// </summary>
    /// <remarks>
    /// <para>
    /// With a mass-rate condition, or none, and no link, the node pressure follows from mass conservation
    /// (eq. 87–91 with the sign fix of section 8 of the plan):
    /// p_n = (Σ_out w_b·C⁺_b − Σ_in w_b·C⁻_b + ṁ_ext + storage) / (Σ_all w_b·Y_b + S), with w_b = ρ_b·A_b.
    /// "out" are the branches whose outlet (s = L) is at the node, "in" those whose inlet (s = 0) is. ρ_b is
    /// the density at the branch end at the new node pressure, found by a short fixed-point iteration, so that
    /// the mass rates ρ·A·u at the ends balance ṁ_ext. With one branch this reduces to the boundary
    /// conditions of stage 1: p₀ = Z_B·(u₀ − C⁻₀) at an inlet and p_N = Z_A·(C⁺_N − u_N) at an outlet.
    /// </para>
    /// <para>
    /// A storage volume V adds the mass change V·(ρ(p) − ρ(p_old))/Δt to the outflows, the mass-rate form of
    /// (V/c²)·dp/dt; it is linearised as S = V·(∂ρ/∂p)/Δt within the iteration and exact at convergence.
    /// </para>
    /// <para>
    /// With a pressure condition the node pressure is prescribed and each branch end takes its velocity from
    /// its own characteristic. Nodes joined by links are solved together by <see cref="NodeClusterSolver"/>.
    /// </para>
    /// </remarks>
    public sealed class HydraulicNode
    {
        private const int MaximumDensityIterations = 8;
        private const double DensityIterationTolerance = 1e-14;

        private readonly List<(ConduitBranch Branch, FlowPathEnd End)> ends = new();
        private readonly List<HydraulicLink> links = new();
        private double nextExternalMassRate;

        // Fluid of a node without branch ends, which links only join
        private ILiquidPvtModel? ownPvt;
        private double ownTemperature = double.NaN;
        private double ownVerticalDepth = double.NaN;
        private double ownPressure = double.NaN;
        private double nextOwnPressure = double.NaN;

        // Vapour cavity at the node: volume and growth rate, current and new level
        private double cavityRate;
        private double nextCavityVolume;
        private double nextCavityRate;

        /// <param name="name">Name used in messages and outputs.</param>
        /// <param name="boundaryCondition">Prescribed mass rate or pressure; null for a junction without external flow.</param>
        /// <param name="storageVolume">Lumped storage volume V ≥ 0 [m³], for example a short dead end.</param>
        public HydraulicNode(string name, IHydraulicBoundaryCondition? boundaryCondition = null, double storageVolume = 0.0)
        {
            Name = name ?? throw new ArgumentNullException(nameof(name));
            if (!(storageVolume >= 0.0) || double.IsInfinity(storageVolume))
                throw new ArgumentOutOfRangeException(nameof(storageVolume), "The storage volume must be non-negative and finite.");
            BoundaryCondition = boundaryCondition;
            StorageVolume = storageVolume;
        }

        /// <summary>Name of the node.</summary>
        public string Name { get; }

        /// <summary>Prescribed mass rate or pressure; null for a junction without external flow.</summary>
        public IHydraulicBoundaryCondition? BoundaryCondition { get; }

        /// <summary>Lumped storage volume given to the node [m³].</summary>
        public double StorageVolume { get; }

        /// <summary>Storage volume including half the volume of each attached lumped element [m³].</summary>
        public double EffectiveStorageVolume { get; private set; }

        /// <summary>Branch ends attached to the node.</summary>
        public IReadOnlyList<(ConduitBranch Branch, FlowPathEnd End)> Ends => ends;

        /// <summary>Lumped elements attached to the node.</summary>
        public IReadOnlyList<HydraulicLink> Links => links;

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

        /// <summary>Called by <see cref="HydraulicLink"/>'s constructor.</summary>
        internal void Attach(HydraulicLink link) => links.Add(link);

        /// <summary>
        /// Gives a node that no branch end will join the fluid it holds, for a node that only links join, for
        /// example between a lumped tool and the bit nozzles. Its pressure is then a state of its own.
        /// </summary>
        /// <param name="pvt">Liquid PVT law.</param>
        /// <param name="temperature">Temperature at the node [K].</param>
        /// <param name="verticalDepth">True vertical depth of the node [m].</param>
        /// <returns>This node, for chaining.</returns>
        public HydraulicNode WithFluid(ILiquidPvtModel pvt, double temperature, double verticalDepth)
        {
            ownPvt = pvt ?? throw new ArgumentNullException(nameof(pvt));
            if (!(temperature > 0.0) || double.IsInfinity(temperature))
                throw new ArgumentOutOfRangeException(nameof(temperature), "The temperature must be a positive absolute temperature.");
            if (!double.IsFinite(verticalDepth))
                throw new ArgumentOutOfRangeException(nameof(verticalDepth), "The vertical depth must be finite.");
            ownTemperature = temperature;
            ownVerticalDepth = verticalDepth;
            return this;
        }

        /// <summary>True when no branch end is attached, so the node holds its own pressure.</summary>
        public bool HoldsOwnPressure => ends.Count == 0;

        /// <summary>True when a node without branch ends has been given its fluid.</summary>
        internal bool HasOwnFluid => ownPvt != null;

        /// <summary>Sets the pressure of the current level of a node without branch ends [Pa].</summary>
        public void InitializePressure(double pressure)
        {
            if (!HoldsOwnPressure)
                throw new InvalidOperationException($"Node '{Name}' takes its pressure from its branch ends.");
            if (!(pressure > 0.0) || double.IsInfinity(pressure))
                throw new ArgumentOutOfRangeException(nameof(pressure), "The pressure must be a positive absolute pressure.");
            ownPressure = pressure;
            nextOwnPressure = pressure;
        }

        /// <summary>Records the pressure of the new level of a node without branch ends.</summary>
        internal void SetNextPressure(double pressure) => nextOwnPressure = pressure;

        /// <summary>Absolute pressure at the node [Pa], at the current level.</summary>
        public double Pressure => ends.Count > 0 ? ends[0].Branch.EndPressure(ends[0].End) : ownPressure;

        /// <summary>Density at the node [kg/m³], at the current level: that of the first branch end.</summary>
        public double Density => ends.Count > 0
            ? ends[0].Branch.Density[ends[0].End == FlowPathEnd.Outlet ? ends[0].Branch.IntervalCount : 0]
            : ownPvt?.Density(ownPressure, ownTemperature) ?? double.NaN;

        /// <summary>Temperature at the node [K], at the current level: that of the first branch end.</summary>
        public double Temperature => ends.Count > 0 ? ends[0].Branch.EndTemperature(ends[0].End) : ownTemperature;

        /// <summary>True vertical depth of the node [m]: that of the first branch end.</summary>
        public double VerticalDepth => ends.Count > 0 ? ends[0].Branch.EndVerticalDepth(ends[0].End) : ownVerticalDepth;

        /// <summary>Density of the fluid at the node at a trial pressure [kg/m³].</summary>
        internal double DensityAt(double pressure) => ends.Count > 0
            ? ends[0].Branch.EndDensity(ends[0].End, pressure)
            : ownPvt!.Density(pressure, ownTemperature);

        /// <summary>
        /// Mass held by the storage volume at the current level, less the liquid that a vapour cavity displaces
        /// from the node and the branch ends there [kg].
        /// </summary>
        public double StorageMass => (EffectiveStorageVolume > 0.0 || CavityVolume > 0.0) ? Density * (EffectiveStorageVolume - CavityVolume) : 0.0;

        /// <summary>Vapour pressure at the node [Pa], the floor of its pressure.</summary>
        public double VapourPressure => ends.Count > 0 ? ends[0].Branch.VapourPressure : HydraulicConventions.DefaultVapourPressure;

        /// <summary>
        /// Volume of the vapour cavity at the node [m³]: the liquid column has separated there, for example at
        /// the top of a string whose mud free-falls after the pumps stop. The node pressure is then the vapour
        /// pressure; the cavity grows while more liquid leaves the node than enters it and collapses when it
        /// has been refilled.
        /// </summary>
        public double CavityVolume { get; private set; }

        /// <summary>Mass rate into the node from its branch ends at a trial pressure, from their characteristics [kg/s].</summary>
        internal double BranchInflowAt(double trialPressure)
        {
            double inflow = 0.0;
            foreach (var (branch, end) in ends)
            {
                (double constant, double admittance) = branch.EndCharacteristic(end);
                double velocity = end == FlowPathEnd.Outlet ? constant - trialPressure * admittance : constant + trialPressure * admittance;
                double massRate = branch.EndDensity(end, trialPressure) * branch.Area * velocity;
                inflow += end == FlowPathEnd.Outlet ? massRate : -massRate;
            }
            return inflow;
        }

        /// <summary>
        /// Cavity of the new level for a node held at the vapour pressure: dV/dt = (storage rate − ṁ_ext − inflow)/ρ,
        /// integrated with equal weights on the two levels. A non-positive result means the cavity collapses.
        /// </summary>
        internal (double Volume, double Rate) CavityCandidate(double inflow, double externalMassRate, double oldDensity, double timeStep)
        {
            double vapour = VapourPressure;
            double storageRate = Storage(vapour, oldDensity, timeStep).Rate;
            double rate = (storageRate - externalMassRate - inflow) / DensityAt(vapour);
            return (CavityVolume + 0.5 * timeStep * (rate + cavityRate), rate);
        }

        /// <summary>Records the cavity of the new level.</summary>
        internal void SetNextCavity(double volume, double rate)
        {
            nextCavityVolume = volume;
            nextCavityRate = rate;
        }

        /// <summary>
        /// External mass rate into the node [kg/s], at the current level: the prescribed rate of a mass-rate
        /// node, the rate that a pressure node exchanges with the outside, zero for a junction.
        /// </summary>
        public double ExternalMassRate { get; private set; }

        /// <summary>External mass that entered the node since the state was set, trapezoidal in time [kg].</summary>
        public double CumulativeExternalMass { get; private set; }

        /// <summary>True when the node pressure is prescribed.</summary>
        public bool HasPrescribedPressure => BoundaryCondition is { Kind: HydraulicBoundaryKind.Pressure };

        /// <summary>
        /// Mass rate entering the node from its branch ends and links at the current level [kg/s]:
        /// ρ·A·u at outlets, −ρ·A·u at inlets, +ṁ of links ending here, −ṁ of links starting here.
        /// </summary>
        public double InflowFromNetwork
        {
            get
            {
                double inflow = 0.0;
                foreach (var (branch, end) in ends)
                    inflow += end == FlowPathEnd.Outlet ? branch.OutletMassRate : -branch.InletMassRate;
                foreach (HydraulicLink link in links)
                    inflow += ReferenceEquals(link.Node2, this) ? link.MassRate : -link.MassRate;
                return inflow;
            }
        }

        /// <summary>Sets the storage including the links, and the external rate of the current level.</summary>
        internal void Synchronize(double time)
        {
            EffectiveStorageVolume = StorageVolume;
            foreach (HydraulicLink link in links)
                EffectiveStorageVolume += 0.5 * link.Element.StorageVolume;
            ExternalMassRate = BoundaryCondition is { Kind: HydraulicBoundaryKind.MassRate } ? BoundaryCondition.Evaluate(time) : -InflowFromNetwork;
            nextExternalMassRate = ExternalMassRate;
            CumulativeExternalMass = 0.0;
            CavityVolume = 0.0;
            cavityRate = 0.0;
            nextCavityVolume = 0.0;
            nextCavityRate = 0.0;
        }

        /// <summary>Storage terms at a trial pressure: mass change rate V·(ρ(p) − ρ_old)/Δt and its derivative.</summary>
        internal (double Rate, double Derivative) Storage(double trialPressure, double oldDensity, double timeStep)
        {
            if (!(EffectiveStorageVolume > 0.0))
                return (0.0, 0.0);
            double density, densityPressureDerivative;
            if (ends.Count > 0)
            {
                var (branch, end) = ends[0];
                density = branch.EndDensity(end, trialPressure);
                densityPressureDerivative = branch.EndDensityPressureDerivative(end, trialPressure);
            }
            else
            {
                var state = ownPvt!.Evaluate(trialPressure, ownTemperature);
                density = state.Density;
                densityPressureDerivative = state.DensityPressureDerivative;
            }
            return (EffectiveStorageVolume * (density - oldDensity) / timeStep, EffectiveStorageVolume * densityPressureDerivative / timeStep);
        }

        /// <summary>Records the external rate of the new level, once its pressure is solved.</summary>
        internal void SetNextExternalMassRate(double value) => nextExternalMassRate = value;

        internal void Commit(double timeStep)
        {
            CumulativeExternalMass += 0.5 * timeStep * (ExternalMassRate + nextExternalMassRate);
            ExternalMassRate = nextExternalMassRate;
            CavityVolume = nextCavityVolume;
            cavityRate = nextCavityRate;
            if (HoldsOwnPressure)
                ownPressure = nextOwnPressure;
        }

        /// <summary>Solves the node pressure at the new level and sets the attached branch ends; for nodes without links.</summary>
        /// <param name="time">Time of the new level [s].</param>
        /// <param name="timeStep">Δt [s], for the storage term.</param>
        internal void Solve(double time, double timeStep)
        {
            double oldDensity = Density;
            if (HasPrescribedPressure)
            {
                double prescribed = BoundaryCondition!.Evaluate(time);
                if (!(prescribed > 0.0) || double.IsInfinity(prescribed))
                    throw new InvalidOperationException($"Node '{Name}': the prescribed pressure {prescribed} Pa at t = {time} s is not a positive absolute pressure.");
                double inflow = 0.0;
                foreach (var (branch, end) in ends)
                {
                    double velocity = branch.SetEndPressure(end, prescribed);
                    double massRate = branch.EndDensity(end, prescribed) * branch.Area * velocity;
                    inflow += end == FlowPathEnd.Outlet ? massRate : -massRate;
                }
                nextExternalMassRate = Storage(prescribed, oldDensity, timeStep).Rate - inflow;
                return;
            }

            double externalMassRate = BoundaryCondition?.Evaluate(time) ?? 0.0;
            if (!double.IsFinite(externalMassRate))
                throw new InvalidOperationException($"Node '{Name}': the prescribed mass rate at t = {time} s is not finite.");
            nextExternalMassRate = externalMassRate;

            // Start from the end densities of the previous level
            Span<double> endDensity = ends.Count <= 16 ? stackalloc double[ends.Count] : new double[ends.Count];
            for (int k = 0; k < ends.Count; k++)
                endDensity[k] = ends[k].Branch.Density[ends[k].End == FlowPathEnd.Outlet ? ends[k].Branch.IntervalCount : 0];

            bool hasStorage = EffectiveStorageVolume > 0.0;
            double nodePressure = double.NaN;
            double trialPressure = Pressure;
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
                if (hasStorage)
                {
                    (double rate, double derivative) = Storage(trialPressure, oldDensity, timeStep);
                    numerator += derivative * trialPressure - rate;
                    denominator += derivative;
                }
                double previous = nodePressure;
                nodePressure = numerator / denominator;
                if (!double.IsFinite(nodePressure))
                    throw new InvalidOperationException($"Node '{Name}': the pressure is not finite at t = {time} s.");
                if (nodePressure < VapourPressure)
                    break;   // the liquid solution is invalid: a cavity forms (below)
                if (Math.Abs(nodePressure - previous) <= DensityIterationTolerance * nodePressure)
                    break;
                for (int k = 0; k < ends.Count; k++)
                    endDensity[k] = ends[k].Branch.EndDensity(ends[k].End, nodePressure);
                trialPressure = nodePressure;
            }

            // Column separation: hold the vapour pressure while a cavity exists or would form
            double vapour = VapourPressure;
            nextCavityVolume = 0.0;
            nextCavityRate = 0.0;
            if (CavityVolume > 0.0 || nodePressure < vapour)
            {
                (double volume, double rate) = CavityCandidate(BranchInflowAt(vapour), externalMassRate, oldDensity, timeStep);
                if (volume > 0.0)
                {
                    nextCavityVolume = volume;
                    nextCavityRate = rate;
                    foreach (var (branch, end) in ends)
                        branch.SetEndPressure(end, vapour);
                    return;
                }
                nodePressure = Math.Max(nodePressure, vapour);
            }
            if (!(nodePressure > 0.0))
                throw new InvalidOperationException($"Node '{Name}': the pressure {nodePressure} Pa at t = {time} s is not a positive absolute pressure.");
            foreach (var (branch, end) in ends)
                branch.SetEndPressure(end, nodePressure);
        }
    }
}
