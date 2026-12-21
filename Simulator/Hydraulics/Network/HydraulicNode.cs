using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition;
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
        // Fixed-point iteration on the end densities: at most this many passes, stopped when the pressure moves
        // by less than this fraction of itself
        private const int MaximumDensityIterations = 8;
        private const double DensityIterationTolerance = 1e-14;

        // Branch ends and lumped elements attached to the node, and the external rate of the new level
        private readonly List<(ConduitBranch Branch, FlowPathEnd End)> ends = new();
        private readonly List<HydraulicLink> links = new();
        private double nextExternalMassRate;

        // Fluid of a node without branch ends, which links only join
        private ILiquidPvtModel? ownPvt;
        private double ownTemperature = double.NaN;
        // The temperature of the new level, which the thermal step of stage 12 sets; equal to ownTemperature otherwise
        private double nextOwnTemperature = double.NaN;
        private double ownVerticalDepth = double.NaN;

        // Stage 12, transient temperature (unused otherwise): what flows through the node, what its storage holds, what a
        // mass-rate condition injects (NaN: the node's own), and the temperature of the current level, the reference of the
        // storage term while the branch ends already hold the temperature of the new level
        private bool carriesTemperature;
        private double flowTemperature = double.NaN;
        private double storageTemperature = double.NaN;
        private double externalTemperature = double.NaN;
        private double levelTemperature = double.NaN;
        private double ownPressure = double.NaN;
        private double nextOwnPressure = double.NaN;

        // Stage 11, composition (null with a single fluid): what flows through the node, the mass of each fluid its storage
        // holds and their composition, what a mass-rate condition injects (null: the node's own), and the mass of each fluid
        // exchanged with the outside
        private FluidSet? fluids;
        private double[]? composition;
        private double[]? storedFluidMass;
        private double[]? storageComposition;
        private double[]? externalComposition;
        private double[]? cumulativeExternalFluidMass;

        // Vapour cavity at the node: volume and growth rate, current and new level
        private double cavityRate;
        private double nextCavityVolume;
        private double nextCavityRate;

        /// <param name="name">Name used in messages and outputs.</param>
        /// <param name="boundaryCondition">Prescribed mass rate or pressure; null for a junction without external flow.</param>
        /// <param name="storageVolume">Lumped storage volume V ≥ 0 [m³], for example a short dead end.</param>
        public HydraulicNode(string name, IHydraulicBoundaryCondition? boundaryCondition = null, double storageVolume = 0.0)
        {
            // A name is compulsory; a storage volume, when given, must be a finite non-negative volume
            Name = name ?? throw new ArgumentNullException(nameof(name));
            if (!(storageVolume >= 0.0) || double.IsInfinity(storageVolume))
                throw new ArgumentOutOfRangeException(nameof(storageVolume), "The storage volume must be non-negative and finite.");
            BoundaryCondition = boundaryCondition;
            StorageVolume = storageVolume;
            nextStorageVolume = storageVolume;
        }

        // Own storage volume of the level being built (stage 6: a storage whose volume the moving string changes)
        private double nextStorageVolume;

        /// <summary>Name of the node.</summary>
        public string Name { get; }

        /// <summary>Prescribed mass rate or pressure; null for a junction without external flow.</summary>
        public IHydraulicBoundaryCondition? BoundaryCondition { get; }

        /// <summary>Lumped storage volume given to the node, at the current level [m³].</summary>
        public double StorageVolume { get; private set; }

        /// <summary>Storage volume including half the volume of each attached lumped element [m³].</summary>
        public double EffectiveStorageVolume { get; private set; }

        /// <summary>Effective storage volume of the level being built [m³]; equal to the current one unless the geometry moves.</summary>
        public double NextEffectiveStorageVolume => EffectiveStorageVolume + (nextStorageVolume - StorageVolume);

        /// <summary>True when the node stores fluid at either level.</summary>
        public bool HasStorage => EffectiveStorageVolume > 0.0 || NextEffectiveStorageVolume > 0.0;

        /// <summary>Branch ends attached to the node.</summary>
        public IReadOnlyList<(ConduitBranch Branch, FlowPathEnd End)> Ends => ends;

        /// <summary>Lumped elements attached to the node.</summary>
        public IReadOnlyList<HydraulicLink> Links => links;

        /// <summary>
        /// Own storage volume at the new level (stage 6): the storage balance of the step is then
        /// (ρ(p)·V^n+1 − ρ^n·V^n)/Δt = Σ ṁ_in (note D2 section 3).
        /// </summary>
        internal void SetNextStorageVolume(double volume)
        {
            if (!(volume >= 0.0) || double.IsInfinity(volume))
                throw new InvalidOperationException($"Node '{Name}': the storage volume {volume} m³ is not a volume.");
            nextStorageVolume = volume;
        }

        /// <summary>
        /// Sets the own storage volume of the current level without a time step, at an event of stage 6 whose
        /// mass change is booked by the caller.
        /// </summary>
        internal void ResetStorageVolume(double volume)
        {
            SetNextStorageVolume(volume);
            EffectiveStorageVolume += volume - StorageVolume;
            StorageVolume = volume;
        }

        /// <summary>Detaches a branch end from the node, when an event of stage 6 replaces the branch.</summary>
        internal void Disconnect(ConduitBranch branch, FlowPathEnd end)
        {
            int index = ends.FindIndex(e => ReferenceEquals(e.Branch, branch) && e.End == end);
            if (index < 0)
                throw new ArgumentException($"The {end} of branch '{branch.Name}' is not attached to node '{Name}'.");
            ends.RemoveAt(index);
        }

        /// <summary>Moves a node that holds its own fluid, which a moving string carries (stage 6).</summary>
        /// <param name="temperature">Temperature of the thermal model at the new position [K]; NaN keeps the temperature, which
        /// a transient temperature (stage 12) carries.</param>
        /// <param name="verticalDepth">TVD of the new position [m].</param>
        internal void MoveOwnFluid(double temperature, double verticalDepth)
        {
            if (ownPvt == null)
                return;
            if (!double.IsNaN(temperature))
            {
                ownTemperature = temperature;
                nextOwnTemperature = temperature;
            }
            ownVerticalDepth = verticalDepth;
        }

        /// <summary>Attaches a branch end to the node.</summary>
        /// <returns>This node, for chaining.</returns>
        public HydraulicNode Connect(ConduitBranch branch, FlowPathEnd end)
        {
            ArgumentNullException.ThrowIfNull(branch);
            // The same end of the same branch cannot be attached twice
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
            // Without a branch end, the node needs its own PVT law, temperature and depth to know its density
            ownPvt = pvt ?? throw new ArgumentNullException(nameof(pvt));
            if (!(temperature > 0.0) || double.IsInfinity(temperature))
                throw new ArgumentOutOfRangeException(nameof(temperature), "The temperature must be a positive absolute temperature.");
            if (!double.IsFinite(verticalDepth))
                throw new ArgumentOutOfRangeException(nameof(verticalDepth), "The vertical depth must be finite.");
            ownTemperature = temperature;
            nextOwnTemperature = temperature;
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
            // Only meaningful for a node whose pressure is not that of a branch end
            if (!HoldsOwnPressure)
                throw new InvalidOperationException($"Node '{Name}' takes its pressure from its branch ends.");
            if (!(pressure > 0.0) || double.IsInfinity(pressure))
                throw new ArgumentOutOfRangeException(nameof(pressure), "The pressure must be a positive absolute pressure.");
            // Current and new level start equal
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
            : fluids != null ? fluids.Density(ownPressure, ownTemperature, composition) : ownPvt?.Density(ownPressure, ownTemperature) ?? double.NaN;

        /// <summary>
        /// Density of the fluid the storage holds at the current level [kg/m³]: the reference of the storage term. That of the
        /// first branch end with a single fluid; with several (stage 11), that of the storage's own composition.
        /// </summary>
        internal double StorageReferenceDensity => fluids == null ? Density : fluids.Density(Pressure, carriesTemperature ? levelTemperature : Temperature, storageComposition);

        /// <summary>Temperature at the node [K], at the current level: that of the first branch end.</summary>
        public double Temperature => ends.Count > 0 ? ends[0].Branch.EndTemperature(ends[0].End) : ownTemperature;

        /// <summary>True vertical depth of the node [m]: that of the first branch end.</summary>
        public double VerticalDepth => ends.Count > 0 ? ends[0].Branch.EndVerticalDepth(ends[0].End) : ownVerticalDepth;

        /// <summary>Density of the fluid at the node at a trial pressure [kg/m³].</summary>
        internal double DensityAt(double pressure) => ends.Count > 0
            ? ends[0].Branch.EndDensity(ends[0].End, pressure)
            : fluids != null ? fluids.Density(pressure, nextOwnTemperature, composition) : ownPvt!.Density(pressure, nextOwnTemperature);

        /// <summary>Temperature at the node at the level being built [K]: that of the first branch end, or the node's own.</summary>
        private double NextTemperature => ends.Count > 0 ? ends[0].Branch.EndTemperature(ends[0].End) : nextOwnTemperature;

        /// <summary>
        /// Mass held by the storage volume at the current level, less the liquid that a vapour cavity displaces
        /// from the node and the branch ends there [kg].
        /// </summary>
        public double StorageMass => (EffectiveStorageVolume > 0.0 || CavityVolume > 0.0) ? StorageReferenceDensity * (EffectiveStorageVolume - CavityVolume) : 0.0;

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
                // Velocity that the characteristic reaching this end gives at the trial pressure
                (double constant, double admittance) = branch.EndCharacteristic(end);
                double velocity = end == FlowPathEnd.Outlet ? constant - trialPressure * admittance : constant + trialPressure * admittance;
                // Mass rate ρ·A·u at the end, with the density at the trial pressure
                double massRate = branch.EndDensity(end, trialPressure) * branch.EndStepArea(end) * velocity;
                // Flow towards +s enters the node at an outlet and leaves it at an inlet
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
            // At the vapour pressure: mass balance of the node, inflow + ṁ_ext = storage rate + ρ·dV/dt, solved for
            // the growth rate of the cavity volume
            double vapour = VapourPressure;
            double storageRate = Storage(vapour, oldDensity, timeStep).Rate;
            double rate = (storageRate - externalMassRate - inflow) / DensityAt(vapour);
            // Volume of the new level, trapezoidal in time with the rate of the current level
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
                // Branch ends: an outlet delivers its mass rate into the node, an inlet draws it out
                foreach (var (branch, end) in ends)
                    inflow += end == FlowPathEnd.Outlet ? branch.OutletMassRate : -branch.InletMassRate;
                // Links: the rate counts from node 1 to node 2, so it enters node 2 and leaves node 1
                foreach (HydraulicLink link in links)
                    inflow += ReferenceEquals(link.Node2, this) ? link.MassRate : -link.MassRate;
                return inflow;
            }
        }

        /// <summary>Sets the storage including the links, and the external rate of the current level.</summary>
        internal void Synchronize(double time)
        {
            // Storage: the node's own volume plus half the fluid volume of each lumped element attached to it
            nextStorageVolume = StorageVolume;
            EffectiveStorageVolume = StorageVolume;
            foreach (HydraulicLink link in links)
                EffectiveStorageVolume += 0.5 * link.Element.StorageVolume;
            // External rate of the current level: the prescribed rate of a mass-rate node; otherwise the rate that
            // balances the flows of the network at the node (what a pressure node exchanges with the outside)
            ExternalMassRate = BoundaryCondition is { Kind: HydraulicBoundaryKind.MassRate } ? BoundaryCondition.Evaluate(time) : -InflowFromNetwork;
            nextExternalMassRate = ExternalMassRate;
            // A new state starts its counters and has no cavity
            CumulativeExternalMass = 0.0;
            CavityVolume = 0.0;
            cavityRate = 0.0;
            nextCavityVolume = 0.0;
            nextCavityRate = 0.0;
        }

        /// <summary>Storage terms at a trial pressure: mass change rate V·(ρ(p) − ρ_old)/Δt and its derivative.</summary>
        internal (double Rate, double Derivative) Storage(double trialPressure, double oldDensity, double timeStep)
        {
            // No storage, no term
            if (!HasStorage)
                return (0.0, 0.0);
            // Density at the trial pressure and its pressure derivative, from the first branch end, or from the
            // node's own fluid when no branch end is attached
            double density, densityPressureDerivative;
            if (fluids != null)
            {
                // Stage 11: the fluid the storage holds
                LiquidPvtState stored = fluids.Evaluate(trialPressure, NextTemperature, storageComposition);
                density = stored.Density;
                densityPressureDerivative = stored.DensityPressureDerivative;
            }
            else if (ends.Count > 0)
            {
                var (branch, end) = ends[0];
                density = branch.EndDensity(end, trialPressure);
                densityPressureDerivative = branch.EndDensityPressureDerivative(end, trialPressure);
            }
            else
            {
                var state = ownPvt!.Evaluate(trialPressure, nextOwnTemperature);
                density = state.Density;
                densityPressureDerivative = state.DensityPressureDerivative;
            }
            // Rate at which the stored mass changes over the step, V·(ρ(p) − ρ_old)/Δt, and its derivative
            // with respect to the node pressure, V·(∂ρ/∂p)/Δt (the "S" of the node formula)
            double next = NextEffectiveStorageVolume;
            if (next == EffectiveStorageVolume)
                return (EffectiveStorageVolume * (density - oldDensity) / timeStep, EffectiveStorageVolume * densityPressureDerivative / timeStep);
            // A volume that changes over the step (stage 6): (ρ(p)·V^n+1 − ρ_old·V^n)/Δt, and V^n+1·(∂ρ/∂p)/Δt
            return ((next * density - EffectiveStorageVolume * oldDensity) / timeStep, next * densityPressureDerivative / timeStep);
        }

        // ------------------------------------------------------------------------------------------------
        // Composition (stage 11), kept by the network's CompositionTransport
        // ------------------------------------------------------------------------------------------------

        /// <summary>True when the node carries a composition: the simulation has several fluids.</summary>
        internal bool CarriesComposition => composition != null;

        /// <summary>
        /// Starts the composition of the node: what flows through it and what its storage holds, with the storage mass of the
        /// current state. The cumulative external masses of the fluids restart from zero.
        /// </summary>
        internal void InitializeComposition(FluidSet fluidSet, ReadOnlySpan<double> initial)
        {
            fluids = fluidSet;
            composition = initial.ToArray();
            storageComposition = initial.ToArray();
            double stored = StorageMass;
            storedFluidMass = new double[fluidSet.Count];
            for (int k = 0; k < fluidSet.Count; k++)
                storedFluidMass[k] = stored * initial[k];
            cumulativeExternalFluidMass = new double[fluidSet.Count];
            if (externalComposition != null && externalComposition.Length != fluidSet.Count)
                throw new InvalidOperationException($"Node '{Name}': the injected composition has {externalComposition.Length} mass fractions for {fluidSet.Count} fluids.");
        }

        /// <summary>
        /// Gives the storage a new composition and the mass it holds at the current state, after an event of a moving string
        /// changed what it holds (stage 6); the change is booked by the caller.
        /// </summary>
        internal void RebaseStorage(ReadOnlySpan<double> stored)
        {
            if (fluids == null)
                return;
            stored.CopyTo(storageComposition);
            double mass = StorageMass;
            for (int k = 0; k < stored.Length; k++)
                storedFluidMass![k] = mass * stored[k];
        }

        /// <summary>
        /// Composition of what a mass-rate condition injects into the node (stage 11), for example the fluid the pump takes
        /// from the pits: mass fractions, one per fluid. Null injects the composition that flows through the node.
        /// </summary>
        public void SetExternalComposition(IReadOnlyList<double>? massFractions)
        {
            if (massFractions == null)
            {
                externalComposition = null;
                return;
            }
            if (massFractions.Any(w => !(w >= 0.0) || w > 1.0) || Math.Abs(massFractions.Sum() - 1.0) > 1e-9)
                throw new ArgumentException("The mass fractions must lie in [0, 1] and sum to 1.", nameof(massFractions));
            if (fluids != null && massFractions.Count != fluids.Count)
                throw new ArgumentException($"The composition needs {fluids.Count} mass fractions.", nameof(massFractions));
            externalComposition = massFractions.ToArray();
        }

        /// <summary>Mass fraction of fluid <paramref name="fluid"/> in what flows through the node; fluid 0 alone with a single fluid.</summary>
        public double MassFraction(int fluid) => composition == null ? (fluid == 0 ? 1.0 : 0.0) : composition[fluid];

        /// <summary>Mass of fluid <paramref name="fluid"/> that entered the node from the outside since the state was set [kg]; negative when it left.</summary>
        public double CumulativeExternalFluidMass(int fluid) =>
            cumulativeExternalFluidMass == null ? (fluid == 0 ? CumulativeExternalMass : 0.0) : cumulativeExternalFluidMass[fluid];

        /// <summary>Mass of fluid <paramref name="fluid"/> held by the storage of the node [kg].</summary>
        public double StoredFluidMass(int fluid) => storedFluidMass == null ? (fluid == 0 ? StorageMass : 0.0) : storedFluidMass[fluid];

        /// <summary>What flows through the node.</summary>
        internal Span<double> CompositionSpan => composition;

        /// <summary>
        /// What the storage holds: the mass fractions of its stored masses (kept when it holds none). A node without
        /// storage volume only stores the round-off of its mass balance, masses that can have either sign: the fractions
        /// are taken from the positive masses alone, so that they stay in [0, 1]; the same fractions book what the
        /// storage gives back, so the mass of each fluid still balances.
        /// </summary>
        internal ReadOnlySpan<double> StorageCompositionSpan
        {
            get
            {
                double total = 0.0;
                for (int k = 0; k < storedFluidMass!.Length; k++)
                    total += Math.Max(storedFluidMass[k], 0.0);
                if (total > 0.0)
                {
                    for (int k = 0; k < storedFluidMass.Length; k++)
                        storageComposition![k] = Math.Max(storedFluidMass[k], 0.0) / total;
                }
                return storageComposition;
            }
        }

        /// <summary>What a mass-rate condition injects, null for the node's own composition.</summary>
        internal double[]? ExternalComposition => externalComposition;

        /// <summary>Adds masses of the fluids to the storage (negative: taken from it) [kg].</summary>
        internal void AddStoredFluidMass(double mass, ReadOnlySpan<double> massFractions)
        {
            for (int k = 0; k < massFractions.Length; k++)
                storedFluidMass![k] += mass * massFractions[k];
        }

        /// <summary>Adds an exchange with the outside to the cumulative masses of the fluids (positive into the node) [kg].</summary>
        internal void AddExternalFluidMass(double mass, ReadOnlySpan<double> massFractions)
        {
            for (int k = 0; k < massFractions.Length; k++)
                cumulativeExternalFluidMass![k] += mass * massFractions[k];
        }

        /// <summary>Records the external rate of the new level, once its pressure is solved.</summary>
        internal void SetNextExternalMassRate(double value) => nextExternalMassRate = value;

        internal void Commit(double timeStep)
        {
            // External mass over the step, trapezoidal in time; then the new level becomes the current one
            CumulativeExternalMass += 0.5 * timeStep * (ExternalMassRate + nextExternalMassRate);
            ExternalMassRate = nextExternalMassRate;
            // The storage volume of the new level becomes the current one
            EffectiveStorageVolume = NextEffectiveStorageVolume;
            StorageVolume = nextStorageVolume;
            CavityVolume = nextCavityVolume;
            cavityRate = nextCavityRate;
            // A node without branch ends keeps its pressure itself
            if (HoldsOwnPressure)
                ownPressure = nextOwnPressure;
            // ...and its temperature (stage 12; unchanged otherwise); the temperature of the new level is the current one
            ownTemperature = nextOwnTemperature;
            if (carriesTemperature)
                levelTemperature = Temperature;
        }

        // ------------------------------------------------------------------------------------------------
        // Transient temperature (stage 12), kept by the network's ThermalTransport
        // ------------------------------------------------------------------------------------------------

        /// <summary>True when the network carries a transient temperature through the node.</summary>
        internal bool CarriesTemperature => carriesTemperature;

        /// <summary>
        /// Temperature of what flows through the node [K]: the mixture of what flowed into it over the last step, which every
        /// conduit and link that the node feeds receives. With a prescribed temperature, <see cref="Temperature"/>.
        /// </summary>
        public double FlowTemperature => carriesTemperature ? flowTemperature : Temperature;

        /// <summary>Temperature of what the node's storage holds [K] (stage 12).</summary>
        internal double StorageTemperature
        {
            get => storageTemperature;
            set => storageTemperature = value;
        }

        /// <summary>Sets the temperature of what flows through the node [K].</summary>
        internal void SetFlowTemperature(double value) => flowTemperature = value;

        /// <summary>
        /// Temperature of what a mass-rate condition injects into the node [K] (stage 12), for example the mud the pump takes
        /// from the pits; null injects what flows through the node.
        /// </summary>
        public double? ExternalTemperature => double.IsNaN(externalTemperature) ? null : externalTemperature;

        /// <summary>Sets the temperature of what a mass-rate condition injects [K]; null for what flows through the node.</summary>
        public void SetExternalTemperature(double? temperature)
        {
            if (temperature is double value && (!(value > 0.0) || double.IsInfinity(value)))
                throw new ArgumentOutOfRangeException(nameof(temperature), "The temperature must be a positive absolute temperature.");
            externalTemperature = temperature ?? double.NaN;
        }

        /// <summary>Starts the temperatures of the node from the temperature it has now (a new state).</summary>
        internal void InitializeTemperature()
        {
            carriesTemperature = true;
            flowTemperature = Temperature;
            storageTemperature = Temperature;
            levelTemperature = Temperature;
        }

        /// <summary>The temperature of the current level after an event replaced the branches at the node.</summary>
        internal void RefreshLevelTemperature() => levelTemperature = Temperature;

        /// <summary>Before the hydraulic step: a node that holds its own fluid takes the temperature of what flows through it.</summary>
        internal void BeginThermalStep()
        {
            if (ownPvt != null && flowTemperature > 0.0)
                nextOwnTemperature = flowTemperature;
        }

        /// <summary>Solves the node pressure at the new level and sets the attached branch ends; for nodes without links.</summary>
        /// <param name="time">Time of the new level [s].</param>
        /// <param name="timeStep">Δt [s], for the storage term.</param>
        internal void Solve(double time, double timeStep)
        {
            // Density of the current level, the reference of the storage term
            double oldDensity = StorageReferenceDensity;
            if (HasPrescribedPressure)
            {
                // Pressure node: the pressure is given
                double prescribed = BoundaryCondition!.Evaluate(time);
                if (!(prescribed > 0.0) || double.IsInfinity(prescribed))
                    throw new InvalidOperationException($"Node '{Name}': the prescribed pressure {prescribed} Pa at t = {time} s is not a positive absolute pressure.");
                // Each branch end takes its velocity from its own characteristic at that pressure; sum the mass
                // rates that enter the node from the branches
                double inflow = 0.0;
                foreach (var (branch, end) in ends)
                {
                    double velocity = branch.SetEndPressure(end, prescribed);
                    double massRate = branch.EndDensity(end, prescribed) * branch.EndStepArea(end) * velocity;
                    inflow += end == FlowPathEnd.Outlet ? massRate : -massRate;
                }
                // What the node exchanges with the outside: whatever the storage takes, minus what the branches bring
                nextExternalMassRate = Storage(prescribed, oldDensity, timeStep).Rate - inflow;
                return;
            }

            // Mass-rate node (or junction or closed end, with zero rate): the external rate is given
            double externalMassRate = BoundaryCondition?.Evaluate(time) ?? 0.0;
            if (!double.IsFinite(externalMassRate))
                throw new InvalidOperationException($"Node '{Name}': the prescribed mass rate at t = {time} s is not finite.");
            nextExternalMassRate = externalMassRate;

            // Start from the end densities of the previous level
            Span<double> endDensity = ends.Count <= 16 ? stackalloc double[ends.Count] : new double[ends.Count];
            for (int k = 0; k < ends.Count; k++)
                endDensity[k] = ends[k].Branch.Density[ends[k].End == FlowPathEnd.Outlet ? ends[k].Branch.IntervalCount : 0];

            bool hasStorage = HasStorage;
            double nodePressure = double.NaN;
            double trialPressure = Pressure;
            // Fixed-point iteration: solve the node formula with the end densities frozen, recompute the densities
            // at the new pressure, repeat until the pressure no longer moves
            for (int iteration = 0; iteration < MaximumDensityIterations; iteration++)
            {
                // Node formula p_n = (Σ_out w·C⁺ − Σ_in w·C⁻ + ṁ_ext) / Σ w·Y, w = ρ_end·A: assemble numerator
                // and denominator over the branch ends
                double numerator = externalMassRate;
                double denominator = 0.0;
                for (int k = 0; k < ends.Count; k++)
                {
                    var (branch, end) = ends[k];
                    (double constant, double admittance) = branch.EndCharacteristic(end);
                    double weight = endDensity[k] * branch.EndStepArea(end);
                    numerator += end == FlowPathEnd.Outlet ? weight * constant : -weight * constant;
                    denominator += weight * admittance;
                }
                if (hasStorage)
                {
                    // Storage, linearised at the trial pressure: rate(p) ≈ rate(p_trial) + S·(p − p_trial), which
                    // adds S·p_trial − rate to the numerator and S to the denominator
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
                // Converged when the pressure changed by less than the tolerance since the previous pass
                if (Math.Abs(nodePressure - previous) <= DensityIterationTolerance * nodePressure)
                    break;
                // Densities at the branch ends at the new pressure, for the next pass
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
                // Cavity volume of the new level from the flows the branch ends carry at the vapour pressure
                (double volume, double rate) = CavityCandidate(BranchInflowAt(vapour), externalMassRate, oldDensity, timeStep);
                if (volume > 0.0)
                {
                    // The cavity persists: the node stays at the vapour pressure and the ends take their
                    // velocities from their characteristics there
                    nextCavityVolume = volume;
                    nextCavityRate = rate;
                    foreach (var (branch, end) in ends)
                        branch.SetEndPressure(end, vapour);
                    return;
                }
                // Refilled within the step: the cavity collapses and the liquid solution applies, floored at p_v
                nodePressure = Math.Max(nodePressure, vapour);
            }
            if (!(nodePressure > 0.0))
                throw new InvalidOperationException($"Node '{Name}': the pressure {nodePressure} Pa at t = {time} s is not a positive absolute pressure.");
            // Liquid node: every end takes the node pressure, and its velocity from its own characteristic
            foreach (var (branch, end) in ends)
                branch.SetEndPressure(end, nodePressure);
        }
    }
}
