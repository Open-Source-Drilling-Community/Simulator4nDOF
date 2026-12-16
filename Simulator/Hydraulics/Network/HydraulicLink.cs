using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// A lumped element placed between two network nodes (eq. 96–97 of Cayeux, OMAE2026-176602): the bit
    /// nozzles, a tool, or a passage too short to be a conduit. The mass rate is counted from node 1 to node 2.
    /// </summary>
    /// <remarks>
    /// The element sees the pressure difference corrected for the hydrostatic head of the fluid it holds:
    /// ṁ = ṁ_element(p₁ + ρ·g·Δz, p₂), with Δz = z₂ − z₁ the TVD change from node 1 to node 2. Its storage
    /// volume is shared equally by the two nodes.
    /// </remarks>
    public sealed class HydraulicLink
    {
        /// <param name="name">Name used in messages and outputs.</param>
        /// <param name="element">Lumped element.</param>
        /// <param name="node1">Node at which the mass rate leaves the link when it is negative.</param>
        /// <param name="node2">Node into which a positive mass rate flows.</param>
        /// <param name="verticalDepthChange">Δz = z₂ − z₁ [m].</param>
        public HydraulicLink(string name, ILumpedHydraulicElement element, HydraulicNode node1, HydraulicNode node2, double verticalDepthChange = 0.0)
        {
            Name = name ?? throw new ArgumentNullException(nameof(name));
            Element = element ?? throw new ArgumentNullException(nameof(element));
            Node1 = node1 ?? throw new ArgumentNullException(nameof(node1));
            Node2 = node2 ?? throw new ArgumentNullException(nameof(node2));
            // A link must join two different nodes
            if (ReferenceEquals(node1, node2))
                throw new ArgumentException($"Link '{name}' connects node '{node1.Name}' to itself.");
            if (!double.IsFinite(verticalDepthChange))
                throw new ArgumentOutOfRangeException(nameof(verticalDepthChange), "The vertical depth change must be finite.");
            // The node equations treat the element as quasi-steady (ṁ follows the pressures at once); an element
            // with an inertance L·dṁ/dt would need an extra state, which is not implemented
            if (element.Inertance != 0.0)
                throw new NotSupportedException($"Link '{name}': lumped inertance is not implemented; the compact criterion of section 3.5 neglects it.");
            VerticalDepthChange = verticalDepthChange;
            // Register the link with both nodes: they take it into their mass balance, their share of its
            // storage volume and the clustering of the network
            node1.Attach(this);
            node2.Attach(this);
        }

        /// <summary>Name of the link.</summary>
        public string Name { get; }

        /// <summary>Lumped element.</summary>
        public ILumpedHydraulicElement Element { get; }

        /// <summary>Upstream node for a positive mass rate.</summary>
        public HydraulicNode Node1 { get; }

        /// <summary>Downstream node for a positive mass rate.</summary>
        public HydraulicNode Node2 { get; }

        /// <summary>Δz = z₂ − z₁ [m].</summary>
        public double VerticalDepthChange { get; internal set; }

        /// <summary>Mass rate from node 1 to node 2 at the current level [kg/s].</summary>
        public double MassRate { get; private set; }

        /// <summary>Pressure difference p₁ − p₂ at the current level [Pa].</summary>
        public double PressureDifference => Node1.Pressure - Node2.Pressure;

        /// <summary>Mass carried from node 1 to node 2 since the state was set, trapezoidal in time [kg].</summary>
        public double CumulativeMass { get; private set; }

        /// <summary>Mass rate of the new level, set by the node solver.</summary>
        internal double NextMassRate { get; set; }

        /// <summary>Density and temperature of the fluid in the element, frozen during a step.</summary>
        internal double Density { get; set; }

        /// <summary>Temperature of the fluid in the element, frozen during a step [K].</summary>
        internal double Temperature { get; set; }

        /// <summary>The element's flow at given node pressures, with the frozen fluid properties of the step.</summary>
        internal LumpedElementFlow Evaluate(double pressure1, double pressure2)
        {
            // Hydrostatic head of the fluid column in the element from node 1 to node 2, ρ·g·Δz [Pa]: added to
            // p₁, so that a fluid at rest (p₂ = p₁ + ρ·g·Δz) gives no flow and the element only sees the
            // frictional pressure difference
            double head = Density * Constants.GravitationalAcceleration * VerticalDepthChange;
            // The element's law gives ṁ and its derivatives ∂ṁ/∂p₁ and ∂ṁ/∂p₂; the head is constant within the
            // step (frozen density), so the derivatives are also those with respect to the node pressures
            return Element.Evaluate(new LumpedElementContext
            {
                Pressure1 = pressure1 + head,
                Pressure2 = pressure2,
                Density = Density,
                Temperature = Temperature
            });
        }

        /// <summary>Freezes the fluid properties of the step from the two nodes at the current level.</summary>
        internal void FreezeProperties()
        {
            // Mean of the two nodes at the current level: held for the whole step, so that the element law and
            // its derivatives stay consistent through the Newton iterations of the node cluster
            Density = 0.5 * (Node1.Density + Node2.Density);
            Temperature = 0.5 * (Node1.Temperature + Node2.Temperature);
        }

        /// <summary>Sets the mass rate of the current level, for an initial state, and resets the cumulative mass.</summary>
        internal void InitializeMassRate(double massRate)
        {
            // Current and new level start equal, and the carried mass is counted from this state on
            MassRate = massRate;
            NextMassRate = massRate;
            CumulativeMass = 0.0;
        }

        /// <summary>Recomputes the mass rate of the current level from the node pressures, for an initial state.</summary>
        internal void SynchronizeMassRate()
        {
            // Fluid properties from the nodes as they are now, then the element law at the current node pressures
            FreezeProperties();
            InitializeMassRate(Evaluate(Node1.Pressure, Node2.Pressure).MassRate);
        }

        /// <summary>Makes the new level current, after adding the mass carried over the step.</summary>
        internal void Commit(double timeStep)
        {
            // Carried mass over the step, trapezoidal in time: ½·Δt·(ṁⁿ + ṁⁿ⁺¹); then the new rate becomes current
            CumulativeMass += 0.5 * timeStep * (MassRate + NextMassRate);
            MassRate = NextMassRate;
        }
    }
}
