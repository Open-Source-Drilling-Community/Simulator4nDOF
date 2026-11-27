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
            if (ReferenceEquals(node1, node2))
                throw new ArgumentException($"Link '{name}' connects node '{node1.Name}' to itself.");
            if (!double.IsFinite(verticalDepthChange))
                throw new ArgumentOutOfRangeException(nameof(verticalDepthChange), "The vertical depth change must be finite.");
            if (element.Inertance != 0.0)
                throw new NotSupportedException($"Link '{name}': lumped inertance is not implemented; the compact criterion of section 3.5 neglects it.");
            VerticalDepthChange = verticalDepthChange;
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
        public double VerticalDepthChange { get; }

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

        internal double Temperature { get; set; }

        /// <summary>The element's flow at given node pressures, with the frozen fluid properties of the step.</summary>
        internal LumpedElementFlow Evaluate(double pressure1, double pressure2)
        {
            double head = Density * Constants.GravitationalAcceleration * VerticalDepthChange;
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
            Density = 0.5 * (Node1.Density + Node2.Density);
            Temperature = 0.5 * (Node1.Temperature + Node2.Temperature);
        }

        /// <summary>Sets the mass rate of the current level, for an initial state, and resets the cumulative mass.</summary>
        internal void InitializeMassRate(double massRate)
        {
            MassRate = massRate;
            NextMassRate = massRate;
            CumulativeMass = 0.0;
        }

        /// <summary>Recomputes the mass rate of the current level from the node pressures, for an initial state.</summary>
        internal void SynchronizeMassRate()
        {
            FreezeProperties();
            InitializeMassRate(Evaluate(Node1.Pressure, Node2.Pressure).MassRate);
        }

        internal void Commit(double timeStep)
        {
            CumulativeMass += 0.5 * timeStep * (MassRate + NextMassRate);
            MassRate = NextMassRate;
        }
    }
}
