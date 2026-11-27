using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>Grid and wall settings of a circulation system (section 3.5 of the integration plan).</summary>
    /// <remarks>
    /// The grid follows from the time step: each conduit gets Δs = (|u| + c)·Δt_h/Cr_target for the largest
    /// characteristic speed expected in it. The sound speed of a drilling fluid changes a lot with temperature
    /// (from about 1900 m/s for cold mud at the surface to about 1100 m/s at 100 °C for the default fluid), so
    /// one spacing for a whole string would either violate the CFL condition near the surface or run at a low
    /// Courant number at depth, where linear interpolation damps waves strongly. The circulation system
    /// therefore splits long sections into conduits within which c varies by at most
    /// <see cref="MaximumSoundSpeedRatio"/>, each with its own spacing.
    /// </remarks>
    public sealed class HydraulicGridSettings
    {
        /// <summary>Hydraulic time step Δt_h the grid is derived from [s].</summary>
        public required double TimeStep { get; init; }

        /// <summary>Cr_target in (0, 1].</summary>
        public double TargetCourantNumber { get; init; } = HydraulicTimeStepping.DefaultTargetCourantNumber;

        /// <summary>|u| expected on top of the sound speed when the grid is designed [m/s].</summary>
        public double VelocityMargin { get; init; }

        /// <summary>Largest ratio c_max/c_min inside one conduit.</summary>
        public double MaximumSoundSpeedRatio { get; init; } = 1.05;

        /// <summary>Roughness of the string bore [m].</summary>
        public double StringRoughness { get; init; } = 4.6e-5;

        /// <summary>Roughness of the annulus walls [m].</summary>
        public double AnnulusRoughness { get; init; } = 4.6e-5;

        /// <summary>Grid spacing for a sound speed: (|u| + c)·Δt_h/Cr [m].</summary>
        public double GridSpacing(double soundSpeed) => (soundSpeed + VelocityMargin) * TimeStep / TargetCourantNumber;

        /// <summary>Shortest conduit, two grid intervals at the target Courant number [m]. Shorter passages are lumped.</summary>
        public double MinimumConduitLength(double soundSpeed) => 2.0 * GridSpacing(soundSpeed);

        /// <summary>Number of intervals of a conduit of length L: the grid rule of section 3.5, two at least.</summary>
        public int IntervalCount(double length, double soundSpeed) =>
            Math.Max(2, HydraulicTimeStepping.IntervalCount(length, soundSpeed + VelocityMargin, TimeStep, TargetCourantNumber));
    }

    /// <summary>What a circulation system is made of.</summary>
    public sealed class CirculationSystemDefinition
    {
        /// <summary>Hydraulic geometry of the drill string.</summary>
        public required DrillStringHydraulicGeometry String { get; init; }

        /// <summary>
        /// Annular sections from the bit to the outlet. Null for the drill-string interior alone (stage 2), where
        /// <see cref="Outlet"/> prescribes the annulus pressure at the bit.
        /// </summary>
        public IReadOnlyList<AnnularSection>? Annulus { get; init; }

        /// <summary>MD of the bottom of the hole [m]; the open hole below the bit reaches it.</summary>
        public double HoleDepth { get; init; }

        /// <summary>Casing or hole inner diameter at an MD [m], for the open hole below the bit.</summary>
        public Func<double, double>? HoleDiameterAt { get; init; }

        /// <summary>TVD at an MD [m].</summary>
        public required Func<double, double> VerticalDepthAt { get; init; }

        /// <summary>Closure laws.</summary>
        public required HydraulicSubModels SubModels { get; init; }

        /// <summary>Grid settings.</summary>
        public required HydraulicGridSettings Grid { get; init; }

        /// <summary>Pump: a mass rate into the top of the string, positive into the network.</summary>
        public required IHydraulicBoundaryCondition Pump { get; init; }

        /// <summary>Pressure at the annulus outlet, or at the bit outside the string when there is no annulus.</summary>
        public required IHydraulicBoundaryCondition Outlet { get; init; }

        /// <summary>Discharge coefficient of the bit nozzles.</summary>
        public double BitDischargeCoefficient { get; init; } = Orifice.DefaultDischargeCoefficient;
    }

    /// <summary>A quantity tabulated against measured depth, interpolated linearly and held constant outside.</summary>
    public sealed class DepthProfile
    {
        private readonly double[] depth;
        private readonly double[] value;

        /// <param name="depth">MDs [m], in any order.</param>
        /// <param name="value">Values at those MDs.</param>
        public DepthProfile(IReadOnlyList<double> depth, IReadOnlyList<double> value)
        {
            ArgumentNullException.ThrowIfNull(depth);
            ArgumentNullException.ThrowIfNull(value);
            if (depth.Count == 0 || depth.Count != value.Count)
                throw new ArgumentException("A depth profile needs as many values as depths, at least one.");
            int[] order = Enumerable.Range(0, depth.Count).OrderBy(i => depth[i]).ToArray();
            this.depth = order.Select(i => depth[i]).ToArray();
            this.value = order.Select(i => value[i]).ToArray();
        }

        /// <summary>Value at an MD.</summary>
        public double At(double measuredDepth)
        {
            if (measuredDepth <= depth[0])
                return value[0];
            if (measuredDepth >= depth[^1])
                return value[^1];
            int upper = Array.BinarySearch(depth, measuredDepth);
            if (upper >= 0)
                return value[upper];
            upper = ~upper;
            double fraction = (measuredDepth - depth[upper - 1]) / (depth[upper] - depth[upper - 1]);
            return value[upper - 1] + fraction * (value[upper] - value[upper - 1]);
        }

        /// <summary>Largest value over [top, bottom], tabulated points and ends included.</summary>
        public double MaximumOver(double top, double bottom)
        {
            double maximum = Math.Max(At(top), At(bottom));
            for (int i = 0; i < depth.Length; i++)
            {
                if (depth[i] > top && depth[i] < bottom)
                    maximum = Math.Max(maximum, value[i]);
            }
            return maximum;
        }
    }

    /// <summary>
    /// A piece of a flow path along the well between two MDs: a conduit, or a lumped element whose pressure is
    /// interpolated between its nodes.
    /// </summary>
    public sealed class PathSegment
    {
        internal PathSegment(double topDepth, double bottomDepth, double area, ConduitBranch? branch, HydraulicLink? link, bool downward)
        {
            TopDepth = topDepth;
            BottomDepth = bottomDepth;
            Area = area;
            Branch = branch;
            Link = link;
            Downward = downward;
        }

        /// <summary>MD of the top [m].</summary>
        public double TopDepth { get; }

        /// <summary>MD of the bottom [m].</summary>
        public double BottomDepth { get; }

        /// <summary>Flow area [m²].</summary>
        public double Area { get; }

        /// <summary>The conduit, or null for a lumped element.</summary>
        public ConduitBranch? Branch { get; }

        /// <summary>The lumped element, or null for a conduit.</summary>
        public HydraulicLink? Link { get; }

        /// <summary>True when the abscissa and the normal flow run downwards (string, open hole).</summary>
        public bool Downward { get; }

        /// <summary>Node at the top of a lumped element.</summary>
        private HydraulicNode? TopNode => Link == null ? null : Downward ? Link.Node1 : Link.Node2;

        /// <summary>Node at the bottom of a lumped element.</summary>
        private HydraulicNode? BottomNode => Link == null ? null : Downward ? Link.Node2 : Link.Node1;

        private double Abscissa(double measuredDepth) => Downward ? measuredDepth - TopDepth : BottomDepth - measuredDepth;

        private double Fraction(double measuredDepth) =>
            BottomDepth > TopDepth ? Math.Clamp((measuredDepth - TopDepth) / (BottomDepth - TopDepth), 0.0, 1.0) : 0.0;

        /// <summary>Pressure at an MD inside the segment [Pa].</summary>
        public double PressureAt(double measuredDepth)
        {
            if (Branch != null)
                return Branch.PressureAt(Abscissa(measuredDepth));
            double fraction = Fraction(measuredDepth);
            return (1.0 - fraction) * TopNode!.Pressure + fraction * BottomNode!.Pressure;
        }

        /// <summary>Density at an MD inside the segment [kg/m³].</summary>
        public double DensityAt(double measuredDepth)
        {
            if (Branch != null)
                return Branch.DensityAt(Abscissa(measuredDepth));
            double fraction = Fraction(measuredDepth);
            return (1.0 - fraction) * TopNode!.Density + fraction * BottomNode!.Density;
        }

        /// <summary>Velocity at an MD, positive in the direction of normal circulation [m/s].</summary>
        public double VelocityAt(double measuredDepth)
        {
            if (Branch != null)
                return Branch.VelocityAt(Abscissa(measuredDepth));
            return Link!.MassRate / (DensityAt(measuredDepth) * Area);
        }
    }

    /// <summary>
    /// The circulation path of a well as a hydraulic network (sections 3.3 and 5 of the integration plan): the
    /// string interior from the pump to the bit nozzles, and, in the U-tube of stage 3, the annulus up to the
    /// wellhead and the open hole below the bit.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Topology.</b> Each path is a chain of items between nodes. A section at least
    /// <see cref="HydraulicGridSettings.MinimumConduitLength"/> long is a conduit; consecutive shorter sections
    /// form one lumped element in series (tools by their pressure-loss constants when given, otherwise by the
    /// geometric friction of their cross-section). The bit nozzles are an <see cref="Orifice"/> between node N1
    /// above the nozzles and node N2 outside the bit. N2 joins the annulus and the open hole; an open hole
    /// shorter than a conduit is a lumped storage at N2 (stage 3, step 4). Nodes that no conduit reaches hold
    /// their own pressure.
    /// </para>
    /// <para>
    /// <b>Initial state.</b> <see cref="InitializeSteadyState"/> marches around the loop at a constant mass
    /// rate: down the annulus from the outlet pressure, across the bit, up the string to the pump, through the
    /// closures of the transient model; the open hole is at rest.
    /// </para>
    /// </remarks>
    public sealed class CirculationSystem
    {
        private readonly List<Item> stringItems;
        private readonly List<Item> annulusItems;
        private readonly HydraulicNode[] stringNodes;
        private readonly HydraulicNode[] annulusNodes;
        private readonly CirculationSystemDefinition definition;
        private readonly SteadyStateMarch march;

        /// <summary>An item of a path: a conduit or a lumped element between two nodes.</summary>
        private sealed record Item(double TopDepth, double BottomDepth, double Area, ConduitBranch? Branch, ResistanceElement? Element, string Name)
        {
            public HydraulicLink? Link { get; set; }
        }

        private CirculationSystem(CirculationSystemDefinition definition)
        {
            this.definition = definition;
            march = new SteadyStateMarch(definition.SubModels);
            HydraulicGridSettings grid = definition.Grid;
            HydraulicSubModels subModels = definition.SubModels;
            DrillStringHydraulicGeometry drillString = definition.String;
            Func<double, double> tvd = definition.VerticalDepthAt;
            (StringSoundSpeed, AnnulusSoundSpeed) = ReferenceSoundSpeeds();

            // String interior, from the top of the string to the component above the bit
            var stringSections = drillString.Components
                .Select(c =>
                {
                    if (!(c.InnerDiameter > 0.0))
                        throw new ArgumentException($"Drill-string component '{c.Name}' has no inner diameter.");
                    return (c.TopDepth, c.BottomDepth, Diameter: c.InnerDiameter, Inner: 0.0, Loss: c.InteriorLossCoefficient, c.Name, Component: (StringComponentSection?)c);
                })
                .ToList();
            stringItems = Itemize(stringSections, downward: true, FlowGeometry.Pipe, grid.StringRoughness, StringSoundSpeed);

            // Open hole below the bit, designed for the sound speed at the bit, the largest along it
            double openHoleLength = definition.HoleDepth - drillString.BitDepth;
            double openHoleDiameter = 0.0;
            if (openHoleLength > 1e-6)
            {
                if (definition.HoleDiameterAt == null)
                    throw new ArgumentException("The hole diameter is needed for the open hole below the bit.");
                openHoleDiameter = AnnulusHydraulicGeometry.EquivalentHoleDiameter(definition.HoleDiameterAt, drillString.BitDepth, definition.HoleDepth);
            }
            double bitSoundSpeed = AnnulusSoundSpeed.At(drillString.BitDepth);
            bool openHoleConduit = definition.Annulus != null && openHoleLength >= grid.MinimumConduitLength(bitSoundSpeed);
            OpenHoleStorageVolume = definition.Annulus != null && openHoleLength > 1e-6 && !openHoleConduit
                ? 0.25 * Math.PI * openHoleDiameter * openHoleDiameter * openHoleLength
                : 0.0;

            // Nodes along the string: N0 (pump), junctions, N1 above the nozzles, then N2 outside the bit
            PumpNode = new HydraulicNode("pump", definition.Pump);
            BitOutletNode = definition.Annulus == null
                ? new HydraulicNode("bit (annulus side)", definition.Outlet)
                : new HydraulicNode("bit (annulus side)", null, OpenHoleStorageVolume);
            stringNodes = new HydraulicNode[stringItems.Count + 1];
            stringNodes[0] = PumpNode;
            for (int k = 1; k < stringItems.Count; k++)
                stringNodes[k] = new HydraulicNode($"string at {stringItems[k].TopDepth:F1} m");
            stringNodes[^1] = new HydraulicNode("bit (string side)");
            BitInletNode = stringNodes[^1];
            Connect(stringItems, stringNodes, downward: true);
            BitOrifice = new Orifice(drillString.BitTotalFlowArea, definition.BitDischargeCoefficient);
            BitLink = new HydraulicLink("bit nozzles", BitOrifice, BitInletNode, BitOutletNode);

            var links = new List<HydraulicLink>();
            links.AddRange(stringItems.Where(item => item.Link != null).Select(item => item.Link!));
            links.Add(BitLink);

            // Annulus from the bit to the outlet, and the open hole
            if (definition.Annulus != null)
            {
                var annularSections = definition.Annulus
                    .Select(a => (a.TopDepth, a.BottomDepth, Diameter: a.HoleDiameter, Inner: a.StringOuterDiameter, Loss: a.DistributedLossCoefficient, a.Name, Component: (StringComponentSection?)null))
                    .ToList();
                annulusItems = Itemize(annularSections, downward: false, FlowGeometry.Annulus, grid.AnnulusRoughness, AnnulusSoundSpeed);
                annulusNodes = new HydraulicNode[annulusItems.Count + 1];
                annulusNodes[0] = BitOutletNode;
                for (int k = 1; k < annulusItems.Count; k++)
                    annulusNodes[k] = new HydraulicNode($"annulus at {annulusItems[k].BottomDepth:F1} m");
                annulusNodes[^1] = new HydraulicNode("annulus outlet", definition.Outlet);
                OutletNode = annulusNodes[^1];
                Connect(annulusItems, annulusNodes, downward: false);
                links.AddRange(annulusItems.Where(item => item.Link != null).Select(item => item.Link!));

                if (openHoleConduit)
                {
                    var path = FlowPath.Downward(tvd, drillString.BitDepth, definition.HoleDepth);
                    OpenHole = new ConduitBranch("open hole", ConduitGeometry.Pipe(path, openHoleDiameter, grid.AnnulusRoughness), grid.IntervalCount(openHoleLength, bitSoundSpeed), subModels);
                    BitOutletNode.Connect(OpenHole, FlowPathEnd.Inlet);
                    HoleBottomNode = new HydraulicNode("hole bottom", new ClosedEndBoundaryCondition()).Connect(OpenHole, FlowPathEnd.Outlet);
                }
            }
            else
            {
                annulusItems = new List<Item>();
                annulusNodes = new[] { BitOutletNode };
                OutletNode = BitOutletNode;
            }

            // Nodes that no conduit reaches hold their own pressure
            foreach (HydraulicNode node in AllNodes())
            {
                if (node.HoldsOwnPressure)
                {
                    double depth = NodeMeasuredDepth(node);
                    double z = tvd(depth);
                    double temperature = subModels.Thermal.Evaluate(new ThermalContext { VerticalDepth = z, VerticalDepthGradient = 1.0, Time = 0.0 }).Temperature;
                    node.WithFluid(subModels.LiquidPvt, temperature, z);
                    node.InitializePressure(HydraulicConventions.AtmosphericPressure);
                }
            }

            var branches = stringItems.Concat(annulusItems).Where(item => item.Branch != null).Select(item => item.Branch!).ToList();
            if (OpenHole != null)
                branches.Add(OpenHole);
            var nodes = AllNodes().ToList();
            Network = new HydraulicNetwork(branches, nodes, links, grid.TargetCourantNumber);
            StringPath = stringItems.Select(item => Segment(item, downward: true)).ToList();
            AnnulusPath = annulusItems.Select(item => Segment(item, downward: false)).ToList();
        }

        /// <summary>Builds the network of a circulation system.</summary>
        public static CirculationSystem Build(CirculationSystemDefinition definition)
        {
            ArgumentNullException.ThrowIfNull(definition);
            if (definition.Pump.Kind != HydraulicBoundaryKind.MassRate)
                throw new ArgumentException("The pump must prescribe a mass rate.", nameof(definition));
            if (definition.Outlet.Kind != HydraulicBoundaryKind.Pressure)
                throw new ArgumentException("The outlet must prescribe a pressure.", nameof(definition));
            return new CirculationSystem(definition);
        }

        /// <summary>The network.</summary>
        public HydraulicNetwork Network { get; }

        /// <summary>N0, the pump at the top of the string.</summary>
        public HydraulicNode PumpNode { get; }

        /// <summary>N1, inside the string above the nozzles.</summary>
        public HydraulicNode BitInletNode { get; }

        /// <summary>N2, outside the bit; it holds the prescribed annulus pressure when there is no annulus.</summary>
        public HydraulicNode BitOutletNode { get; }

        /// <summary>N3, the annulus outlet; <see cref="BitOutletNode"/> when there is no annulus.</summary>
        public HydraulicNode OutletNode { get; }

        /// <summary>Closed end at the bottom of an open hole long enough to be a conduit; null otherwise.</summary>
        public HydraulicNode? HoleBottomNode { get; }

        /// <summary>The bit nozzles, from N1 to N2.</summary>
        public HydraulicLink BitLink { get; }

        /// <summary>The orifice of the bit nozzles.</summary>
        public Orifice BitOrifice { get; }

        /// <summary>The open hole below the bit when it is a conduit; null otherwise.</summary>
        public ConduitBranch? OpenHole { get; }

        /// <summary>Volume of an open hole lumped into storage at N2 [m³]; zero otherwise.</summary>
        public double OpenHoleStorageVolume { get; }

        /// <summary>Nodes along the string, from the pump N0 to N1 above the nozzles.</summary>
        public IReadOnlyList<HydraulicNode> StringNodes => stringNodes;

        /// <summary>Nodes along the annulus, from N2 outside the bit to the outlet; only N2 without annulus.</summary>
        public IReadOnlyList<HydraulicNode> AnnulusNodes => annulusNodes;

        /// <summary>The string interior from the top to N1.</summary>
        public IReadOnlyList<PathSegment> StringPath { get; }

        /// <summary>The annulus from N2 to the outlet; empty without annulus.</summary>
        public IReadOnlyList<PathSegment> AnnulusPath { get; }

        /// <summary>MD of the bit [m].</summary>
        public double BitDepth => definition.String.BitDepth;

        /// <summary>MD of the top of the string [m].</summary>
        public double StringTopDepth => definition.String.TopDepth;

        /// <summary>MD of the annulus outlet [m]; the bit depth without annulus.</summary>
        public double OutletDepth => annulusItems.Count > 0 ? annulusItems[^1].TopDepth : BitDepth;

        /// <summary>Pressure inside the string at an MD, clamped to the string [Pa].</summary>
        public double StringPressureAt(double measuredDepth) => Find(StringPath, measuredDepth).PressureAt(measuredDepth);

        /// <summary>Velocity inside the string at an MD, positive downwards [m/s].</summary>
        public double StringVelocityAt(double measuredDepth) => Find(StringPath, measuredDepth).VelocityAt(measuredDepth);

        /// <summary>Density inside the string at an MD [kg/m³].</summary>
        public double StringDensityAt(double measuredDepth) => Find(StringPath, measuredDepth).DensityAt(measuredDepth);

        /// <summary>Pressure in the annulus at an MD, clamped to the annulus [Pa]; NaN without annulus.</summary>
        public double AnnulusPressureAt(double measuredDepth) => AnnulusPath.Count == 0 ? double.NaN : Find(AnnulusPath, measuredDepth).PressureAt(measuredDepth);

        /// <summary>Velocity in the annulus at an MD, positive upwards [m/s]; NaN without annulus.</summary>
        public double AnnulusVelocityAt(double measuredDepth) => AnnulusPath.Count == 0 ? double.NaN : Find(AnnulusPath, measuredDepth).VelocityAt(measuredDepth);

        /// <summary>Density in the annulus at an MD [kg/m³]; NaN without annulus.</summary>
        public double AnnulusDensityAt(double measuredDepth) => AnnulusPath.Count == 0 ? double.NaN : Find(AnnulusPath, measuredDepth).DensityAt(measuredDepth);

        /// <summary>
        /// Steady circulation at a constant mass rate (stage 2 step 7 and stage 3 step 6 of the plan): from the
        /// outlet pressure down the annulus, across the bit and up the string, with the open hole at rest.
        /// The boundary conditions should give this rate and this outlet pressure at <paramref name="time"/>.
        /// </summary>
        /// <param name="massRate">Pumped mass rate [kg/s].</param>
        /// <param name="time">Time of the state [s].</param>
        public void InitializeSteadyState(double massRate, double time)
        {
            if (!double.IsFinite(massRate))
                throw new ArgumentOutOfRangeException(nameof(massRate), "The mass rate must be finite.");
            double pressure = definition.Outlet.Evaluate(time);
            if (!(pressure > 0.0))
                throw new InvalidOperationException($"The outlet pressure {pressure} Pa at t = {time} s is not a positive absolute pressure.");
            if (OutletNode.HoldsOwnPressure)
                OutletNode.InitializePressure(pressure);

            // Annulus, from the outlet down to N2: items run upwards from node k to node k + 1
            for (int k = annulusItems.Count - 1; k >= 0; k--)
            {
                Item item = annulusItems[k];
                if (item.Branch != null)
                {
                    item.Branch.InitializeSteadyFlow(massRate, pressure, FlowPathEnd.Outlet, time);
                    pressure = item.Branch.EndPressure(FlowPathEnd.Inlet);
                }
                else
                {
                    pressure = UpstreamPressure(item, massRate, pressure, upstreamDepth: item.BottomDepth, downstreamDepth: item.TopDepth, time);
                }
                if (annulusNodes[k].HoldsOwnPressure)
                    annulusNodes[k].InitializePressure(pressure);
            }
            if (BitOutletNode.HoldsOwnPressure)
                BitOutletNode.InitializePressure(pressure);
            OpenHole?.InitializeAtRest(pressure, FlowPathEnd.Inlet, time);

            // Bit nozzles
            double bitTemperature = TemperatureAt(BitDepth, time);
            pressure = march.UpstreamPressureOfElement(BitOrifice, massRate, pressure, 0.0, bitTemperature);
            if (BitInletNode.HoldsOwnPressure)
                BitInletNode.InitializePressure(pressure);

            // String, from N1 up to the pump: items run downwards from node k to node k + 1
            for (int k = stringItems.Count - 1; k >= 0; k--)
            {
                Item item = stringItems[k];
                if (item.Branch != null)
                {
                    item.Branch.InitializeSteadyFlow(massRate, pressure, FlowPathEnd.Outlet, time);
                    pressure = item.Branch.EndPressure(FlowPathEnd.Inlet);
                }
                else
                {
                    pressure = UpstreamPressure(item, massRate, pressure, upstreamDepth: item.TopDepth, downstreamDepth: item.BottomDepth, time);
                }
                if (stringNodes[k].HoldsOwnPressure)
                    stringNodes[k].InitializePressure(pressure);
            }

            Network.Synchronize(time);
            foreach (HydraulicLink link in Network.Links)
                link.InitializeMassRate(massRate);
            foreach (HydraulicNode node in Network.Nodes)
                node.Synchronize(time);
        }

        /// <summary>Everything at rest, in hydrostatic balance with the outlet pressure.</summary>
        /// <param name="time">Time of the state [s].</param>
        public void InitializeAtRest(double time) => InitializeSteadyState(0.0, time);

        private double UpstreamPressure(Item item, double massRate, double downstreamPressure, double upstreamDepth, double downstreamDepth, double time)
        {
            double z1 = definition.VerticalDepthAt(upstreamDepth);
            double z2 = definition.VerticalDepthAt(downstreamDepth);
            double temperature = TemperatureAt(0.5 * (upstreamDepth + downstreamDepth), time);
            return march.UpstreamPressureOfElement(item.Element!, massRate, downstreamPressure, z2 - z1, temperature);
        }

        private double TemperatureAt(double measuredDepth, double time) =>
            definition.SubModels.Thermal.Evaluate(new ThermalContext { VerticalDepth = definition.VerticalDepthAt(measuredDepth), VerticalDepthGradient = 1.0, Time = time }).Temperature;

        private IEnumerable<HydraulicNode> AllNodes()
        {
            foreach (HydraulicNode node in stringNodes)
                yield return node;
            if (!ReferenceEquals(BitOutletNode, stringNodes[^1]))
                yield return BitOutletNode;
            for (int k = 1; k < annulusNodes.Length; k++)
                yield return annulusNodes[k];
            if (HoleBottomNode != null)
                yield return HoleBottomNode;
        }

        private double NodeMeasuredDepth(HydraulicNode node)
        {
            int index = Array.IndexOf(stringNodes, node);
            if (index >= 0)
                return index < stringItems.Count ? stringItems[index].TopDepth : BitDepth;
            if (ReferenceEquals(node, BitOutletNode))
                return BitDepth;
            index = Array.IndexOf(annulusNodes, node);
            if (index > 0)
                return annulusItems[index - 1].TopDepth;
            return definition.HoleDepth;
        }

        /// <summary>
        /// Items of a path: sections of at least the minimum conduit length for their sound speed become
        /// conduits, split where the sound speed changes by more than the grid settings allow; runs of shorter
        /// sections become one lumped element. When no section is long enough, the longest is a conduit anyway,
        /// and the network takes more sub-steps.
        /// </summary>
        private List<Item> Itemize(
            List<(double TopDepth, double BottomDepth, double Diameter, double Inner, double Loss, string Name, StringComponentSection? Component)> sections,
            bool downward, FlowGeometry crossSection, double roughness, DepthProfile soundSpeed)
        {
            HydraulicGridSettings grid = definition.Grid;
            // Order along the flow: downwards for the string, upwards for the annulus
            var ordered = downward ? sections.OrderBy(s => s.TopDepth).ToList() : sections.OrderByDescending(s => s.BottomDepth).ToList();
            ordered.RemoveAll(s => !(s.BottomDepth - s.TopDepth > 1e-9));
            if (ordered.Count == 0)
                throw new ArgumentException("A flow path has no section.");
            bool[] isConduit = ordered.Select(s => s.BottomDepth - s.TopDepth >= grid.MinimumConduitLength(soundSpeed.MaximumOver(s.TopDepth, s.BottomDepth))).ToArray();
            if (!isConduit.Any(c => c))
                isConduit[Enumerable.Range(0, ordered.Count).MaxBy(i => ordered[i].BottomDepth - ordered[i].TopDepth)] = true;

            HydraulicSubModels subModels = definition.SubModels;
            Func<double, double> tvd = definition.VerticalDepthAt;
            var items = new List<Item>();
            var pending = new List<(ResistanceElement Element, double Top, double Bottom, double Volume)>();
            void FlushPending()
            {
                if (pending.Count == 0)
                    return;
                ResistanceElement element = pending.Count == 1 ? pending[0].Element : new SeriesElement(pending.Select(p => p.Element));
                double top = pending.Min(p => p.Top), bottom = pending.Max(p => p.Bottom);
                double area = pending.Sum(p => p.Volume) / (bottom - top);
                items.Add(new Item(top, bottom, area, null, element, string.Join(", ", pending.Select(p => p.Element is ToolPressureLoss ? "tool" : "friction"))));
                pending.Clear();
            }

            for (int i = 0; i < ordered.Count; i++)
            {
                var s = ordered[i];
                double length = s.BottomDepth - s.TopDepth;
                bool annulus = crossSection == FlowGeometry.Annulus && s.Inner > 0.0;
                double area = 0.25 * Math.PI * (s.Diameter * s.Diameter - (annulus ? s.Inner * s.Inner : 0.0));
                if (isConduit[i])
                {
                    FlushPending();
                    var chunks = Chunks(s.TopDepth, s.BottomDepth, soundSpeed);
                    if (!downward)
                        chunks.Reverse();
                    foreach (var (top, bottom, chunkSoundSpeed) in chunks)
                    {
                        FlowPath path = downward ? FlowPath.Downward(tvd, top, bottom) : FlowPath.Upward(tvd, bottom, top);
                        ConduitGeometry geometry = ConduitGeometry.PipeOrAnnulus(path, s.Diameter, annulus ? s.Inner : 0.0, roughness, s.Loss);
                        string name = $"{(downward ? "string" : "annulus")}: {s.Name} {top:F0}–{bottom:F0} m";
                        items.Add(new Item(top, bottom, area, new ConduitBranch(name, geometry, grid.IntervalCount(bottom - top, chunkSoundSpeed), subModels), null, name));
                    }
                }
                else
                {
                    ResistanceElement element;
                    StringComponentSection? component = s.Component;
                    if (component != null && component.HasPressureLossConstants)
                    {
                        element = new ToolPressureLoss(component.LowFlowRateConstant ?? component.HighFlowRateConstant!.Value, component.HighFlowRateConstant, component.ThresholdFlowRate, area * length);
                    }
                    else
                    {
                        FlowGeometry geometryKind = annulus ? FlowGeometry.Annulus : FlowGeometry.Pipe;
                        element = new ConduitFrictionElement(geometryKind, s.Diameter, annulus ? s.Inner : 0.0, length, roughness,
                            subModels.FrictionFor(geometryKind), subModels.Rheology, s.Loss);
                    }
                    pending.Add((element, s.TopDepth, s.BottomDepth, area * length));
                }
            }
            FlushPending();
            return items;
        }

        /// <summary>
        /// Splits [top, bottom] into conduits within which the sound speed varies by at most the ratio of the
        /// grid settings; each piece holds at least ten grid intervals. Returns the pieces from the top, with
        /// their largest sound speed.
        /// </summary>
        private List<(double Top, double Bottom, double SoundSpeed)> Chunks(double top, double bottom, DepthProfile soundSpeed)
        {
            const double sampling = 5.0;
            HydraulicGridSettings grid = definition.Grid;
            var chunks = new List<(double, double, double)>();
            double start = top;
            double low = soundSpeed.At(top), high = low;
            double depth = top;
            while (depth < bottom)
            {
                depth = Math.Min(depth + sampling, bottom);
                double value = soundSpeed.At(depth);
                double newLow = Math.Min(low, value), newHigh = Math.Max(high, value);
                double minimumPiece = 10.0 * grid.GridSpacing(newHigh);
                if (newHigh > grid.MaximumSoundSpeedRatio * newLow && depth - start >= minimumPiece && bottom - depth >= minimumPiece)
                {
                    chunks.Add((start, depth, newHigh));
                    start = depth;
                    low = high = value;
                }
                else
                {
                    low = newLow;
                    high = newHigh;
                }
            }
            chunks.Add((start, bottom, high));
            return chunks;
        }

        /// <summary>
        /// Sound speed along the string and the annulus for the fluid at rest, from the outlet pressure: the
        /// reference of the grid design (section 3.5 of the plan).
        /// </summary>
        private (DepthProfile String, DepthProfile Annulus) ReferenceSoundSpeeds()
        {
            const double sampling = 10.0;
            HydraulicSubModels subModels = definition.SubModels;
            var rest = new SteadyStateMarch(subModels.LiquidPvt, subModels.Thermal);
            double outletPressure = definition.Outlet.Evaluate(0.0);
            if (!(outletPressure > 0.0) || double.IsInfinity(outletPressure))
                outletPressure = HydraulicConventions.AtmosphericPressure;
            double bitDepth = definition.String.BitDepth;
            double top = definition.String.TopDepth;

            DepthProfile SoundSpeedAlong(FlowPath path, double boundaryPressure, bool upward, double from)
            {
                int count = Math.Max(2, (int)Math.Ceiling(path.Length / sampling) + 1);
                double[] s = Enumerable.Range(0, count).Select(k => k == count - 1 ? path.Length : k * path.Length / (count - 1)).ToArray();
                // Both paths have their known pressure at s = L: the outlet of the annulus, the bit for the string
                FlowPathProfile profile = rest.AtRest(path, s, boundaryPressure, FlowPathEnd.Outlet);
                double[] depth = s.Select(value => upward ? from - value : from + value).ToArray();
                double[] c = Enumerable.Range(0, count).Select(k =>
                {
                    var state = subModels.LiquidPvt.Evaluate(profile.Pressure[k], profile.Temperature[k]);
                    return subModels.SoundSpeed.SoundSpeed(new SubModels.SoundSpeed.SoundSpeedContext { Density = state.Density, DensityPressureDerivative = state.DensityPressureDerivative });
                }).ToArray();
                return new DepthProfile(depth, c);
            }

            double bitPressure = outletPressure;
            DepthProfile annulus;
            if (definition.Annulus != null && definition.Annulus.Count > 0)
            {
                double outletDepth = definition.Annulus.Min(section => section.TopDepth);
                FlowPath path = FlowPath.Upward(definition.VerticalDepthAt, bitDepth, outletDepth);
                annulus = SoundSpeedAlong(path, outletPressure, upward: true, from: bitDepth);
                bitPressure = rest.AtRest(path, new[] { 0.0 }, outletPressure, FlowPathEnd.Outlet).Pressure[0];
            }
            else
            {
                annulus = new DepthProfile(new[] { bitDepth }, new[] { 0.0 });
            }
            DepthProfile drillString = SoundSpeedAlong(FlowPath.Downward(definition.VerticalDepthAt, top, bitDepth), bitPressure, upward: false, from: top);
            if (definition.Annulus == null)
                annulus = drillString;
            return (drillString, annulus);
        }

        /// <summary>Reference sound speed along the string interior, fluid at rest [m/s] against MD.</summary>
        public DepthProfile StringSoundSpeed { get; }

        /// <summary>Reference sound speed along the annulus, fluid at rest [m/s] against MD.</summary>
        public DepthProfile AnnulusSoundSpeed { get; }

        /// <summary>Attaches the items of a path to its nodes: item k joins node k (upstream) to node k + 1.</summary>
        private void Connect(List<Item> items, HydraulicNode[] nodes, bool downward)
        {
            for (int k = 0; k < items.Count; k++)
            {
                Item item = items[k];
                if (item.Branch != null)
                {
                    nodes[k].Connect(item.Branch, FlowPathEnd.Inlet);
                    nodes[k + 1].Connect(item.Branch, FlowPathEnd.Outlet);
                }
                else
                {
                    double upstreamDepth = downward ? item.TopDepth : item.BottomDepth;
                    double downstreamDepth = downward ? item.BottomDepth : item.TopDepth;
                    double change = definition.VerticalDepthAt(downstreamDepth) - definition.VerticalDepthAt(upstreamDepth);
                    item.Link = new HydraulicLink(item.Name, item.Element!, nodes[k], nodes[k + 1], change);
                }
            }
        }

        private static PathSegment Segment(Item item, bool downward) =>
            new(item.TopDepth, item.BottomDepth, item.Area, item.Branch, item.Link, downward);

        private static PathSegment Find(IReadOnlyList<PathSegment> path, double measuredDepth)
        {
            PathSegment? shallowest = null, deepest = null;
            foreach (PathSegment segment in path)
            {
                if (measuredDepth >= segment.TopDepth && measuredDepth <= segment.BottomDepth)
                    return segment;
                if (shallowest == null || segment.TopDepth < shallowest.TopDepth)
                    shallowest = segment;
                if (deepest == null || segment.BottomDepth > deepest.BottomDepth)
                    deepest = segment;
            }
            return measuredDepth < shallowest!.TopDepth ? shallowest : deepest!;
        }
    }
}
