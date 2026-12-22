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
        /// <remarks>
        /// The distance the fastest characteristic travels in Δt_h, divided by Cr_target: at this spacing the
        /// Courant number (|u| + c)·Δt_h/Δs equals Cr_target exactly.
        /// </remarks>
        public double GridSpacing(double soundSpeed) => (soundSpeed + VelocityMargin) * TimeStep / TargetCourantNumber;

        /// <summary>Shortest conduit, two grid intervals at the target Courant number [m]. Shorter passages are lumped.</summary>
        public double MinimumConduitLength(double soundSpeed) => 2.0 * GridSpacing(soundSpeed);

        /// <summary>Number of intervals of a conduit of length L: the grid rule of section 3.5, two at least.</summary>
        /// <remarks>
        /// The rule takes the largest N with (|u| + c)·Δt_h/(L/N) ≤ Cr_target, so the Courant number of the
        /// conduit never exceeds the target. Raising N to two for a conduit shorter than
        /// <see cref="MinimumConduitLength"/> breaks that bound; the network then takes sub-steps.
        /// </remarks>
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

        /// <summary>
        /// State of the mechanics at the start, for a string that moves (coupling mode OneWay, stage 6): the
        /// string interior then follows the pipe and the annulus and the open hole are one wellbore grid fixed in
        /// MD (note D2). Null for a string at rest (stages 3 to 5), whose annulus is cut at every diameter change.
        /// </summary>
        public Coupling.MechanicalToHydraulic? Kinematics { get; init; }

        /// <summary>MDs at which the hole diameter changes [m], for the wellbore grid of a moving string.</summary>
        public IReadOnlyList<double>? HoleSectionBottomDepths { get; init; }

        /// <summary>A check valve (float valve) above the bit nozzles, which stops reverse flow into the string.</summary>
        public bool BitCheckValve { get; init; }

        /// <summary>Pressure difference that opens the float valve in the normal direction [Pa] (stage 10); 0 for a basic check valve.</summary>
        public double BitCheckValveCrackingPressure { get; init; }

        /// <summary>
        /// A mud motor just above the bit (stage 9, note D4): its power section in series with the nozzles; null without
        /// a motor. Its relative rotor speed is set through <see cref="CirculationSystem.Motor"/>.
        /// </summary>
        public MotorCharacteristics? Motor { get; init; }

        /// <summary>
        /// Flow area of the bearing leak of the mud motor [m²] (stage 10): an orifice from the string below the power
        /// section to the annulus, in parallel with the bit nozzles; 0 for none.
        /// </summary>
        public double MotorBearingLeakArea { get; init; }

        /// <summary>
        /// The surface lines between the pump and the top of the string (standpipe, hose, swivel; stage 10): a lumped
        /// element, after which the pump node is the standpipe; null to put the pump at the top of the string.
        /// </summary>
        public ResistanceElement? SurfaceLine { get; init; }

        /// <summary>
        /// A choke at the annulus outlet (MPD choke, stage 10): the mud leaves the annulus through it into
        /// <see cref="Outlet"/>, which is then the pressure downstream of the choke; null for none.
        /// </summary>
        public Choke? OutletChoke { get; init; }

        /// <summary>
        /// A back-pressure pump (stage 10): a mass rate into the top of the annulus, upstream of <see cref="OutletChoke"/>,
        /// which it needs; null for none.
        /// </summary>
        public IHydraulicBoundaryCondition? BackPressurePump { get; init; }

        /// <summary>
        /// Temperature of the mud the pumps take from the pits [K], with a transient temperature (stage 12,
        /// <see cref="HydraulicSubModels.HeatTransfer"/>); null takes the temperature of the thermal model at the surface.
        /// </summary>
        public double? InletTemperature { get; init; }
    }

    /// <summary>A quantity tabulated against measured depth, interpolated linearly and held constant outside.</summary>
    public sealed class DepthProfile
    {
        // Tabulated MDs in increasing order [m], and the values at them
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
            // Sort the pairs by MD through a permutation of the indices, which keeps each value with its depth,
            // so that At can bisect
            int[] order = Enumerable.Range(0, depth.Count).OrderBy(i => depth[i]).ToArray();
            this.depth = order.Select(i => depth[i]).ToArray();
            this.value = order.Select(i => value[i]).ToArray();
        }

        /// <summary>Value at an MD.</summary>
        public double At(double measuredDepth)
        {
            // Constant extrapolation above the first and below the last tabulated MD
            if (measuredDepth <= depth[0])
                return value[0];
            if (measuredDepth >= depth[^1])
                return value[^1];
            // Bisection: an exact hit returns the tabulated value; otherwise BinarySearch returns the complement
            // of the index of the first tabulated MD larger than the point
            int upper = Array.BinarySearch(depth, measuredDepth);
            if (upper >= 0)
                return value[upper];
            upper = ~upper;
            // Linear interpolation between the two tabulated points around the MD
            double fraction = (measuredDepth - depth[upper - 1]) / (depth[upper] - depth[upper - 1]);
            return value[upper - 1] + fraction * (value[upper] - value[upper - 1]);
        }

        /// <summary>Largest value over [top, bottom], tabulated points and ends included.</summary>
        public double MaximumOver(double top, double bottom)
        {
            // A piecewise-linear function reaches its maximum over an interval at one of its ends or at a
            // tabulated point inside it, so these are the only candidates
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
        /// <summary>Creates the output segment of an item of a path, with the item's extent and contents.</summary>
        internal PathSegment(double topDepth, double bottomDepth, double area, ConduitBranch? branch, HydraulicLink? link, bool downward)
        {
            TopDepth = topDepth;
            BottomDepth = bottomDepth;
            Area = area;
            Branch = branch;
            Link = link;
            Downward = downward;
        }

        /// <summary>MD of the top [m]; it follows the string in a branch that moves with it (stage 6).</summary>
        public double TopDepth { get; internal set; }

        /// <summary>MD of the bottom [m]; it follows the string in a branch that moves with it (stage 6).</summary>
        public double BottomDepth { get; internal set; }

        /// <summary>Flow area [m²].</summary>
        public double Area { get; }

        /// <summary>The conduit, or null for a lumped element.</summary>
        public ConduitBranch? Branch { get; }

        /// <summary>The lumped element, or null for a conduit.</summary>
        public HydraulicLink? Link { get; }

        /// <summary>True when the abscissa and the normal flow run downwards (string, open hole).</summary>
        public bool Downward { get; }

        /// <summary>Node at the top of a lumped element.</summary>
        /// <remarks>
        /// Links run along the normal flow, from node 1 to node 2: downwards in the string, so node 1 is at the
        /// top; upwards in the annulus, so node 2 is.
        /// </remarks>
        private HydraulicNode? TopNode => Link == null ? null : Downward ? Link.Node1 : Link.Node2;

        /// <summary>Node at the bottom of a lumped element.</summary>
        private HydraulicNode? BottomNode => Link == null ? null : Downward ? Link.Node2 : Link.Node1;

        /// <summary>Abscissa s of the segment's conduit at an MD [m].</summary>
        /// <remarks>
        /// s runs with the normal flow, as the conduit was built: from the top in the string (s = MD − top),
        /// from the bottom in the annulus (s = bottom − MD).
        /// </remarks>
        private double Abscissa(double measuredDepth) => Downward ? measuredDepth - TopDepth : BottomDepth - measuredDepth;

        /// <summary>Position of an MD between the top (0) and the bottom (1) of the segment, clamped; 0 when the segment has no length.</summary>
        private double Fraction(double measuredDepth) =>
            BottomDepth > TopDepth ? Math.Clamp((measuredDepth - TopDepth) / (BottomDepth - TopDepth), 0.0, 1.0) : 0.0;

        /// <summary>Pressure at an MD inside the segment [Pa].</summary>
        public double PressureAt(double measuredDepth)
        {
            // Conduit: interpolation on its grid at the abscissa of the MD
            if (Branch != null)
                return Branch.PressureAt(Abscissa(measuredDepth));
            // Lumped element: its inside is not resolved, so the pressure is drawn as a straight line between the
            // pressures of its top and bottom nodes
            double fraction = Fraction(measuredDepth);
            return (1.0 - fraction) * TopNode!.Pressure + fraction * BottomNode!.Pressure;
        }

        /// <summary>Density at an MD inside the segment [kg/m³].</summary>
        public double DensityAt(double measuredDepth)
        {
            // Conduit: interpolation on its grid; lumped element: straight line between its two nodes
            if (Branch != null)
                return Branch.DensityAt(Abscissa(measuredDepth));
            double fraction = Fraction(measuredDepth);
            return (1.0 - fraction) * TopNode!.Density + fraction * BottomNode!.Density;
        }

        /// <summary>Mass fraction of fluid <paramref name="fluid"/> at an MD inside the segment (stage 11).</summary>
        public double MassFractionAt(double measuredDepth, int fluid)
        {
            // Conduit: the batch found at that abscissa; lumped element: straight line between its two nodes
            if (Branch != null)
                return Branch.MassFractionAt(Abscissa(measuredDepth), fluid);
            double fraction = Fraction(measuredDepth);
            return (1.0 - fraction) * TopNode!.MassFraction(fluid) + fraction * BottomNode!.MassFraction(fluid);
        }

        /// <summary>Temperature at an MD inside the segment [K]: of the conduit's grid, or between the two nodes of a lumped element.</summary>
        public double TemperatureAt(double measuredDepth)
        {
            if (Branch != null)
                return Branch.TemperatureAt(Abscissa(measuredDepth));
            double fraction = Fraction(measuredDepth);
            return (1.0 - fraction) * TopNode!.FlowTemperature + fraction * BottomNode!.FlowTemperature;
        }

        /// <summary>Abscissa of an MD in the segment's conduit, clamped to its length [m]; 0 for a lumped element.</summary>
        internal double AbscissaOf(double measuredDepth) =>
            Branch == null ? 0.0 : Math.Clamp(Abscissa(measuredDepth), 0.0, Branch.Geometry.Length);

        /// <summary>Velocity at an MD, positive in the direction of normal circulation [m/s].</summary>
        public double VelocityAt(double measuredDepth)
        {
            // Conduit: its velocity is positive towards increasing s, which is the direction of normal circulation
            if (Branch != null)
                return Branch.VelocityAt(Abscissa(measuredDepth));
            // Lumped element: mean velocity u = ṁ/(ρA) from the link's mass rate (positive from node 1 to node 2,
            // with the normal circulation) and the item's flow area
            return Link!.MassRate / (DensityAt(measuredDepth) * Area);
        }

        /// <summary>Share of the yield stress that acts at an MD (<see cref="ConduitBranch.YieldShareAt"/>); null for a lumped element.</summary>
        internal double? YieldShareAt(double measuredDepth) => Branch?.YieldShareAt(Abscissa(measuredDepth));

        /// <summary>Gel strength at an MD, on top of the yield stress [Pa]; 0 for a lumped element and without gelling.</summary>
        public double GelStrengthAt(double measuredDepth) => Branch?.GelStrengthAt(Abscissa(measuredDepth)) ?? 0.0;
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
    public sealed partial class CirculationSystem
    {
        // Items (conduits and lumped elements) in flow order: the string from its top down to N1, the annulus
        // from N2 up to the outlet
        private readonly List<Item> stringItems;
        private List<Item> annulusItems;
        // Nodes between the items, one more than the items: item k joins node k (upstream) to node k + 1
        private readonly HydraulicNode[] stringNodes;
        private HydraulicNode[] annulusNodes;
        private readonly CirculationSystemDefinition definition;
        // Steady march through the closures of the transient model, for the initial state
        private readonly SteadyStateMarch march;

        /// <summary>An item of a path: a conduit or a lumped element between two nodes.</summary>
        /// <param name="TopDepth">MD of the top of the item [m].</param>
        /// <param name="BottomDepth">MD of the bottom of the item [m].</param>
        /// <param name="Area">
        /// Flow area [m²]; for a run of short sections lumped together, the volume-equivalent area
        /// V/(bottom − top).
        /// </param>
        /// <param name="Branch">The conduit, or null for a lumped element.</param>
        /// <param name="Element">The lumped element, or null for a conduit.</param>
        /// <param name="Name">Name used in messages and outputs.</param>
        private sealed record Item(double TopDepth, double BottomDepth, double Area, ConduitBranch? Branch, ResistanceElement? Element, string Name)
        {
            /// <summary>The link of a lumped element, set when the item is connected to its nodes; null for a conduit.</summary>
            public HydraulicLink? Link { get; set; }
        }

        /// <summary>Builds the items, nodes and links of both paths and assembles them into the network.</summary>
        private CirculationSystem(CirculationSystemDefinition definition)
        {
            this.definition = definition;
            march = new SteadyStateMarch(definition.SubModels);
            HydraulicGridSettings grid = definition.Grid;
            HydraulicSubModels subModels = definition.SubModels;
            DrillStringHydraulicGeometry drillString = definition.String;
            Func<double, double> tvd = definition.VerticalDepthAt;
            // Sound speed along both paths for the fluid at rest: the reference the grid is designed from
            (StringSoundSpeed, AnnulusSoundSpeed) = ReferenceSoundSpeeds();
            // A moving string (coupling mode OneWay) needs the annulus and its hole sizes for the wellbore grid
            bool movingString = definition.Kinematics != null;
            if (movingString)
            {
                if (definition.Annulus == null || definition.HoleDiameterAt == null)
                    throw new ArgumentException("A moving string needs the annulus and the hole diameters.", nameof(definition));
                kinematics = new Coupling.StringKinematics(definition.Kinematics!);
            }

            // String interior, from the top of the string to the component above the bit
            // Each component is a pipe of its bore diameter (no inner pipe) with the distributed minor loss of its
            // joint restrictions; the component itself is kept for its tool pressure-loss constants
            var stringSections = drillString.Components
                .Select(c =>
                {
                    if (!(c.InnerDiameter > 0.0))
                        throw new ArgumentException($"Drill-string component '{c.Name}' has no inner diameter.");
                    return (c.TopDepth, c.BottomDepth, Diameter: c.InnerDiameter, Inner: 0.0, Loss: c.InteriorLossCoefficient, c.Name, Component: (StringComponentSection?)c);
                })
                .ToList();
            // Conduits and lumped elements in flow order (downwards), with the pipe cross-section, the roughness of
            // the bore and the sound-speed profile inside the string
            stringItems = Itemize(stringSections, downward: true, FlowGeometry.Pipe, grid.StringRoughness, StringSoundSpeed);

            // Open hole below the bit, designed for the sound speed at the bit, the largest along it
            double openHoleLength = definition.HoleDepth - drillString.BitDepth;
            double openHoleDiameter = 0.0;
            // An open hole longer than round-off (1 µm) needs the hole diameters; it is represented by the
            // volume-equivalent diameter over its length
            if (openHoleLength > 1e-6)
            {
                if (definition.HoleDiameterAt == null)
                    throw new ArgumentException("The hole diameter is needed for the open hole below the bit.");
                openHoleDiameter = AnnulusHydraulicGeometry.EquivalentHoleDiameter(definition.HoleDiameterAt, drillString.BitDepth, definition.HoleDepth);
            }
            double bitSoundSpeed = AnnulusSoundSpeed.At(drillString.BitDepth);
            // With an annulus (the U-tube), the open hole is a conduit when it spans at least two grid intervals;
            // a shorter one is lumped as a storage volume πD²L/4 at N2. Without annulus N2 holds the prescribed
            // pressure, so the open hole plays no role
            bool openHoleConduit = !movingString && definition.Annulus != null && openHoleLength >= grid.MinimumConduitLength(bitSoundSpeed);
            OpenHoleStorageVolume = !movingString && definition.Annulus != null && openHoleLength > 1e-6 && !openHoleConduit
                ? 0.25 * Math.PI * openHoleDiameter * openHoleDiameter * openHoleLength
                : 0.0;

            // Nodes along the string: N0 (pump), junctions, N1 above the nozzles, then N2 outside the bit
            // N0 carries the pump's mass rate; with surface lines it is the top of the string, and the pump node is the
            // standpipe, joined to it by the lines
            StringTopNode = definition.SurfaceLine == null ? new HydraulicNode("pump", definition.Pump) : new HydraulicNode("top of string");
            PumpNode = definition.SurfaceLine == null ? StringTopNode : new HydraulicNode("standpipe", definition.Pump);
            // N2: without annulus, it holds the prescribed outlet pressure (the annulus pressure at the bit); with
            // an annulus, it is a junction whose storage is the lumped open hole, if any
            BitOutletNode = definition.Annulus == null
                ? new HydraulicNode("bit (annulus side)", definition.Outlet)
                : new HydraulicNode("bit (annulus side)", null, OpenHoleStorageVolume);
            // Node k sits at the top of item k; the last node, N1, at the bottom of the last item
            stringNodes = new HydraulicNode[stringItems.Count + 1];
            stringNodes[0] = StringTopNode;
            for (int k = 1; k < stringItems.Count; k++)
                stringNodes[k] = new HydraulicNode($"string at {stringItems[k].TopDepth:F1} m");
            stringNodes[^1] = new HydraulicNode("bit (string side)");
            BitInletNode = stringNodes[^1];
            // Attach the conduit ends to their nodes and create the links of the lumped items
            Connect(stringItems, stringNodes, downward: true);
            // Bit nozzles: an orifice of the total flow area of the nozzles, from N1 to N2, with no height change
            BitOrifice = new Orifice(drillString.BitTotalFlowArea, definition.BitDischargeCoefficient);
            // With a float valve, a check valve in series with the nozzles, closing over the regularisation mass
            // rate of the orifice (at the fluid density of the reference sound speed, about that of the mud), and opening
            // at its cracking pressure
            ILumpedHydraulicElement nozzles = definition.BitCheckValve
                ? new CheckValve(BitOrifice, ReferenceDensity() * BitOrifice.Area * BitOrifice.RegularizationVelocity, CheckValve.DefaultReverseResistanceFactor, definition.BitCheckValveCrackingPressure)
                : BitOrifice;
            BitNozzles = nozzles;
            var names = new List<string> { definition.BitCheckValve ? "bit nozzles and float valve" : "bit nozzles" };
            // The bearing leak of a mud motor bypasses the nozzles, from the string below the power section to the annulus
            ILumpedHydraulicElement below = nozzles;
            if (definition.MotorBearingLeakArea > 0.0)
            {
                below = new ParallelElement(new[] { nozzles, new Orifice(definition.MotorBearingLeakArea, definition.BitDischargeCoefficient) });
                names.Add("bearing leak");
            }
            // A mud motor: its power section, in series with all that lies below it
            ILumpedHydraulicElement bitElement = below;
            if (definition.Motor != null)
            {
                Motor = new PositiveDisplacementMotor(definition.Motor, below);
                bitElement = Motor;
                names.Insert(0, "mud motor");
            }
            BitLink = new HydraulicLink(string.Join(", ", names), bitElement, BitInletNode, BitOutletNode);

            // Links of the network so far: the surface lines, the lumped items of the string and the bit nozzles
            var links = new List<HydraulicLink>();
            if (definition.SurfaceLine != null)
            {
                SurfaceLineLink = new HydraulicLink("surface lines", definition.SurfaceLine, PumpNode, StringTopNode);
                links.Add(SurfaceLineLink);
            }
            links.AddRange(stringItems.Where(item => item.Link != null).Select(item => item.Link!));
            links.Add(BitLink);

            // Annulus from the bit to the outlet, and the open hole
            if (movingString)
            {
                // A moving string: the annulus and the open hole are one wellbore grid fixed in MD, split at the
                // grid point nearest to the bit (note D2 section 2)
                (annulusItems, annulusNodes) = BuildMovingWellbore();
            }
            else if (definition.Annulus != null)
            {
                // Each annular section lies between the hole (or casing) wall and the outer diameter of the string,
                // with the distributed minor loss of the tool joints; tool constants only apply inside the string
                var annularSections = definition.Annulus
                    .Select(a => (a.TopDepth, a.BottomDepth, Diameter: a.HoleDiameter, Inner: a.StringOuterDiameter, Loss: a.DistributedLossCoefficient, a.Name, Component: (StringComponentSection?)null))
                    .ToList();
                // Conduits and lumped elements in flow order (upwards from the bit), with the annular cross-section
                annulusItems = Itemize(annularSections, downward: false, FlowGeometry.Annulus, grid.AnnulusRoughness, AnnulusSoundSpeed);
                // Node k sits at the bottom of item k: N2 first, then the junctions, and last the outlet, which
                // holds the prescribed outlet pressure
                annulusNodes = new HydraulicNode[annulusItems.Count + 1];
                annulusNodes[0] = BitOutletNode;
                for (int k = 1; k < annulusItems.Count; k++)
                    annulusNodes[k] = new HydraulicNode($"annulus at {annulusItems[k].BottomDepth:F1} m");
                annulusNodes[^1] = CreateAnnulusOutletNode();
                Connect(annulusItems, annulusNodes, downward: false);
                links.AddRange(annulusItems.Where(item => item.Link != null).Select(item => item.Link!));

                if (openHoleConduit)
                {
                    // Open hole: a dead-end pipe of the equivalent hole diameter from N2 down to the bottom of the
                    // hole, s increasing downwards; its inlet joins N2, its outlet a closed end (no flow)
                    var path = FlowPath.Downward(tvd, drillString.BitDepth, definition.HoleDepth);
                    OpenHole = new ConduitBranch("open hole", ConduitGeometry.Pipe(path, openHoleDiameter, grid.AnnulusRoughness), grid.IntervalCount(openHoleLength, bitSoundSpeed), subModels);
                    BitOutletNode.Connect(OpenHole, FlowPathEnd.Inlet);
                    HoleBottomNode = new HydraulicNode("hole bottom", new ClosedEndBoundaryCondition()).Connect(OpenHole, FlowPathEnd.Outlet);
                }
            }
            else
            {
                // Drill-string interior alone (stage 2): no annulus items, and N2 is both the bit outlet and the
                // outlet of the system
                annulusItems = new List<Item>();
                annulusNodes = new[] { BitOutletNode };
            }
            // The top of the annulus holds the outlet pressure, unless an MPD choke separates it from the outlet
            AnnulusOutletNode = annulusNodes[^1];
            OutletNode = AnnulusOutletNode;
            if (definition.OutletChoke != null)
            {
                OutletNode = new HydraulicNode("choke outlet", definition.Outlet);
                ChokeLink = new HydraulicLink("MPD choke", definition.OutletChoke, AnnulusOutletNode, OutletNode);
                links.Add(ChokeLink);
            }

            // Nodes that no conduit reaches hold their own pressure
            // Such a node gets its fluid (PVT law, temperature of the thermal model at its TVD, and TVD) to evaluate
            // its density, and atmospheric pressure as a placeholder until the initial state is set
            foreach (HydraulicNode node in AllNodes())
            {
                if (node.HoldsOwnPressure)
                {
                    double depth = NodeMeasuredDepth(node);
                    double z = tvd(depth);
                    // Only T is read: dz/ds = 1 is a placeholder, a node has no direction
                    double temperature = subModels.Thermal.Evaluate(new ThermalContext { VerticalDepth = z, VerticalDepthGradient = 1.0, Time = 0.0 }).Temperature;
                    node.WithFluid(subModels.LiquidPvt, temperature, z);
                    node.InitializePressure(HydraulicConventions.AtmosphericPressure);
                }
            }

            // The network: every conduit (string, annulus and open hole), every node and every link
            networkLinks = links;
            Network = new HydraulicNetwork(AllBranches(), AllNodes().ToList(), links, grid.TargetCourantNumber);
            // Segments along MD, for the profiles reported along the string and the annulus
            stringPath = stringItems.Select(item => Segment(item, downward: true)).ToList();
            annulusPath = annulusItems.Select(item => Segment(item, downward: false)).ToList();
            // A moving string: positions, volumes and pieces of the start (stage 6)
            if (kinematics != null)
                InitializeMovingGeometry();
            // Stage 12: the temperature of the mud the pumps inject, and the walls of the annulus and the open hole
            if (Network.HasTransientTemperature)
            {
                double inlet = definition.InletTemperature ?? TemperatureAt(0.0, 0.0);
                PumpNode.SetExternalTemperature(inlet);
                BackPressurePumpNode?.SetExternalTemperature(inlet);
                ConfigureThermalWalls();
            }
        }

        /// <summary>
        /// Temperature of the mud the pumps inject [K] (stage 12); NaN with a prescribed temperature.
        /// </summary>
        public double InletTemperature => PumpNode.ExternalTemperature ?? double.NaN;

        /// <summary>Sets the temperature of the mud the pumps inject from now on [K] (stage 12).</summary>
        public void SetInletTemperature(double temperature)
        {
            if (!Network.HasTransientTemperature)
                throw new InvalidOperationException("The temperature is prescribed: set HydraulicSubModels.HeatTransfer for a transient one.");
            PumpNode.SetExternalTemperature(temperature);
            BackPressurePumpNode?.SetExternalTemperature(temperature);
        }

        /// <summary>Temperature along the string interior at an MD [K].</summary>
        public double StringTemperatureAt(double measuredDepth) => Find(StringPath, measuredDepth).TemperatureAt(measuredDepth);

        /// <summary>Temperature along the annulus at an MD [K]; NaN without annulus.</summary>
        public double AnnulusTemperatureAt(double measuredDepth) => AnnulusPath.Count == 0 ? double.NaN : Find(AnnulusPath, measuredDepth).TemperatureAt(measuredDepth);

        /// <summary>
        /// Stage 12: the walls of every point of the annulus and of the open hole, the hole and the rock around it and the
        /// string conduit inside at the same MD. Once for a string at rest; before every step for a moving one, whose string
        /// conduits slide along the wellbore grid.
        /// </summary>
        private void ConfigureThermalWalls()
        {
            foreach (Item item in annulusItems)
            {
                if (item.Branch is not ConduitBranch annulus)
                    continue;
                // The annulus abscissa runs upwards from the bottom of the item
                for (int i = 0; i <= annulus.IntervalCount; i++)
                {
                    double md = Math.Clamp(item.BottomDepth - annulus.Abscissa[i], item.TopDepth, item.BottomDepth);
                    double hole = definition.HoleDiameterAt?.Invoke(md) ?? annulus.Geometry.OuterDiameter;
                    PathSegment? inside = FindOrNull(stringPath, md);
                    ConduitBranch? pipe = inside?.Branch;
                    double outer = pipe == null ? 0.0 : StringOuterDiameterAt(md);
                    annulus.SetWall(i, hole, TemperatureAt(md, 0.0), pipe, pipe == null ? 0.0 : inside!.AbscissaOf(md), pipe?.Geometry.OuterDiameter ?? 0.0, outer);
                }
            }
            if (OpenHole != null)
            {
                // The open hole runs downwards from N2, without string
                double top = BottomholeNodeDepth;
                for (int i = 0; i <= OpenHole.IntervalCount; i++)
                {
                    double md = top + OpenHole.Abscissa[i];
                    double hole = definition.HoleDiameterAt?.Invoke(md) ?? OpenHole.Geometry.OuterDiameter;
                    OpenHole.SetWall(i, hole, TemperatureAt(md, 0.0), null, 0.0, 0.0, 0.0);
                }
            }
        }

        /// <summary>Outer diameter of the string body at an MD [m]: of the piece there for a moving string, of the component otherwise.</summary>
        private double StringOuterDiameterAt(double measuredDepth)
        {
            if (kinematics != null && pieces.Length > 0)
            {
                int p = Array.BinarySearch(pieceBottom, measuredDepth);
                p = Math.Clamp(p >= 0 ? p : ~p, 0, pieces.Length - 1);
                return materialComponents[pieces[p].Component].BodyOuterDiameter;
            }
            return definition.String.OuterDiameterAt(measuredDepth);
        }

        /// <summary>The segment of a path that holds an MD, or null outside the path.</summary>
        private static PathSegment? FindOrNull(IReadOnlyList<PathSegment> path, double measuredDepth)
        {
            foreach (PathSegment segment in path)
            {
                if (measuredDepth >= segment.TopDepth && measuredDepth <= segment.BottomDepth)
                    return segment;
            }
            return null;
        }

        // Output segments of the two paths, replaced when an event of a moving string replaces a branch
        private readonly List<PathSegment> stringPath;
        private readonly List<PathSegment> annulusPath;

        /// <summary>Builds the network of a circulation system.</summary>
        public static CirculationSystem Build(CirculationSystemDefinition definition)
        {
            // The pump drives the loop with a mass rate and the outlet closes it with a pressure; no other
            // combination is supported
            ArgumentNullException.ThrowIfNull(definition);
            if (definition.Pump.Kind != HydraulicBoundaryKind.MassRate)
                throw new ArgumentException("The pump must prescribe a mass rate.", nameof(definition));
            if (definition.Outlet.Kind != HydraulicBoundaryKind.Pressure)
                throw new ArgumentException("The outlet must prescribe a pressure.", nameof(definition));
            return new CirculationSystem(definition);
        }

        /// <summary>The network; an event of a moving string (stage 6) replaces it.</summary>
        public HydraulicNetwork Network { get; private set; }

        /// <summary>The node that holds the pump: N0 at the top of the string, or the standpipe when there are surface lines.</summary>
        public HydraulicNode PumpNode { get; }

        /// <summary>N0, the top of the string interior; <see cref="PumpNode"/> without surface lines.</summary>
        public HydraulicNode StringTopNode { get; }

        /// <summary>The surface lines from the standpipe to the top of the string; null without them.</summary>
        public HydraulicLink? SurfaceLineLink { get; }

        /// <summary>The power section of the mud motor above the bit; null without a motor.</summary>
        public PositiveDisplacementMotor? Motor { get; }

        /// <summary>The bit nozzles, with the float valve when there is one.</summary>
        public ILumpedHydraulicElement BitNozzles { get; }

        /// <summary>Pressure drop of the power section of the mud motor [Pa]; 0 without a motor.</summary>
        /// <remarks>
        /// Solved from the pressures of N1 and N2 with the law of the link, rather than inverted from its mass rate: at
        /// nearly zero flow the inverse of the leakage law would magnify the round-off of the mass rate.
        /// </remarks>
        public double MotorPressureDrop => Motor == null ? 0.0 : Motor.PressureDrop(BitLinkContext());

        /// <summary>The context in which the bit link sees N1 and N2: the hydrostatic head of its fluid added to p₁.</summary>
        private LumpedElementContext BitLinkContext()
        {
            double density = BitLink.Density > 0.0 ? BitLink.Density : BitInletNode.Density;
            double temperature = BitLink.Density > 0.0 ? BitLink.Temperature : BitInletNode.Temperature;
            return new LumpedElementContext
            {
                Pressure1 = BitInletNode.Pressure + density * Constants.GravitationalAcceleration * BitLink.VerticalDepthChange,
                Pressure2 = BitOutletNode.Pressure,
                Density = density,
                Temperature = temperature
            };
        }

        /// <summary>Mass rate through the bit nozzles [kg/s]: that of the bit link, less the bearing leak of a motor.</summary>
        public double BitNozzleMassRate
        {
            get
            {
                if (ReferenceEquals(BitNozzles, BitLink.Element) || (Motor != null && ReferenceEquals(Motor.Below, BitNozzles)))
                    return BitLink.MassRate;
                // A bearing leak in parallel: the nozzles see the pressure below the power section
                LumpedElementContext context = BitLinkContext();
                return BitNozzles.Evaluate(context with { Pressure1 = context.Pressure1 - MotorPressureDrop }).MassRate;
            }
        }

        /// <summary>N1, inside the string above the nozzles.</summary>
        public HydraulicNode BitInletNode { get; }

        /// <summary>N2, outside the bit; it holds the prescribed annulus pressure when there is no annulus.</summary>
        public HydraulicNode BitOutletNode { get; }

        /// <summary>
        /// N3, the node that holds the outlet pressure: the annulus outlet, the outlet of the MPD choke when there is one,
        /// or <see cref="BitOutletNode"/> when there is no annulus.
        /// </summary>
        public HydraulicNode OutletNode { get; }

        /// <summary>The top of the annulus: <see cref="OutletNode"/> without an MPD choke; with one, the node upstream of it, into which a back-pressure pump injects.</summary>
        public HydraulicNode AnnulusOutletNode { get; }

        /// <summary>The MPD choke from the annulus outlet to <see cref="OutletNode"/>; null without one.</summary>
        public HydraulicLink? ChokeLink { get; }

        /// <summary>The node of the back-pressure pump, the top of the annulus; null without a choke.</summary>
        public HydraulicNode? BackPressurePumpNode => ChokeLink == null ? null : AnnulusOutletNode;

        /// <summary>The node at the top of the annulus, with the outlet pressure or, upstream of an MPD choke, the back-pressure pump.</summary>
        private HydraulicNode CreateAnnulusOutletNode()
        {
            if (definition.OutletChoke == null)
            {
                if (definition.BackPressurePump != null)
                    throw new ArgumentException("A back-pressure pump needs an MPD choke.", nameof(definition));
                return new HydraulicNode("annulus outlet", definition.Outlet);
            }
            if (definition.BackPressurePump != null && definition.BackPressurePump.Kind != HydraulicBoundaryKind.MassRate)
                throw new ArgumentException("The back-pressure pump must prescribe a mass rate.", nameof(definition));
            return new HydraulicNode("annulus outlet", definition.BackPressurePump);
        }

        /// <summary>Closed end at the bottom of an open hole long enough to be a conduit; null otherwise.</summary>
        public HydraulicNode? HoleBottomNode { get; private set; }

        /// <summary>The bit nozzles, from N1 to N2.</summary>
        public HydraulicLink BitLink { get; }

        /// <summary>The orifice of the bit nozzles.</summary>
        public Orifice BitOrifice { get; }

        /// <summary>The open hole below the bit when it is a conduit; null otherwise.</summary>
        public ConduitBranch? OpenHole { get; private set; }

        /// <summary>Volume of an open hole lumped into storage at N2 [m³]; zero otherwise.</summary>
        public double OpenHoleStorageVolume { get; private set; }

        /// <summary>Nodes along the string, from the pump N0 to N1 above the nozzles.</summary>
        public IReadOnlyList<HydraulicNode> StringNodes => stringNodes;

        /// <summary>Nodes along the annulus, from N2 outside the bit to the outlet; only N2 without annulus.</summary>
        public IReadOnlyList<HydraulicNode> AnnulusNodes => annulusNodes;

        /// <summary>The string interior from the top to N1.</summary>
        public IReadOnlyList<PathSegment> StringPath => stringPath;

        /// <summary>The annulus from N2 to the outlet; empty without annulus.</summary>
        public IReadOnlyList<PathSegment> AnnulusPath => annulusPath;

        /// <summary>MD of the bit [m]; that of the moving string in coupling mode OneWay.</summary>
        public double BitDepth => kinematics != null ? kinematics.BitDepth : definition.String.BitDepth;

        /// <summary>MD of the top of the string [m]; that of the moving string in coupling mode OneWay.</summary>
        public double StringTopDepth => kinematics != null ? stringPath[0].TopDepth : definition.String.TopDepth;

        /// <summary>MD of N2, where the bottomhole pressure is read [m]: the bit, or the wellbore grid point the bit is snapped to.</summary>
        public double BottomholeNodeDepth => kinematics != null ? wellboreDepth[bitPoint] : definition.String.BitDepth;

        /// <summary>MD of the annulus outlet [m]; the bit depth without annulus.</summary>
        /// <remarks>The top of the last annulus item, the shallowest in the upward flow order.</remarks>
        public double OutletDepth => annulusItems.Count > 0 ? annulusItems[^1].TopDepth : BitDepth;

        /// <summary>Pressure inside the string at an MD, clamped to the string [Pa].</summary>
        public double StringPressureAt(double measuredDepth) => Find(StringPath, measuredDepth).PressureAt(measuredDepth);

        /// <summary>Velocity inside the string at an MD, positive downwards [m/s].</summary>
        public double StringVelocityAt(double measuredDepth) => Find(StringPath, measuredDepth).VelocityAt(measuredDepth);

        /// <summary>Gel strength inside the string at an MD, on top of the yield stress [Pa]; 0 without gelling.</summary>
        public double StringGelStrengthAt(double measuredDepth) => Find(StringPath, measuredDepth).GelStrengthAt(measuredDepth);

        /// <summary>Gel strength in the annulus at an MD, on top of the yield stress [Pa]; 0 without gelling, NaN without an annulus.</summary>
        public double AnnulusGelStrengthAt(double measuredDepth) => AnnulusPath.Count == 0 ? double.NaN : Find(AnnulusPath, measuredDepth).GelStrengthAt(measuredDepth);

        /// <summary>Density inside the string at an MD [kg/m³].</summary>
        public double StringDensityAt(double measuredDepth) => Find(StringPath, measuredDepth).DensityAt(measuredDepth);

        /// <summary>Pressure in the annulus at an MD, clamped to the annulus [Pa]; NaN without annulus.</summary>
        public double AnnulusPressureAt(double measuredDepth) => AnnulusPath.Count == 0 ? double.NaN : Find(AnnulusPath, measuredDepth).PressureAt(measuredDepth);

        /// <summary>Mass fraction of fluid <paramref name="fluid"/> inside the string at an MD (stage 11).</summary>
        public double StringMassFractionAt(double measuredDepth, int fluid) => Find(StringPath, measuredDepth).MassFractionAt(measuredDepth, fluid);

        /// <summary>Mass fraction of fluid <paramref name="fluid"/> in the annulus at an MD (stage 11); NaN without annulus.</summary>
        public double AnnulusMassFractionAt(double measuredDepth, int fluid) => AnnulusPath.Count == 0 ? double.NaN : Find(AnnulusPath, measuredDepth).MassFractionAt(measuredDepth, fluid);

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
            // The march starts from the outlet pressure, the only pressure known beforehand
            double pressure = definition.Outlet.Evaluate(time);
            if (!(pressure > 0.0))
                throw new InvalidOperationException($"The outlet pressure {pressure} Pa at t = {time} s is not a positive absolute pressure.");
            // An outlet node without a conduit end (a lumped last item, or N2 without annulus) holds it itself
            if (OutletNode.HoldsOwnPressure)
                OutletNode.InitializePressure(pressure);
            // An MPD choke carries the returns and the back-pressure pump: the pressure upstream of it drives them through it
            double chokeMassRate = massRate + (definition.BackPressurePump?.Evaluate(time) ?? 0.0);
            if (ChokeLink != null)
            {
                pressure = march.UpstreamPressureOfElement(ChokeLink.Element, chokeMassRate, pressure, 0.0, TemperatureAt(Math.Max(OutletDepth, 0.0), time));
                if (AnnulusOutletNode.HoldsOwnPressure)
                    AnnulusOutletNode.InitializePressure(pressure);
            }

            // Annulus, from the outlet down to N2: items run upwards from node k to node k + 1
            for (int k = annulusItems.Count - 1; k >= 0; k--)
            {
                Item item = annulusItems[k];
                if (item.Branch != null)
                {
                    // Conduit: steady flow at ṁ from the known pressure at its outlet (top), marched down to its
                    // inlet (bottom), which becomes the known pressure of the next item
                    item.Branch.InitializeSteadyFlow(massRate, pressure, FlowPathEnd.Outlet, time);
                    pressure = item.Branch.EndPressure(FlowPathEnd.Inlet);
                }
                else
                {
                    // Lumped element: the flow enters at its bottom and leaves at its top, so the pressure sought is
                    // the upstream one, at the bottom
                    pressure = UpstreamPressure(item, massRate, pressure, upstreamDepth: item.BottomDepth, downstreamDepth: item.TopDepth, time);
                }
                // The pressure is now that of node k, at the bottom of item k
                if (annulusNodes[k].HoldsOwnPressure)
                    annulusNodes[k].InitializePressure(pressure);
            }
            // N2 (also without annulus, where the loop does not run and the pressure is still the outlet pressure)
            if (BitOutletNode.HoldsOwnPressure)
                BitOutletNode.InitializePressure(pressure);
            // The open hole is a dead end: at rest, in hydrostatic balance below N2
            OpenHole?.InitializeAtRest(pressure, FlowPathEnd.Inlet, time);

            // Bit nozzles
            // Pressure at N1 that drives ṁ through the bit link (the orifice, with the float valve, the bearing leak and
            // the motor when there are) into N2, at the fluid temperature at the bit and with no height change
            double bitTemperature = TemperatureAt(BitDepth, time);
            pressure = march.UpstreamPressureOfElement(BitLink.Element, massRate, pressure, BitLink.VerticalDepthChange, bitTemperature);
            if (BitInletNode.HoldsOwnPressure)
                BitInletNode.InitializePressure(pressure);

            // String, from N1 up to the pump: items run downwards from node k to node k + 1
            for (int k = stringItems.Count - 1; k >= 0; k--)
            {
                Item item = stringItems[k];
                if (item.Branch != null)
                {
                    // Conduit: steady flow at ṁ from the known pressure at its outlet (bottom), marched up to its
                    // inlet (top)
                    item.Branch.InitializeSteadyFlow(massRate, pressure, FlowPathEnd.Outlet, time);
                    pressure = item.Branch.EndPressure(FlowPathEnd.Inlet);
                }
                else
                {
                    // Lumped element: the flow enters at its top, so the pressure sought is at the top
                    pressure = UpstreamPressure(item, massRate, pressure, upstreamDepth: item.TopDepth, downstreamDepth: item.BottomDepth, time);
                }
                // The pressure is now that of node k, at the top of item k (the pump for k = 0)
                if (stringNodes[k].HoldsOwnPressure)
                    stringNodes[k].InitializePressure(pressure);
            }
            // Surface lines, from the top of the string up to the standpipe, at the temperature at the top
            if (SurfaceLineLink != null)
            {
                pressure = march.UpstreamPressureOfElement(SurfaceLineLink.Element, massRate, pressure, 0.0, TemperatureAt(Math.Max(StringTopDepth, 0.0), time));
                PumpNode.InitializePressure(pressure);
            }

            // Derived quantities of the state: link rates from the node pressures, storage volumes, external rates
            // and time
            Network.Synchronize(time);
            // The link rates recomputed from the node pressures differ slightly from ṁ (the march and the links
            // evaluate the element's density differently): set them to ṁ exactly, then recompute the external
            // rates of the nodes with these rates
            foreach (HydraulicLink link in Network.Links)
                link.InitializeMassRate(ReferenceEquals(link, ChokeLink) ? chokeMassRate : massRate);
            foreach (HydraulicNode node in Network.Nodes)
                node.Synchronize(time);
        }

        /// <summary>Everything at rest, in hydrostatic balance with the outlet pressure.</summary>
        /// <param name="time">Time of the state [s].</param>
        public void InitializeAtRest(double time) => InitializeSteadyState(0.0, time);

        /// <summary>
        /// Upstream pressure of a lumped item that carries <paramref name="massRate"/>, from its downstream
        /// pressure, including the hydrostatic head of the fluid it holds [Pa].
        /// </summary>
        private double UpstreamPressure(Item item, double massRate, double downstreamPressure, double upstreamDepth, double downstreamDepth, double time)
        {
            // TVDs of the upstream (z₁) and downstream (z₂) ends: the head ρ·g·(z₂ − z₁) is added to p₁
            double z1 = definition.VerticalDepthAt(upstreamDepth);
            double z2 = definition.VerticalDepthAt(downstreamDepth);
            // Fluid temperature at the middle of the item
            double temperature = TemperatureAt(0.5 * (upstreamDepth + downstreamDepth), time);
            return march.UpstreamPressureOfElement(item.Element!, massRate, downstreamPressure, z2 - z1, temperature);
        }

        /// <summary>Temperature of the thermal model at an MD [K]; only T is read, so dz/ds = 1 is a placeholder.</summary>
        private double TemperatureAt(double measuredDepth, double time) =>
            definition.SubModels.Thermal.Evaluate(new ThermalContext { VerticalDepth = definition.VerticalDepthAt(measuredDepth), VerticalDepthGradient = 1.0, Time = time }).Temperature;

        // The links of the network, kept for the rebuilds of a moving string
        private readonly List<HydraulicLink> networkLinks;

        /// <summary>Every conduit of the system: the string, the annulus and the open hole.</summary>
        private List<ConduitBranch> AllBranches()
        {
            var branches = stringItems.Concat(annulusItems).Where(item => item.Branch != null).Select(item => item.Branch!).ToList();
            if (OpenHole != null)
                branches.Add(OpenHole);
            return branches;
        }

        /// <summary>Density of the fluid at atmospheric pressure and the temperature at the outlet [kg/m³].</summary>
        private double ReferenceDensity() =>
            definition.SubModels.LiquidPvt.Density(HydraulicConventions.AtmosphericPressure, TemperatureAt(0.0, 0.0));

        /// <summary>Every node of the system once: N0 to N1 along the string, N2, the annulus nodes above N2, and the hole bottom.</summary>
        private IEnumerable<HydraulicNode> AllNodes()
        {
            // The standpipe, when surface lines separate it from the top of the string
            if (!ReferenceEquals(PumpNode, StringTopNode))
                yield return PumpNode;
            foreach (HydraulicNode node in stringNodes)
                yield return node;
            // N2 is a separate node joined to N1 by the nozzles; the test guards against listing a node twice
            if (!ReferenceEquals(BitOutletNode, stringNodes[^1]))
                yield return BitOutletNode;
            // annulusNodes[0] is N2, already listed
            for (int k = 1; k < annulusNodes.Length; k++)
                yield return annulusNodes[k];
            // The outlet of an MPD choke
            if (!ReferenceEquals(OutletNode, AnnulusOutletNode))
                yield return OutletNode;
            if (HoleBottomNode != null)
                yield return HoleBottomNode;
        }

        /// <summary>MD of a node [m], where a node that holds its own pressure takes its fluid temperature and TVD.</summary>
        private double NodeMeasuredDepth(HydraulicNode node)
        {
            // The standpipe is taken at the top of the string, at the surface
            if (!ReferenceEquals(PumpNode, StringTopNode) && ReferenceEquals(node, PumpNode))
                return Math.Max(stringItems[0].TopDepth, 0.0);
            // String node k sits at the top of item k; N1, the last one, is taken at the bit
            int index = Array.IndexOf(stringNodes, node);
            if (index >= 0)
                return index < stringItems.Count ? stringItems[index].TopDepth : BitDepth;
            if (ReferenceEquals(node, BitOutletNode))
                return BitDepth;
            // The outlet of an MPD choke, at the annulus outlet
            if (!ReferenceEquals(OutletNode, AnnulusOutletNode) && ReferenceEquals(node, OutletNode))
                return OutletDepth;
            // Annulus node k ≥ 1 sits at the top of item k − 1 (the outlet for the last one)
            index = Array.IndexOf(annulusNodes, node);
            if (index > 0)
                return annulusItems[index - 1].TopDepth;
            // The remaining node is the closed end at the bottom of the hole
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
            // Drop empty sections (no length up to round-off)
            ordered.RemoveAll(s => !(s.BottomDepth - s.TopDepth > 1e-9));
            if (ordered.Count == 0)
                throw new ArgumentException("A flow path has no section.");
            // A section is a conduit when it spans at least two grid intervals at the largest sound speed along it,
            // where the spacing is the largest and the test the strictest
            bool[] isConduit = ordered.Select(s => s.BottomDepth - s.TopDepth >= grid.MinimumConduitLength(soundSpeed.MaximumOver(s.TopDepth, s.BottomDepth))).ToArray();
            // Every path keeps at least one conduit to carry pressure waves: the longest section, even when short
            if (!isConduit.Any(c => c))
                isConduit[Enumerable.Range(0, ordered.Count).MaxBy(i => ordered[i].BottomDepth - ordered[i].TopDepth)] = true;

            HydraulicSubModels subModels = definition.SubModels;
            Func<double, double> tvd = definition.VerticalDepthAt;
            var items = new List<Item>();
            // Run of consecutive short sections waiting to be lumped: their elements, extents and fluid volumes
            var pending = new List<(ResistanceElement Element, double Top, double Bottom, double Volume)>();
            // Closes the current run of short sections into one lumped item
            void FlushPending()
            {
                if (pending.Count == 0)
                    return;
                // Several resistances in series carry the same mass rate and add up their pressure losses
                ResistanceElement element = pending.Count == 1 ? pending[0].Element : new SeriesElement(pending.Select(p => p.Element));
                // The item spans the whole run; its area is the volume-equivalent one, so that ṁ/(ρA) is the mean
                // velocity over the run
                double top = pending.Min(p => p.Top), bottom = pending.Max(p => p.Bottom);
                double area = pending.Sum(p => p.Volume) / (bottom - top);
                items.Add(new Item(top, bottom, area, null, element, string.Join(", ", pending.Select(p => p.Element is ToolPressureLoss ? "tool" : "friction"))));
                pending.Clear();
            }

            for (int i = 0; i < ordered.Count; i++)
            {
                var s = ordered[i];
                double length = s.BottomDepth - s.TopDepth;
                // An annulus needs an inner pipe; without one, the section is a full pipe
                bool annulus = crossSection == FlowGeometry.Annulus && s.Inner > 0.0;
                // Flow area π(D² − D_i²)/4, with D_i = 0 for a pipe
                double area = 0.25 * Math.PI * (s.Diameter * s.Diameter - (annulus ? s.Inner * s.Inner : 0.0));
                if (isConduit[i])
                {
                    // Close the run of short sections before this one, so that the items stay in flow order
                    FlushPending();
                    // Split where the sound speed varies too much, each piece with its own grid spacing; the pieces
                    // come from the top, so the annulus reverses them to follow its upward flow
                    var chunks = Chunks(s.TopDepth, s.BottomDepth, soundSpeed);
                    if (!downward)
                        chunks.Reverse();
                    foreach (var (top, bottom, chunkSoundSpeed) in chunks)
                    {
                        // s along the flow: from the top of the piece in the string, from its bottom in the annulus
                        FlowPath path = downward ? FlowPath.Downward(tvd, top, bottom) : FlowPath.Upward(tvd, bottom, top);
                        ConduitGeometry geometry = ConduitGeometry.PipeOrAnnulus(path, s.Diameter, annulus ? s.Inner : 0.0, roughness, s.Loss);
                        string name = $"{(downward ? "string" : "annulus")}: {s.Name} {top:F0}–{bottom:F0} m";
                        // Gridded at the largest sound speed of the piece, so the Courant number stays at most
                        // Cr_target all along it
                        items.Add(new Item(top, bottom, area, new ConduitBranch(name, geometry, grid.IntervalCount(bottom - top, chunkSoundSpeed), subModels), null, name));
                    }
                }
                else
                {
                    ResistanceElement element;
                    StringComponentSection? component = s.Component;
                    if (component != null && component.HasPressureLossConstants)
                    {
                        // A tool with pressure-loss constants: Δp = C·Q², C_low below the threshold flow rate and
                        // C_high above it, a missing constant taking the value of the other; the fluid volume of
                        // the tool is its storage
                        element = new ToolPressureLoss(component.LowFlowRateConstant ?? component.HighFlowRateConstant!.Value, component.HighFlowRateConstant, component.ThresholdFlowRate, area * length);
                    }
                    else
                    {
                        // Otherwise the geometric friction of the cross-section over the length, through the wall
                        // friction law and the rheology of the transient model, plus the distributed minor losses
                        FlowGeometry geometryKind = annulus ? FlowGeometry.Annulus : FlowGeometry.Pipe;
                        element = new ConduitFrictionElement(geometryKind, s.Diameter, annulus ? s.Inner : 0.0, length, roughness,
                            subModels.FrictionFor(geometryKind), subModels.Rheology, s.Loss);
                    }
                    // The element joins the run until the next conduit or the end of the path
                    pending.Add((element, s.TopDepth, s.BottomDepth, area * length));
                }
            }
            // Close the last run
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
            // The sound-speed profile is sampled every 5 m
            const double sampling = 5.0;
            HydraulicGridSettings grid = definition.Grid;
            var chunks = new List<(double, double, double)>();
            // Current piece: where it starts, and the smallest and largest sound speeds seen in it so far
            double start = top;
            double low = soundSpeed.At(top), high = low;
            double depth = top;
            while (depth < bottom)
            {
                // Next sample, never beyond the bottom
                depth = Math.Min(depth + sampling, bottom);
                double value = soundSpeed.At(depth);
                double newLow = Math.Min(low, value), newHigh = Math.Max(high, value);
                // Shortest piece: ten grid intervals at the largest sound speed of the piece
                double minimumPiece = 10.0 * grid.GridSpacing(newHigh);
                // Close the piece at this sample once c_max/c_min exceeds the ratio, provided the piece and the
                // rest both hold ten intervals; otherwise extend it. The ratio is thus a target: a piece can
                // exceed it by the change over one sample, the last piece by more when the rest is too short
                if (newHigh > grid.MaximumSoundSpeedRatio * newLow && depth - start >= minimumPiece && bottom - depth >= minimumPiece)
                {
                    chunks.Add((start, depth, newHigh));
                    // The next piece starts at this sample, with its sound speed
                    start = depth;
                    low = high = value;
                }
                else
                {
                    low = newLow;
                    high = newHigh;
                }
            }
            // The last piece reaches the bottom
            chunks.Add((start, bottom, high));
            return chunks;
        }

        /// <summary>
        /// Sound speed along the string and the annulus for the fluid at rest, from the outlet pressure: the
        /// reference of the grid design (section 3.5 of the plan).
        /// </summary>
        private (DepthProfile String, DepthProfile Annulus) ReferenceSoundSpeeds()
        {
            // The sound speed is sampled every 10 m along each path
            const double sampling = 10.0;
            HydraulicSubModels subModels = definition.SubModels;
            // Hydrostatic march: the fluid at rest needs no friction law
            var rest = new SteadyStateMarch(subModels.LiquidPvt, subModels.Thermal);
            // Outlet pressure at the start; one that is not a usable absolute pressure then (for example a
            // condition ramped from zero) is replaced by atmospheric pressure
            double outletPressure = definition.Outlet.Evaluate(0.0);
            if (!(outletPressure > 0.0) || double.IsInfinity(outletPressure))
                outletPressure = HydraulicConventions.AtmosphericPressure;
            double bitDepth = definition.String.BitDepth;
            double top = definition.String.TopDepth;

            // Sound speed at sample points of a path, from the hydrostatic pressures and the temperatures of the
            // fluid at rest, as a profile against MD
            DepthProfile SoundSpeedAlong(FlowPath path, double boundaryPressure, bool upward, double from)
            {
                // Evenly spaced samples at most 10 m apart, both ends included (the last one exactly at L)
                int count = Math.Max(2, (int)Math.Ceiling(path.Length / sampling) + 1);
                double[] s = Enumerable.Range(0, count).Select(k => k == count - 1 ? path.Length : k * path.Length / (count - 1)).ToArray();
                // Both paths have their known pressure at s = L: the outlet of the annulus, the bit for the string
                FlowPathProfile profile = rest.AtRest(path, s, boundaryPressure, FlowPathEnd.Outlet);
                // MD of each sample: s runs up from the bit in the annulus, down from the top in the string
                double[] depth = s.Select(value => upward ? from - value : from + value).ToArray();
                // Density and ∂ρ/∂p from the PVT law at the sample's (p, T), then the sound-speed model
                double[] c = Enumerable.Range(0, count).Select(k =>
                {
                    var state = subModels.LiquidPvt.Evaluate(profile.Pressure[k], profile.Temperature[k]);
                    return subModels.SoundSpeed.SoundSpeed(new SubModels.SoundSpeed.SoundSpeedContext { Density = state.Density, DensityPressureDerivative = state.DensityPressureDerivative });
                }).ToArray();
                return new DepthProfile(depth, c);
            }

            // Without annulus, the pressure outside the bit is the outlet pressure itself
            double bitPressure = outletPressure;
            DepthProfile annulus;
            if (definition.Annulus != null && definition.Annulus.Count > 0)
            {
                // Annulus from the bit up to its outlet, the top of the shallowest annular section
                double outletDepth = definition.Annulus.Min(section => section.TopDepth);
                FlowPath path = FlowPath.Upward(definition.VerticalDepthAt, bitDepth, outletDepth);
                annulus = SoundSpeedAlong(path, outletPressure, upward: true, from: bitDepth);
                // Hydrostatic pressure at the bottom of the annulus (s = 0); at rest the nozzles lose no pressure,
                // so it is also the pressure inside the string at the bit
                bitPressure = rest.AtRest(path, new[] { 0.0 }, outletPressure, FlowPathEnd.Outlet).Pressure[0];
            }
            else
            {
                // Placeholder while there is no annulus to sample
                annulus = new DepthProfile(new[] { bitDepth }, new[] { 0.0 });
            }
            // String interior from its top down to the bit, from the pressure at the bit
            DepthProfile drillString = SoundSpeedAlong(FlowPath.Downward(definition.VerticalDepthAt, top, bitDepth), bitPressure, upward: false, from: top);
            // Without annulus, the annulus profile is the string's, so that it stays meaningful where it is read
            // (at the bit)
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
                    // Conduit: its inlet (s = 0) at the upstream node, its outlet (s = L) at the downstream node
                    nodes[k].Connect(item.Branch, FlowPathEnd.Inlet);
                    nodes[k + 1].Connect(item.Branch, FlowPathEnd.Outlet);
                }
                else
                {
                    // Lumped element: a link from node k to node k + 1, with the TVD change Δz = z₂ − z₁ along the
                    // flow for the hydrostatic head of the fluid it holds
                    double upstreamDepth = downward ? item.TopDepth : item.BottomDepth;
                    double downstreamDepth = downward ? item.BottomDepth : item.TopDepth;
                    double change = definition.VerticalDepthAt(downstreamDepth) - definition.VerticalDepthAt(upstreamDepth);
                    item.Link = new HydraulicLink(item.Name, item.Element!, nodes[k], nodes[k + 1], change);
                }
            }
        }

        /// <summary>The output segment of an item.</summary>
        private static PathSegment Segment(Item item, bool downward) =>
            new(item.TopDepth, item.BottomDepth, item.Area, item.Branch, item.Link, downward);

        /// <summary>The segment of a path that contains an MD; the shallowest or the deepest one for an MD outside the path.</summary>
        private static PathSegment Find(IReadOnlyList<PathSegment> path, double measuredDepth)
        {
            // Return the first segment that contains the MD, and track the shallowest and deepest ones meanwhile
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
            // Outside the path: its top segment above it, its bottom segment below it
            return measuredDepth < shallowest!.TopDepth ? shallowest : deepest!;
        }
    }
}
