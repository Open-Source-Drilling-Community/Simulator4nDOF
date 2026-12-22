using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using GelState = OSDC.DotnetLibraries.Drilling.Rheology.GelState;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>Kinds of remapping event of a moving string (note D2 section 4).</summary>
    public enum RemappingEventKind
    {
        /// <summary>The bit came nearer to another grid point: N2 moved, an interval changed branch.</summary>
        BitCrossing,
        /// <summary>The open hole below N2 became a conduit, or was lumped into the storage of N2.</summary>
        OpenHoleSwitch,
        /// <summary>A grid point was appended at the bottom of the deepening hole.</summary>
        HoleDeepening,
        /// <summary>The mechanics added an element at the top of the string.</summary>
        NewStringElement
    }

    /// <summary>A remapping event and the change of the inventory it caused, ΔM_e = M(after) − M(before) [kg].</summary>
    /// <param name="Kind">What happened.</param>
    /// <param name="Time">Time of the event [s].</param>
    /// <param name="MassChange">ΔM_e [kg].</param>
    public readonly record struct RemappingEvent(RemappingEventKind Kind, double Time, double MassChange);

    // Stage 6 of the integration plan (derivation note D2): the string moves. The string interior follows the
    // pipe; the annulus and the open hole are one grid fixed in MD from the outlet to the bottom of the hole,
    // split at the grid point N2 nearest to the bit. Each interval has a fluid volume, the hole volume less the
    // closed volume of the string inside it, which the string positions give at every sub-step; its change is
    // the displacement source of the interval. Events that change the grid or the branches are booked with the
    // mass change they cause.
    public sealed partial class CirculationSystem
    {
        /// <summary>Hysteresis of the bit snapping, as a fraction of the interval length beyond its middle.</summary>
        public const double SnapHysteresis = 0.1;

        // Fewest intervals of the annulus branch, and of an open hole that is a conduit rather than a storage
        private const int MinimumAnnulusIntervals = 2;
        private const int MinimumOpenHoleIntervals = 2;

        // Motion of the string between the two states of the mechanics around the current outer step; null for a
        // string at rest
        private readonly StringKinematics? kinematics;

        // Wellbore grid: MDs of the points from the outlet down, and per interval its hole pieces and hole volume.
        // New points are appended at the bottom, appendSpacing apart, as the hole deepens.
        private readonly List<double> wellboreDepth = new();
        private readonly List<HolePiece[]> wellboreHolePieces = new();
        private readonly List<double> wellboreHoleVolume = new();
        private double appendSpacing;
        // Grid point of N2
        private int bitPoint;
        // Closed volume of the string per interval at the evaluated time, and in the remainder [x_N, hole bottom]
        private double[] wellboreStringVolume = Array.Empty<double>();
        private double bottomStringVolume;
        private double bottomHoleVolume;

        // The string in material coordinates (its reference MDs when the hydraulics was built): components, the bit
        // length at the bottom, the pieces cut at component and lateral-element boundaries, and per piece its
        // evaluated MDs, closed area and velocity, and for the friction corrections of stage 7 the angular velocity
        // of its surface and the distance of its axis from the hole axis
        private readonly List<MaterialComponent> materialComponents = new();
        private double bitMaterialDepth;
        private double bitPieceLength;
        private double bitClosedArea;
        private StringPiece[] pieces = Array.Empty<StringPiece>();
        private double[] pieceTop = Array.Empty<double>();
        private double[] pieceBottom = Array.Empty<double>();
        private double[] pieceArea = Array.Empty<double>();
        private double[] pieceVelocity = Array.Empty<double>();
        private double[] pieceAngularVelocity = Array.Empty<double>();
        private double[] pieceOffset = Array.Empty<double>();
        // Material extent of each string item, the map of each string conduit to the lateral elements, and the
        // nodes that hold their own fluid with their material MD
        private (double Top, double Bottom)[] itemMaterial = Array.Empty<(double, double)>();
        private ConduitMap?[] conduitMaps = Array.Empty<ConduitMap?>();
        private (HydraulicNode Node, double Material)[] ownFluidNodes = Array.Empty<(HydraulicNode, double)>();
        // Work list of the pieces of one interval
        private readonly List<FrictionSegment> segmentScratch = new();
        // Work list of the inputs of the annular correction outside its fitted ranges, taken from a branch
        private readonly List<AnnularCorrectionRangeSample> correctionScratch = new();
        private readonly List<RemappingEvent> events = new();

        /// <summary>A piece of hole of one diameter inside a grid interval.</summary>
        private readonly record struct HolePiece(double Top, double Bottom, double Diameter);

        /// <summary>A string component between two material MDs, with what the displacement and the friction need.</summary>
        private sealed class MaterialComponent
        {
            public double Top;
            public double Bottom;
            public double ClosedArea;
            public double BodyOuterDiameter;
            public double JointOuterDiameter;
            public double JointsPerLength;
        }

        /// <summary>A piece of string inside one component and one lateral element, between two material MDs.</summary>
        private readonly record struct StringPiece(double Top, double Bottom, int Element, int Component, double ClosedArea);

        /// <summary>Material points of a string conduit and their lateral elements.</summary>
        private sealed class ConduitMap
        {
            public ConduitMap(ConduitBranch branch, double[] material)
            {
                Branch = branch;
                Material = material;
                PointElement = new int[material.Length];
                PointFraction = new double[material.Length];
                OverlapStart = new int[material.Length];
            }

            public ConduitBranch Branch { get; }
            /// <summary>Material MD of each grid point (hydraulic reference).</summary>
            public double[] Material { get; }
            public int[] PointElement { get; }
            public double[] PointFraction { get; }
            /// <summary>Interval j overlaps the lateral elements OverlapElement[OverlapStart[j] … OverlapStart[j+1] − 1] over the material lengths OverlapLength.</summary>
            public int[] OverlapStart { get; }
            public List<int> OverlapElement { get; } = new();
            public List<double> OverlapLength { get; } = new();
        }

        /// <summary>Remapping events since the start, in order (note D2 section 4).</summary>
        public IReadOnlyList<RemappingEvent> Events => events;

        /// <summary>Σ ΔM_e over the events, the event term of the inventory equation of D2 section 5 [kg].</summary>
        public double EventMass { get; private set; }

        /// <summary>
        /// Mass taken from the pit by the events that add string at the top: the fill of the new stands and the
        /// mud their closed volume displaces from the annulus, when they lie below the outlet [kg].
        /// </summary>
        public double StringElementMass { get; private set; }

        // Stage 11: the change of the mass of each fluid at the events, and the part of it taken from the pit for new stands
        private double[]? eventFluidMass;
        private double[]? stringElementFluidMass;

        /// <summary>Σ ΔM_e of fluid <paramref name="fluid"/> over the events (stage 11) [kg]; <see cref="EventMass"/> with a single fluid.</summary>
        public double EventFluidMass(int fluid) => eventFluidMass == null ? (fluid == 0 ? EventMass : 0.0) : eventFluidMass[fluid];

        /// <summary>Mass of fluid <paramref name="fluid"/> taken from the pit for new stands (stage 11) [kg]; <see cref="StringElementMass"/> with a single fluid.</summary>
        public double StringElementFluidMass(int fluid) => stringElementFluidMass == null ? (fluid == 0 ? StringElementMass : 0.0) : stringElementFluidMass[fluid];

        /// <summary>Mass of each fluid in the network now (stage 11); null with a single fluid.</summary>
        private double[]? FluidMassesNow()
        {
            int count = Network.FluidCount;
            if (count == 1)
                return null;
            var masses = new double[count];
            for (int k = 0; k < count; k++)
                masses[k] = Network.FluidMass(k);
            return masses;
        }

        /// <summary>Books the change of the mass of each fluid at an event (stage 11), into the pit's share too for a new stand.</summary>
        private void BookFluids(double[]? before, bool fromPit)
        {
            double[]? after = FluidMassesNow();
            if (before == null || after == null)
                return;
            eventFluidMass ??= new double[after.Length];
            stringElementFluidMass ??= new double[after.Length];
            for (int k = 0; k < after.Length; k++)
            {
                eventFluidMass[k] += after[k] - before[k];
                if (fromPit)
                    stringElementFluidMass[k] += after[k] - before[k];
            }
        }

        /// <summary>True when the string moves (coupling mode OneWay).</summary>
        public bool HasMovingString => kinematics != null;

        /// <summary>MDs of the points of the wellbore grid, from the outlet down [m]; empty for a string at rest.</summary>
        public IReadOnlyList<double> WellboreDepth => wellboreDepth;

        /// <summary>Index of the wellbore grid point that is N2.</summary>
        public int BitGridPoint => bitPoint;

        /// <summary>Closed volume of the string inside the well at the last evaluation, between the outlet and the hole bottom [m³].</summary>
        public double StringClosedVolumeInWell
        {
            get
            {
                double sum = bottomStringVolume;
                for (int j = 0; j < wellboreDepth.Count - 1; j++)
                    sum += wellboreStringVolume[j];
                return sum;
            }
        }

        /// <summary>
        /// Advances over one outer step from the state of the mechanics at its start to <paramref name="end"/>
        /// (coupling mode OneWay, note D2 section 6): the hydraulics follows the motion of the string between the
        /// two states in CFL-limited sub-steps, with the events of the moving geometry at their start.
        /// </summary>
        /// <returns>The number of sub-steps.</returns>
        public int Advance(MechanicalToHydraulic end)
        {
            if (kinematics == null)
                throw new InvalidOperationException("The circulation system was built for a string at rest.");
            kinematics.Advance(end);
            // The duration of the outer step, as the network counts it, so that no round-off remainder is left over
            double remaining = end.Time - kinematics.Start.Time;
            int count = 0;
            while (remaining > 0.0)
            {
                double time = Network.Time;
                // Events at the start of the sub-step: hole deepening, bit crossing, open hole switch
                HandleWellboreEvents(time);
                // Fewest equal pieces of the remaining time within the CFL limit of the current state and grid
                int piecesLeft = HydraulicTimeStepping.SubStepCount(remaining, Network.MaximumStableTimeStep());
                double step = piecesLeft == 1 ? remaining : remaining / piecesLeft;
                // Geometry of the new level: positions, volumes, pieces, storages, heads of the links
                UpdateGeometry(time + step, current: false);
                // Stage 12: the string conduits slid along the annulus, which exchanges heat with them
                if (Network.HasTransientTemperature)
                    ConfigureThermalWalls();
                Network.Step(step);
                // Inputs of the annular correction outside its fitted ranges, while the grid is that of the step
                CollectCorrectionRanges(Network.Time);
                count++;
                if (piecesLeft == 1)
                    break;
                remaining -= step;
            }
            return count;
        }

        /// <summary>
        /// The mechanics added <paramref name="addedLength"/> of string at the top (stage 6 step 4): the top conduit
        /// of the string is lengthened upwards, and the fluid of the new part, in steady flow at the pump rate, is
        /// booked as taken from the pit. <paramref name="state"/> is the state of the mechanics right after the
        /// change, which shifted its reference positions.
        /// </summary>
        public void AddStringElement(MechanicalToHydraulic state, double addedLength)
        {
            if (kinematics == null)
                throw new InvalidOperationException("The circulation system was built for a string at rest.");
            ArgumentNullException.ThrowIfNull(state);
            if (!(addedLength > 0.0))
                return;
            double time = Network.Time;
            double massBefore = Network.Mass;
            double[]? fluidsBefore = FluidMassesNow();
            kinematics.Restart(state, addedLength);
            kinematics.Evaluate(time);

            // The top item must be a conduit, which a stand of drill pipe at the top always is
            Item top = stringItems[0];
            ConduitBranch old = top.Branch ?? throw new NotSupportedException("A new string element needs a conduit at the top of the string.");
            (double materialTop, double materialBottom) = itemMaterial[0];
            // Stage 11: the fluids of the old conduit at the material MDs of its grid points
            double[] oldMaterial = conduitMaps[0]!.Material;
            List<(double From, double To, double[] MassFractions)>? oldLayout = old.CarriesComposition ? old.ExportLayout() : null;
            double drift = old.CarriesComposition ? old.BatchMass / old.Mass : 1.0;
            double newTop = materialTop - addedLength;
            double oldTopDepth = stringPath[0].TopDepth;
            // The top component reaches higher
            materialComponents[0].Top = newTop;

            // The new top conduit in the material frame, gridded for the sound speed along it
            double length = materialBottom - newTop;
            double soundSpeed = StringSoundSpeed.MaximumOver(newTop, materialBottom);
            FlowPath path = FlowPath.Downward(definition.VerticalDepthAt, newTop, materialBottom);
            ConduitGeometry geometry = ConduitGeometry.Pipe(path, old.Geometry.OuterDiameter, old.Geometry.Roughness, old.Geometry.DistributedLossCoefficient);
            var branch = new ConduitBranch(top.Name, geometry, definition.Grid.IntervalCount(length, soundSpeed), definition.SubModels);
            branch.EnableMovingFrame();
            double[] material = branch.Abscissa.Select(s => newTop + s).ToArray();
            stringItems[0] = new Item(newTop, materialBottom, branch.Area, branch, null, top.Name);
            itemMaterial[0] = (newTop, materialBottom);
            conduitMaps[0] = new ConduitMap(branch, material);
            RebuildStringMaps();

            // Reconnect the pump and the node below the top conduit
            StringTopNode.Disconnect(old, FlowPathEnd.Inlet);
            StringTopNode.Connect(branch, FlowPathEnd.Inlet);
            stringNodes[1].Disconnect(old, FlowPathEnd.Outlet);
            stringNodes[1].Connect(branch, FlowPathEnd.Outlet);
            stringPath[0] = Segment(stringItems[0], downward: true);
            // Positions and volumes of the new geometry, now current
            UpdateGeometry(time, current: true);

            // State: the old part keeps its state, interpolated at the positions of the new grid points; the new
            // part is marched upwards from the old top at the pump rate
            int points = branch.IntervalCount + 1;
            var p = new double[points];
            var u = new double[points];
            var cav = new double[points];
            int first = Array.FindIndex(material, m => m >= materialTop - 1e-9);
            for (int i = 0; i < points; i++)
            {
                double s = stringPath[0].TopDepth + branch.Abscissa[i] - oldTopDepth;
                int source = Math.Max(i, first);
                double sourceAbscissa = stringPath[0].TopDepth + branch.Abscissa[source] - oldTopDepth;
                p[i] = old.PressureAt(Math.Max(s, sourceAbscissa));
                u[i] = old.VelocityAt(Math.Max(s, sourceAbscissa));
            }
            branch.SetFullState(p, u, u, cav, time);
            branch.MarchSteadyTowardsInlet(first, PumpNode.ExternalMassRate, time);
            // The old part keeps its gel at its material MDs; the new part has none
            branch.SetGelStates(j => 0.5 * (material[j] + material[j + 1]) < materialTop
                ? default
                : old.GelStateAt(stringPath[0].TopDepth + 0.5 * (branch.Abscissa[j] + branch.Abscissa[j + 1]) - oldTopDepth));
            if (old.HasTransientTemperature)
            {
                // Stage 12: the old part keeps its temperature at its material MDs; the new part holds mud from the pits
                var t = new double[points];
                double pumped = PumpNode.ExternalTemperature ?? old.Temperature[0];
                for (int i = 0; i < points; i++)
                    t[i] = i < first ? pumped : old.TemperatureAt(stringPath[0].TopDepth + branch.Abscissa[i] - oldTopDepth);
                branch.SetTemperatureState(t);
            }
            if (oldLayout != null)
            {
                // Stage 11: the old part keeps its fluids at their material MDs; the new part holds what the pump injects
                double[] pumped = PumpNode.ExternalComposition ?? PumpNode.CompositionSpan.ToArray();
                var layout = new List<(double From, double To, double[] MassFractions)>();
                double joint = GridIndexOfDepth(material, materialTop);
                if (joint > 0.0)
                    layout.Add((0.0, joint, pumped));
                foreach (var (from, to, massFractions) in oldLayout)
                    layout.Add((GridIndexOfDepth(material, DepthOfGridIndex(oldMaterial, from)), GridIndexOfDepth(material, DepthOfGridIndex(oldMaterial, to)), massFractions));
                branch.ImportLayout(layout);
                CarryDrift(drift, branch, null);
            }

            // Stage 12: the annulus exchanges heat with the new top conduit
            if (old.HasTransientTemperature)
                ConfigureThermalWalls();
            Network = HydraulicNetwork.Rebuild(AllBranches(), AllNodes().ToList(), networkLinks, definition.Grid.TargetCourantNumber, time);
            double change = Network.Mass - massBefore;
            StringElementMass += change;
            Book(RemappingEventKind.NewStringElement, time, change);
            BookFluids(fluidsBefore, fromPit: true);
        }

        /// <summary>Builds the wellbore grid and its two branches at the start (constructor of a moving string).</summary>
        private (List<Item> Items, HydraulicNode[] Nodes) BuildMovingWellbore()
        {
            HydraulicGridSettings grid = definition.Grid;
            double outlet = definition.Annulus!.Min(section => section.TopDepth);
            kinematics!.Evaluate(kinematics.Start.Time);
            double hole = Math.Max(definition.HoleDepth, kinematics.HoleDepth);
            // Grid points from the outlet to the bottom of the hole, piecewise uniform: each piece has its own
            // spacing for the largest sound speed in it (section 3.5 of the plan)
            wellboreDepth.Add(outlet);
            foreach (var (top, bottom, soundSpeed) in Chunks(outlet, hole, AnnulusSoundSpeed))
            {
                int n = grid.IntervalCount(bottom - top, soundSpeed);
                for (int i = 1; i <= n; i++)
                    wellboreDepth.Add(i == n ? bottom : top + i * (bottom - top) / n);
            }
            appendSpacing = wellboreDepth[^1] - wellboreDepth[^2];
            for (int j = 0; j < wellboreDepth.Count - 1; j++)
                AddHoleInterval(j);
            // N2 at the grid point nearest to the bit, with at least two annulus intervals above it
            bitPoint = NearestGridPoint(kinematics.BitDepth);
            HydraulicNode outletNode = CreateAnnulusOutletNode();
            (ConduitBranch annulus, ConduitBranch? openHole) = CreateWellboreBranches(bitPoint);
            BitOutletNode.Connect(annulus, FlowPathEnd.Inlet);
            outletNode.Connect(annulus, FlowPathEnd.Outlet);
            if (openHole != null)
            {
                OpenHole = openHole;
                BitOutletNode.Connect(openHole, FlowPathEnd.Inlet);
                HoleBottomNode = new HydraulicNode("hole bottom", new ClosedEndBoundaryCondition()).Connect(openHole, FlowPathEnd.Outlet);
            }
            var item = new Item(outlet, wellboreDepth[bitPoint], annulus.Area, annulus, null, annulus.Name);
            return (new List<Item> { item }, new[] { BitOutletNode, outletNode });
        }

        /// <summary>Material layout of the string and the initial geometry (end of the constructor of a moving string).</summary>
        private void InitializeMovingGeometry()
        {
            DrillStringHydraulicGeometry drillString = definition.String;
            // Material extents of the items, and the string conduits follow the pipe
            itemMaterial = stringItems.Select(item => (item.TopDepth, item.BottomDepth)).ToArray();
            conduitMaps = new ConduitMap?[stringItems.Count];
            for (int k = 0; k < stringItems.Count; k++)
            {
                ConduitBranch? branch = stringItems[k].Branch;
                if (branch == null)
                    continue;
                branch.EnableMovingFrame();
                double top = stringItems[k].TopDepth;
                conduitMaps[k] = new ConduitMap(branch, branch.Abscissa.Select(s => top + s).ToArray());
            }
            // Nodes between lumped items hold their own fluid, which moves with the string
            // (node k at the top of item k, N1 at the bit), at their material MDs
            ownFluidNodes = Enumerable.Range(0, stringNodes.Length)
                .Where(k => stringNodes[k].HoldsOwnPressure)
                .Select(k => (stringNodes[k], k < stringItems.Count ? itemMaterial[k].Top : drillString.BitDepth))
                .ToArray();
            // Components with their closed areas and friction data; the bit at the bottom with its closed area
            foreach (StringComponentSection component in drillString.Components)
            {
                materialComponents.Add(new MaterialComponent
                {
                    Top = component.TopDepth,
                    Bottom = component.BottomDepth,
                    ClosedArea = component.DisplacementArea,
                    BodyOuterDiameter = component.OuterDiameter,
                    JointOuterDiameter = component.JointOuterDiameter,
                    JointsPerLength = component.JointsPerLength
                });
            }
            bitMaterialDepth = drillString.BitDepth;
            bitPieceLength = Math.Min(drillString.BitLength, drillString.Components[^1].Length);
            bitClosedArea = 0.25 * Math.PI * drillString.Bit.OuterDiameter * drillString.Bit.OuterDiameter;
            RebuildStringMaps();
            UpdateGeometry(Network.Time, current: true);
        }

        /// <summary>
        /// Pieces of the string and maps of its conduits to the lateral elements, after a change of the string or
        /// of the numbering of the mechanics.
        /// </summary>
        private void RebuildStringMaps()
        {
            StringKinematics kin = kinematics!;
            double top = itemMaterial[0].Top;
            double bottom = bitMaterialDepth;
            // Cuts: the ends of the components, the top of the bit, and the lateral nodes of the mechanics
            var cuts = new SortedSet<double> { top, bottom };
            foreach (MaterialComponent component in materialComponents)
            {
                cuts.Add(Math.Clamp(component.Top, top, bottom));
                cuts.Add(Math.Clamp(component.Bottom, top, bottom));
            }
            if (bitPieceLength > 0.0)
                cuts.Add(bottom - bitPieceLength);
            for (int k = 0; k < kin.NodeCount; k++)
            {
                double node = kin.NodeReference(k) - kin.ReferenceShift;
                if (node > top && node < bottom)
                    cuts.Add(node);
            }
            var list = new List<StringPiece>();
            double previous = double.NaN;
            foreach (double cut in cuts)
            {
                if (!double.IsNaN(previous) && cut - previous > 1e-9)
                {
                    double middle = 0.5 * (previous + cut);
                    int component = materialComponents.FindIndex(c => middle >= c.Top && middle <= c.Bottom);
                    if (component < 0)
                        component = middle < materialComponents[0].Top ? 0 : materialComponents.Count - 1;
                    int element = kin.Locate(kin.MaterialDepth(middle)).Element;
                    double area = bitPieceLength > 0.0 && middle > bottom - bitPieceLength ? bitClosedArea : materialComponents[component].ClosedArea;
                    list.Add(new StringPiece(previous, cut, element, component, area));
                }
                previous = cut;
            }
            pieces = list.ToArray();
            pieceTop = new double[pieces.Length];
            pieceBottom = new double[pieces.Length];
            pieceArea = new double[pieces.Length];
            pieceVelocity = new double[pieces.Length];
            pieceAngularVelocity = new double[pieces.Length];
            pieceOffset = new double[pieces.Length];

            // String conduits: lateral element and fraction of each grid point, and the elements each interval overlaps
            foreach (ConduitMap? map in conduitMaps)
            {
                if (map == null)
                    continue;
                for (int i = 0; i < map.Material.Length; i++)
                    (map.PointElement[i], map.PointFraction[i]) = kin.Locate(kin.MaterialDepth(map.Material[i]));
                map.OverlapElement.Clear();
                map.OverlapLength.Clear();
                for (int j = 0; j < map.Material.Length - 1; j++)
                {
                    map.OverlapStart[j] = map.OverlapElement.Count;
                    double from = map.Material[j], to = map.Material[j + 1];
                    int e = map.PointElement[j];
                    // The material point sits on the boundary at the bottom of its element: start in the next one
                    while (e < kin.NodeCount - 2 && kin.NodeReference(e + 1) - kin.ReferenceShift <= from)
                        e++;
                    while (from < to)
                    {
                        double boundary = e < kin.NodeCount - 2 ? kin.NodeReference(e + 1) - kin.ReferenceShift : double.PositiveInfinity;
                        double end = Math.Min(to, boundary);
                        if (end > from)
                        {
                            map.OverlapElement.Add(e);
                            map.OverlapLength.Add(end - from);
                        }
                        from = end;
                        e++;
                    }
                }
                map.OverlapStart[^1] = map.OverlapElement.Count;
            }
        }

        /// <summary>
        /// Geometry at <paramref name="time"/>: the string positions, the volumes and pieces of the intervals, the
        /// storages and the heads of the links; as the new level of a step, or applied as the current level
        /// (start, events).
        /// </summary>
        private void UpdateGeometry(double time, bool current)
        {
            StringKinematics kin = kinematics!;
            kin.Evaluate(time);
            double poisson = kin.PoissonRatio;
            Func<double, double> tvd = definition.VerticalDepthAt;

            // Pieces of the string at their current MDs, with the closed area of the radial contraction −ν·ε
            for (int p = 0; p < pieces.Length; p++)
            {
                StringPiece piece = pieces[p];
                int e = piece.Element;
                double fTop = kin.Fraction(e, kin.MaterialDepth(piece.Top));
                double fBottom = kin.Fraction(e, kin.MaterialDepth(piece.Bottom));
                pieceTop[p] = kin.DepthAt(e, fTop);
                pieceBottom[p] = kin.DepthAt(e, fBottom);
                double contraction = 1.0 - poisson * kin.Strain(e);
                pieceArea[p] = piece.ClosedArea * contraction * contraction;
                double middle = 0.5 * (fTop + fBottom);
                pieceVelocity[p] = kin.VelocityAt(e, middle);
                pieceAngularVelocity[p] = kin.AngularVelocityAt(e, middle);
                pieceOffset[p] = kin.LateralOffsetAt(e, middle);
            }
            double holeDepth = Math.Max(kin.HoleDepth, wellboreDepth[^1]);
            SweepWellbore(holeDepth);

            // String conduits: positions, pipe velocity and acceleration of the grid points, interval volumes
            for (int k = 0; k < conduitMaps.Length; k++)
            {
                ConduitMap? map = conduitMaps[k];
                if (map == null)
                {
                    // A lumped item: the head of its link follows its ends
                    (double materialTop, double materialBottom) = itemMaterial[k];
                    double itemTop = MaterialToDepth(materialTop), itemBottom = MaterialToDepth(materialBottom);
                    stringItems[k].Link!.VerticalDepthChange = tvd(itemBottom) - tvd(itemTop);
                    stringPath[k].TopDepth = itemTop;
                    stringPath[k].BottomDepth = itemBottom;
                    continue;
                }
                ConduitBranch branch = map.Branch;
                double origin = kin.DepthAt(map.PointElement[0], map.PointFraction[0]);
                for (int i = 0; i < map.Material.Length; i++)
                {
                    int e = map.PointElement[i];
                    double f = map.PointFraction[i];
                    double x = kin.DepthAt(e, f);
                    branch.SetNextFrame(i, i == 0 ? 0.0 : x - origin, tvd(x), kin.VelocityAt(e, f), kin.AccelerationAt(e, f));
                }
                double area = branch.Area;
                for (int j = 0; j < map.Material.Length - 1; j++)
                {
                    // V_j = A_i0·Σ (1 − ν·ε_e)²·(1 + ε_e)·ℓ_ξ over the lateral elements of the interval
                    double volume = 0.0;
                    for (int o = map.OverlapStart[j]; o < map.OverlapStart[j + 1]; o++)
                    {
                        double strain = kin.Strain(map.OverlapElement[o]);
                        double contraction = 1.0 - poisson * strain;
                        volume += contraction * contraction * (1.0 + strain) * map.OverlapLength[o];
                    }
                    branch.SetNextIntervalVolume(j, area * volume);
                }
                stringPath[k].TopDepth = origin;
                stringPath[k].BottomDepth = kin.DepthAt(map.PointElement[^1], map.PointFraction[^1]);
            }
            // Nodes that hold their own fluid move with the string; a transient temperature (stage 12) moves with them
            bool transient = Network?.HasTransientTemperature == true;
            foreach (var (node, material) in ownFluidNodes)
            {
                double z = tvd(MaterialToDepth(material));
                node.MoveOwnFluid(transient ? double.NaN : TemperatureAt(MaterialToDepth(material), time), z);
            }
            // The nozzles join N1 at the bit to N2 at its grid point: the head between them
            BitLink.VerticalDepthChange = tvd(wellboreDepth[bitPoint]) - tvd(kin.BitDepth);

            // Annulus and open hole: volumes and pieces of their intervals
            ConduitBranch annulus = annulusItems[0].Branch!;
            annulus.BeginSegments();
            for (int a = 0; a < bitPoint; a++)
            {
                int j = bitPoint - 1 - a;
                annulus.SetNextIntervalVolume(a, FluidVolume(j));
                EmitSegments(j, upward: true);
                foreach (FrictionSegment segment in segmentScratch)
                    annulus.AddSegment(a, segment);
            }
            annulus.EndSegments();
            annulusPath[0].BottomDepth = wellboreDepth[bitPoint];
            double lumped = 0.0;
            if (OpenHole != null)
            {
                OpenHole.BeginSegments();
                for (int o = 0; o < OpenHole.IntervalCount; o++)
                {
                    int j = bitPoint + o;
                    OpenHole.SetNextIntervalVolume(o, FluidVolume(j));
                    EmitSegments(j, upward: false);
                    foreach (FrictionSegment segment in segmentScratch)
                        OpenHole.AddSegment(o, segment);
                }
                OpenHole.EndSegments();
            }
            else
            {
                // The open hole is lumped into N2: all the fluid below its grid point
                for (int j = bitPoint; j < wellboreDepth.Count - 1; j++)
                    lumped += FluidVolume(j);
                lumped += Math.Max(bottomHoleVolume - bottomStringVolume, 0.0);
            }
            double belowLastPoint = OpenHole != null ? Math.Max(bottomHoleVolume - bottomStringVolume, 0.0) : 0.0;
            OpenHoleStorageVolume = lumped;
            if (current)
            {
                BitOutletNode.ResetStorageVolume(lumped);
                HoleBottomNode?.ResetStorageVolume(belowLastPoint);
                foreach (ConduitBranch branch in AllBranches())
                    branch.ApplyNextGeometry(time);
            }
            else
            {
                BitOutletNode.SetNextStorageVolume(lumped);
                HoleBottomNode?.SetNextStorageVolume(belowLastPoint);
            }
        }

        /// <summary>MD of a material point of the string at the evaluated time [m].</summary>
        private double MaterialToDepth(double material)
        {
            StringKinematics kin = kinematics!;
            (int e, double f) = kin.Locate(kin.MaterialDepth(material));
            return kin.DepthAt(e, f);
        }

        /// <summary>Fluid volume of wellbore interval j at the evaluated time [m³].</summary>
        private double FluidVolume(int interval)
        {
            double volume = wellboreHoleVolume[interval] - wellboreStringVolume[interval];
            if (!(volume > 1e-6 * wellboreHoleVolume[interval]))
                throw new InvalidOperationException($"The string fills the hole between {wellboreDepth[interval]:F1} and {wellboreDepth[interval + 1]:F1} m MD.");
            return volume;
        }

        /// <summary>Closed volume of the string in each wellbore interval and below the last grid point.</summary>
        private void SweepWellbore(double holeDepth)
        {
            int intervals = wellboreDepth.Count - 1;
            if (wellboreStringVolume.Length < intervals)
                wellboreStringVolume = new double[Math.Max(intervals, 2 * wellboreStringVolume.Length)];
            Array.Clear(wellboreStringVolume);
            bottomStringVolume = 0.0;
            double outlet = wellboreDepth[0];
            double last = wellboreDepth[intervals];
            int j = 0;
            for (int p = 0; p < pieces.Length; p++)
            {
                double top = Math.Max(pieceTop[p], outlet);
                double bottom = Math.Min(pieceBottom[p], holeDepth);
                if (!(bottom > top))
                    continue;
                // The interval that holds the top of the piece; the pieces come in order, so the search moves on
                while (j < intervals - 1 && wellboreDepth[j + 1] <= top)
                    j++;
                while (j > 0 && wellboreDepth[j] > top)
                    j--;
                double position = top;
                int interval = j;
                while (position < bottom)
                {
                    if (interval >= intervals || position >= last)
                    {
                        bottomStringVolume += pieceArea[p] * (bottom - Math.Max(position, last));
                        break;
                    }
                    double end = Math.Min(bottom, wellboreDepth[interval + 1]);
                    wellboreStringVolume[interval] += pieceArea[p] * (end - position);
                    position = end;
                    interval++;
                }
            }
            bottomHoleVolume = HoleVolume(last, holeDepth);
        }

        /// <summary>
        /// The pieces of wellbore interval j into <see cref="segmentScratch"/>: annulus around each string
        /// component, pipe of the hole where there is no string, merged where neither changes.
        /// </summary>
        private void EmitSegments(int interval, bool upward)
        {
            segmentScratch.Clear();
            double roughness = definition.Grid.AnnulusRoughness;
            // First string piece that ends below the top of the interval
            int p = Array.BinarySearch(pieceBottom, wellboreDepth[interval]);
            p = p >= 0 ? p + 1 : ~p;
            foreach (HolePiece hole in wellboreHolePieces[interval])
            {
                double position = hole.Top;
                while (position < hole.Bottom - 1e-12)
                {
                    while (p < pieces.Length && pieceBottom[p] <= position)
                        p++;
                    bool inString = p < pieces.Length && pieceTop[p] <= position;
                    double end = inString ? Math.Min(hole.Bottom, pieceBottom[p]) : p < pieces.Length ? Math.Min(hole.Bottom, pieceTop[p]) : hole.Bottom;
                    if (!(end > position))
                        end = hole.Bottom;
                    double length = end - position;
                    if (inString)
                    {
                        MaterialComponent component = materialComponents[pieces[p].Component];
                        FrictionSegment annular = AnnularSegment(hole.Diameter, component, roughness);
                        // Position of the pipe axis in the clearance of this cross-section, and rotation (stage 7)
                        annular.Eccentricity = Eccentricity(pieceOffset[p], annular.OuterDiameter, annular.InnerDiameter);
                        annular.AngularVelocity = pieceAngularVelocity[p];
                        AddSegment(annular, length, upward ? -pieceVelocity[p] : pieceVelocity[p], pieces[p].Component);
                    }
                    else
                    {
                        AddSegment(new FrictionSegment
                        {
                            CrossSection = FlowGeometry.Pipe,
                            OuterDiameter = hole.Diameter,
                            Roughness = roughness,
                            FlowArea = 0.25 * Math.PI * hole.Diameter * hole.Diameter
                        }, length, 0.0, -1);
                    }
                    position = end;
                }
            }
        }

        // Component of the last piece added to segmentScratch, to merge the next one into it
        private int lastSegmentComponent;

        /// <summary>Adds a piece, merged with the previous one when both have the same cross-section.</summary>
        private void AddSegment(FrictionSegment segment, double length, double wallVelocity, int component)
        {
            if (!(length > 0.0))
                return;
            if (segmentScratch.Count > 0)
            {
                FrictionSegment previous = segmentScratch[^1];
                if (component == lastSegmentComponent && previous.OuterDiameter == segment.OuterDiameter && previous.CrossSection == segment.CrossSection)
                {
                    // Same cross-section: one longer piece, with the length-weighted velocity of the string surface,
                    // and the length-weighted eccentricity and angular velocity of the string
                    double total = previous.Length + length;
                    previous.InnerWallVelocity = (previous.InnerWallVelocity * previous.Length + wallVelocity * length) / total;
                    previous.Eccentricity = (previous.Eccentricity * previous.Length + segment.Eccentricity * length) / total;
                    previous.AngularVelocity = (previous.AngularVelocity * previous.Length + segment.AngularVelocity * length) / total;
                    previous.Length = total;
                    segmentScratch[^1] = previous;
                    return;
                }
            }
            segment.Length = length;
            segment.InnerWallVelocity = wallVelocity;
            segmentScratch.Add(segment);
            lastSegmentComponent = component;
        }

        /// <summary>
        /// Shear stress of the annular fluid on the surface of the string at an MD [Pa], positive when it drags the
        /// string downwards, towards increasing MD: τ_p of note D3 (section 3.1), the opposite of the inner-wall
        /// stress of the annulus friction law. It is evaluated as the annulus branch evaluates its friction: the
        /// cross-section of the string component at that MD in the hole there, the string surface moving with the
        /// pipe, its eccentricity and rotation for the correction of stage 7, and the fluid state at that MD. Zero above
        /// the outlet, where the string is in air, and for a string at rest, which has no wellbore grid.
        /// </summary>
        /// <remarks>
        /// The stress includes the drag of the tool joints: the distributed minor loss K_d·ρ·u|u|/2 that the annulus
        /// friction adds per unit flow area is a force of the joints on the mud, so the string takes it back, spread over
        /// the body perimeter as K_d·ρ·u|u|/2·A/(π·D_body). The losses inside the string need no such term: the string and
        /// the mud inside it make one system for the effective tension.
        /// </remarks>
        /// <param name="measuredDepth">MD [m].</param>
        public double StringSurfaceShearStressAt(double measuredDepth)
        {
            if (kinematics == null || annulusItems.Count == 0 || pieces.Length == 0 || measuredDepth <= wellboreDepth[0])
                return 0.0;
            // The piece of string at the MD, from the positions of the last evaluation
            int p = Array.BinarySearch(pieceBottom, measuredDepth);
            p = p >= 0 ? p : ~p;
            p = Math.Clamp(p, 0, pieces.Length - 1);
            double hole = definition.HoleDiameterAt?.Invoke(measuredDepth) ?? throw new InvalidOperationException("A moving string needs the hole diameter at any MD.");
            FrictionSegment segment = AnnularSegment(hole, materialComponents[pieces[p].Component], definition.Grid.AnnulusRoughness);
            segment.Eccentricity = Eccentricity(pieceOffset[p], segment.OuterDiameter, segment.InnerDiameter);
            segment.AngularVelocity = pieceAngularVelocity[p];
            // The annulus abscissa runs upwards: the string surface moves towards +s when the pipe moves up
            segment.InnerWallVelocity = -pieceVelocity[p];
            segment.Length = 1.0;
            double pressure = AnnulusPressureAt(measuredDepth);
            double temperature = Network.HasTransientTemperature ? AnnulusTemperatureAt(measuredDepth) : TemperatureAt(measuredDepth, Network.Time);
            double velocity = AnnulusVelocityAt(measuredDepth);
            double density = AnnulusDensityAt(measuredDepth);
            PathSegment item = Find(AnnulusPath, measuredDepth);
            (double inner, _) = ConduitFriction.WallStresses(segment, definition.SubModels.AnnulusFriction, definition.SubModels.AnnularCorrection,
                velocity, density, definition.SubModels.Rheology.At(pressure, temperature), item.YieldShareAt(measuredDepth), item.GelStrengthAt(measuredDepth));
            double joints = 0.5 * segment.LossCoefficient * density * velocity * Math.Abs(velocity) * segment.FlowArea / (Math.PI * segment.InnerDiameter);
            // τ_i and the joints drag the fluid towards −s, downwards; the fluid drags the string the other way. Upwards
            // along −s is downwards along the MD, so the stress on the string, positive downwards, is −(τ_i + joints)
            return -(inner + joints);
        }

        /// <summary>
        /// Inputs of the annular friction correction outside the ranges its correlations were fitted on, over the run
        /// (stage 7, decision 2): one summary per kind, with the times and MDs where they were seen.
        /// </summary>
        public AnnularCorrectionMonitor CorrectionMonitor { get; } = new();

        /// <summary>
        /// Takes the inputs outside the fitted ranges that the wellbore branches recorded during the last sub-step and
        /// books them at <paramref name="time"/>, with the MDs of their grid intervals.
        /// </summary>
        private void CollectCorrectionRanges(double time)
        {
            if (annulusItems.Count > 0 && annulusItems[0].Branch is ConduitBranch annulus)
                CollectCorrectionRanges(annulus, upward: true, time);
            if (OpenHole != null)
                CollectCorrectionRanges(OpenHole, upward: false, time);
        }

        /// <summary>
        /// The ranges of a wellbore branch: annulus interval a is wellbore interval bitPoint − 1 − a, open-hole
        /// interval o is wellbore interval bitPoint + o.
        /// </summary>
        private void CollectCorrectionRanges(ConduitBranch branch, bool upward, double time)
        {
            correctionScratch.Clear();
            branch.TakeCorrectionRanges(correctionScratch);
            int last = wellboreDepth.Count - 2;
            foreach (AnnularCorrectionRangeSample sample in correctionScratch)
            {
                int first = Math.Clamp(upward ? bitPoint - 1 - sample.FirstInterval : bitPoint + sample.FirstInterval, 0, last);
                int final = Math.Clamp(upward ? bitPoint - 1 - sample.LastInterval : bitPoint + sample.LastInterval, 0, last);
                CorrectionMonitor.Record(sample.Kind, time, sample.MinimumValue, sample.MaximumValue,
                    wellboreDepth[Math.Min(first, final)], wellboreDepth[Math.Max(first, final) + 1]);
            }
        }

        /// <summary>
        /// Eccentricity e = r/((D_o − D_i)/2) of a pipe whose axis lies at <paramref name="offset"/> from the hole axis,
        /// limited to 1 (the mechanics lets the wall be penetrated a little under contact).
        /// </summary>
        private static double Eccentricity(double offset, double hole, double pipe)
        {
            double clearance = 0.5 * (hole - pipe);
            return offset > 0.0 && clearance > 0.0 ? Math.Min(offset / clearance, 1.0) : 0.0;
        }

        /// <summary>
        /// Annular cross-section around a component for the friction, as in <see cref="AnnulusHydraulicGeometry"/>:
        /// the body diameter with a radial gap of at least <see cref="AnnulusHydraulicGeometry.MinimumAnnularGap"/>,
        /// and the distributed loss of the joints (note D2 section 2.10).
        /// </summary>
        private static FrictionSegment AnnularSegment(double hole, MaterialComponent component, double roughness)
        {
            double limit = hole - 2.0 * AnnulusHydraulicGeometry.MinimumAnnularGap;
            double outer = Math.Min(component.BodyOuterDiameter, limit);
            if (!(outer > 0.0))
                throw new InvalidOperationException($"The hole diameter {hole} m leaves no annulus around the string.");
            double joint = Math.Min(Math.Max(component.JointOuterDiameter, outer), limit);
            double areaRatio = (hole * hole - joint * joint) / (hole * hole - outer * outer);
            return new FrictionSegment
            {
                CrossSection = FlowGeometry.Annulus,
                OuterDiameter = hole,
                InnerDiameter = outer,
                Roughness = roughness,
                LossCoefficient = component.JointsPerLength * DrillStringHydraulicGeometry.RestrictionLossCoefficient(areaRatio),
                FlowArea = 0.25 * Math.PI * (hole * hole - outer * outer)
            };
        }

        /// <summary>Hole pieces and hole volume of wellbore interval j, cut where the hole diameter changes.</summary>
        private void AddHoleInterval(int interval)
        {
            double top = wellboreDepth[interval], bottom = wellboreDepth[interval + 1];
            var cuts = new List<double> { top };
            foreach (double depth in definition.HoleSectionBottomDepths ?? Array.Empty<double>())
            {
                if (depth > top && depth < bottom)
                    cuts.Add(depth);
            }
            cuts.Add(bottom);
            cuts.Sort();
            var holePieces = new List<HolePiece>();
            double volume = 0.0;
            for (int c = 0; c < cuts.Count - 1; c++)
            {
                if (!(cuts[c + 1] - cuts[c] > 1e-9))
                    continue;
                double diameter = definition.HoleDiameterAt!(0.5 * (cuts[c] + cuts[c + 1]));
                if (!(diameter > 0.0) || double.IsInfinity(diameter))
                    throw new ArgumentException($"The hole diameter at MD {cuts[c]:F1} m is {diameter} m.");
                holePieces.Add(new HolePiece(cuts[c], cuts[c + 1], diameter));
                volume += 0.25 * Math.PI * diameter * diameter * (cuts[c + 1] - cuts[c]);
            }
            wellboreHolePieces.Add(holePieces.ToArray());
            wellboreHoleVolume.Add(volume);
        }

        /// <summary>Hole volume between two MDs below the last grid point [m³].</summary>
        private double HoleVolume(double top, double bottom)
        {
            if (!(bottom > top))
                return 0.0;
            double diameter = AnnulusHydraulicGeometry.EquivalentHoleDiameter(definition.HoleDiameterAt!, top, bottom);
            return 0.25 * Math.PI * diameter * diameter * (bottom - top);
        }

        /// <summary>The grid point nearest to an MD, with at least two annulus intervals above it.</summary>
        private int NearestGridPoint(double depth)
        {
            int best = MinimumAnnulusIntervals;
            for (int i = MinimumAnnulusIntervals; i < wellboreDepth.Count; i++)
            {
                if (Math.Abs(wellboreDepth[i] - depth) < Math.Abs(wellboreDepth[best] - depth))
                    best = i;
            }
            return best;
        }

        /// <summary>The annulus over grid points 0 … k and, when it spans two intervals, the open hole over k … N.</summary>
        private (ConduitBranch Annulus, ConduitBranch? OpenHole) CreateWellboreBranches(int k)
        {
            Func<double, double> tvd = definition.VerticalDepthAt;
            HydraulicGridSettings grid = definition.Grid;
            double bit = wellboreDepth[k];
            double outlet = wellboreDepth[0];
            // Annulus: s upwards from N2
            double[] annulusAbscissa = Enumerable.Range(0, k + 1).Select(i => i == 0 ? 0.0 : bit - wellboreDepth[k - i]).ToArray();
            annulusAbscissa[k] = bit - outlet;
            var annulusGeometry = ConduitGeometry.Pipe(FlowPath.Upward(tvd, bit, outlet), definition.HoleDiameterAt!(Math.Max(bit - 1e-6, outlet)), grid.AnnulusRoughness);
            var annulus = new ConduitBranch("annulus (wellbore grid)", annulusGeometry, annulusAbscissa, definition.SubModels);
            int last = wellboreDepth.Count - 1;
            if (last - k < MinimumOpenHoleIntervals)
                return (annulus, null);
            // Open hole: s downwards from N2
            double[] openAbscissa = Enumerable.Range(0, last - k + 1).Select(i => wellboreDepth[k + i] - bit).ToArray();
            openAbscissa[0] = 0.0;
            var openGeometry = ConduitGeometry.Pipe(FlowPath.Downward(tvd, bit, wellboreDepth[last]), definition.HoleDiameterAt!(Math.Min(bit + 1e-6, wellboreDepth[last])), grid.AnnulusRoughness);
            return (annulus, new ConduitBranch("open hole (wellbore grid)", openGeometry, openAbscissa, definition.SubModels));
        }

        /// <summary>
        /// Events at the start of a sub-step (note D2 sections 3 and 4): grid points appended as the hole deepens,
        /// N2 snapped to the grid point nearest to the bit (with hysteresis), and the open hole a conduit or a
        /// storage depending on how many intervals it spans.
        /// </summary>
        private void HandleWellboreEvents(double time)
        {
            StringKinematics kin = kinematics!;
            kin.Evaluate(time);
            double holeDepth = kin.HoleDepth;
            bool appended = false;
            while (holeDepth - wellboreDepth[^1] >= appendSpacing * (1.0 - 1e-9))
            {
                wellboreDepth.Add(wellboreDepth[^1] + appendSpacing);
                AddHoleInterval(wellboreDepth.Count - 2);
                appended = true;
            }
            int last = wellboreDepth.Count - 1;
            int k = bitPoint;
            double bit = kin.BitDepth;
            while (k < last && bit > wellboreDepth[k] + (0.5 + SnapHysteresis) * (wellboreDepth[k + 1] - wellboreDepth[k]))
                k++;
            while (k > MinimumAnnulusIntervals && bit < wellboreDepth[k] - (0.5 + SnapHysteresis) * (wellboreDepth[k] - wellboreDepth[k - 1]))
                k--;
            bool openHoleConduit = last - k >= MinimumOpenHoleIntervals;
            bool switched = openHoleConduit != (OpenHole != null);
            if (k == bitPoint && !switched && !(appended && OpenHole != null))
            {
                if (appended)
                    Book(RemappingEventKind.HoleDeepening, time, 0.0);
                return;
            }
            RemappingEventKind kind = k != bitPoint ? RemappingEventKind.BitCrossing : switched ? RemappingEventKind.OpenHoleSwitch : RemappingEventKind.HoleDeepening;
            double massBefore = Network.Mass;
            double[]? fluidsBefore = FluidMassesNow();
            RebuildWellbore(time, k);
            Book(kind, time, Network.Mass - massBefore);
            BookFluids(fluidsBefore, fromPit: false);
        }

        /// <summary>Books an event and its mass change.</summary>
        private void Book(RemappingEventKind kind, double time, double change)
        {
            events.Add(new RemappingEvent(kind, time, change));
            EventMass += change;
        }

        /// <summary>
        /// Replaces the annulus and open-hole branches for N2 at grid point <paramref name="newBitPoint"/>, keeping
        /// the pressures of the grid points. The interval that changes branch takes the flux of the junction it
        /// joins (note D2 section 3), so the jump of the flux moves with N2. Points that were inside the lumped
        /// open hole get the hydrostatic pressure below N2.
        /// </summary>
        private void RebuildWellbore(double time, int newBitPoint)
        {
            int last = wellboreDepth.Count - 1;
            int oldBitPoint = bitPoint;
            ConduitBranch oldAnnulus = annulusItems[0].Branch!;
            ConduitBranch? oldOpenHole = OpenHole;
            // Stage 11: the fluids along the wellbore grid, from the outlet down, as pieces between fractional grid indices
            List<(double From, double To, double[] MassFractions)>? wellboreLayout = oldAnnulus.CarriesComposition
                ? WellboreLayout(oldAnnulus, oldOpenHole, oldBitPoint, last)
                : null;
            double drift = (oldAnnulus.BatchMass + (oldOpenHole?.BatchMass ?? 0.0)) / (oldAnnulus.Mass + (oldOpenHole?.Mass ?? 0.0));
            // State on the wellbore grid: pressure, velocity on the shallower (L) and deeper (R) side of each point,
            // positive downwards, cavity, and whether a branch held the point
            var pressure = new double[last + 1];
            var left = new double[last + 1];
            var right = new double[last + 1];
            var cavity = new double[last + 1];
            var known = new bool[last + 1];
            for (int a = 0; a <= oldBitPoint; a++)
            {
                int i = oldBitPoint - a;
                pressure[i] = oldAnnulus.Pressure[a];
                right[i] = -oldAnnulus.VelocityLeftAt(a);
                left[i] = -oldAnnulus.VelocityRightAt(a);
                cavity[i] = oldAnnulus.CavityAt(a);
                known[i] = true;
            }
            right[oldBitPoint] = 0.0;
            if (oldOpenHole != null)
            {
                for (int o = 0; o <= oldOpenHole.IntervalCount; o++)
                {
                    int i = oldBitPoint + o;
                    pressure[i] = oldOpenHole.Pressure[o];
                    right[i] = oldOpenHole.VelocityRightAt(o);
                    if (o > 0)
                        left[i] = oldOpenHole.VelocityLeftAt(o);
                    cavity[i] = oldOpenHole.CavityAt(o);
                    known[i] = true;
                }
            }
            // Stage 12: the temperature along the wellbore grid and the rock around it, before the points without a state
            // are filled
            double[]? wellboreTemperature = oldAnnulus.HasTransientTemperature ? CollectWellboreTemperature(oldAnnulus, oldOpenHole, oldBitPoint, last, known, time) : null;
            FormationColumn?[]? wellboreRock = wellboreTemperature != null ? CollectWellboreRock(oldAnnulus, oldOpenHole, oldBitPoint, last) : null;
            // Points without a state (inside the lumped open hole, or new at the bottom): hydrostatic from above
            for (int i = 1; i <= last; i++)
            {
                if (known[i])
                    continue;
                pressure[i] = pressure[i - 1] + HydrostaticIncrement(pressure[i - 1], wellboreDepth[i - 1], wellboreDepth[i], time);
                left[i] = right[i] = cavity[i] = 0.0;
                known[i] = true;
            }

            // Geometry at this time, for the equivalent areas of the intervals that change branch
            kinematics!.Evaluate(time);
            UpdatePieces();
            SweepWellbore(Math.Max(kinematics.HoleDepth, wellboreDepth[^1]));
            double Area(int j) => FluidVolume(j) / (wellboreDepth[j + 1] - wellboreDepth[j]);
            double Density(int i) => definition.SubModels.LiquidPvt.Density(pressure[i], wellboreTemperature?[i] ?? TemperatureAt(wellboreDepth[i], time));
            // N2 moves down: interval [k, k+1] joins the annulus and carries its flux
            for (int k = oldBitPoint; k < newBitPoint; k++)
            {
                double flux = Density(k) * (k > 0 ? Area(k - 1) : Area(k)) * left[k];
                right[k] = flux / (Density(k) * Area(k));
                left[k + 1] = flux / (Density(k + 1) * Area(k));
                cavity[k + 1] = 0.0;
            }
            // N2 moves up: interval [k−1, k] joins the open hole and carries its flux (none when it was lumped)
            for (int k = oldBitPoint; k > newBitPoint; k--)
            {
                double flux = oldOpenHole != null || k < oldBitPoint ? Density(k) * Area(k) * right[k] : 0.0;
                left[k] = flux / (Density(k) * Area(k - 1));
                right[k - 1] = flux / (Density(k - 1) * Area(k - 1));
                cavity[k - 1] = 0.0;
            }

            // New branches, connected in place of the old ones
            (ConduitBranch annulus, ConduitBranch? openHole) = CreateWellboreBranches(newBitPoint);
            BitOutletNode.Disconnect(oldAnnulus, FlowPathEnd.Inlet);
            AnnulusOutletNode.Disconnect(oldAnnulus, FlowPathEnd.Outlet);
            BitOutletNode.Connect(annulus, FlowPathEnd.Inlet);
            AnnulusOutletNode.Connect(annulus, FlowPathEnd.Outlet);
            if (oldOpenHole != null)
            {
                BitOutletNode.Disconnect(oldOpenHole, FlowPathEnd.Inlet);
                HoleBottomNode!.Disconnect(oldOpenHole, FlowPathEnd.Outlet);
            }
            if (openHole != null)
            {
                BitOutletNode.Connect(openHole, FlowPathEnd.Inlet);
                HoleBottomNode ??= new HydraulicNode("hole bottom", new ClosedEndBoundaryCondition());
                HoleBottomNode.Connect(openHole, FlowPathEnd.Outlet);
            }
            else
            {
                HoleBottomNode = null;
            }
            OpenHole = openHole;
            bitPoint = newBitPoint;
            annulusItems[0] = new Item(wellboreDepth[0], wellboreDepth[newBitPoint], annulus.Area, annulus, null, annulus.Name);
            annulusPath[0] = Segment(annulusItems[0], downward: false);
            // Geometry of the new branches, then their state
            UpdateGeometry(time, current: true);
            int count = newBitPoint + 1;
            var p = new double[count];
            var l = new double[count];
            var r = new double[count];
            var c = new double[count];
            for (int a = 0; a < count; a++)
            {
                int i = newBitPoint - a;
                p[a] = pressure[i];
                // s upwards: the side towards lower s is the deeper one
                l[a] = -right[i];
                r[a] = -left[i];
                c[a] = cavity[i];
            }
            annulus.SetFullState(p, l, r, c, time);
            if (wellboreLayout != null)
                annulus.ImportLayout(Slice(wellboreLayout, 0.0, newBitPoint, newBitPoint, reverse: true));
            if (openHole != null)
            {
                count = last - newBitPoint + 1;
                p = new double[count];
                l = new double[count];
                r = new double[count];
                c = new double[count];
                for (int o = 0; o < count; o++)
                {
                    int i = newBitPoint + o;
                    p[o] = pressure[i];
                    l[o] = left[i];
                    r[o] = right[i];
                    c[o] = cavity[i];
                }
                openHole.SetFullState(p, l, r, c, time);
                if (wellboreLayout != null)
                    openHole.ImportLayout(Slice(wellboreLayout, newBitPoint, last, newBitPoint, reverse: false));
            }
            // The mud keeps its gel in its interval of the wellbore grid; a lumped or new open hole has none
            GelState GelOf(int j) => j < oldBitPoint ? oldAnnulus.GelStateOf(oldBitPoint - 1 - j)
                : oldOpenHole != null && j - oldBitPoint < oldOpenHole.IntervalCount ? oldOpenHole.GelStateOf(j - oldBitPoint) : default;
            annulus.SetGelStates(a => GelOf(newBitPoint - 1 - a));
            openHole?.SetGelStates(o => GelOf(newBitPoint + o));
            if (wellboreLayout != null)
                CarryDrift(drift, annulus, openHole);
            if (wellboreTemperature != null)
            {
                // Stage 12: the fluid keeps its temperature at its grid point, the rock its temperatures at its MD
                annulus.SetTemperatureState(Enumerable.Range(0, newBitPoint + 1).Select(a => wellboreTemperature[newBitPoint - a]).ToArray());
                openHole?.SetTemperatureState(Enumerable.Range(0, last - newBitPoint + 1).Select(o => wellboreTemperature[newBitPoint + o]).ToArray());
                ConfigureThermalWalls();
                for (int a = 0; a <= newBitPoint; a++)
                    CarryRock(annulus.FormationAt(a), wellboreRock![newBitPoint - a]);
                if (openHole != null)
                {
                    for (int o = 0; o <= last - newBitPoint; o++)
                        CarryRock(openHole.FormationAt(o), wellboreRock![newBitPoint + o]);
                }
            }
            Network = HydraulicNetwork.Rebuild(AllBranches(), AllNodes().ToList(), networkLinks, definition.Grid.TargetCourantNumber, time);
            if (wellboreLayout != null && BitOutletNode.CarriesComposition)
            {
                // The storage of N2 holds the lumped open hole when there is one: its fluids below N2
                if (openHole == null && last > newBitPoint)
                    BitOutletNode.RebaseStorage(MeanComposition(Slice(wellboreLayout, newBitPoint, last, newBitPoint, reverse: false)));
                else
                    BitOutletNode.RebaseStorage(BitOutletNode.StorageCompositionSpan);
            }
        }

        /// <summary>
        /// Stage 11: the batches of conduits rebuilt by an event, laid out again from the pressure field, hold the mass of that
        /// field; the batches of the old conduits held what the transport carried in, which differs from it by the scheme's
        /// own inventory residual. Scaled by the ratio <paramref name="drift"/> of the old batches to the old field, the new
        /// batches keep that difference, so that an event books the change of the field only (with one fluid,
        /// <see cref="EventMass"/>) and not the residual accumulated since the state was set.
        /// </summary>
        private static void CarryDrift(double drift, ConduitBranch first, ConduitBranch? second)
        {
            double batches = first.BatchMass + (second?.BatchMass ?? 0.0);
            double field = first.Mass + (second?.Mass ?? 0.0);
            if (!(batches > 0.0) || !(field > 0.0) || !double.IsFinite(drift))
                return;
            double factor = drift * field / batches;
            first.ScaleBatches(factor);
            second?.ScaleBatches(factor);
        }

        /// <summary>
        /// Stage 11: the fluids of the annulus and the open hole (or the lumped open hole at N2) along the wellbore grid, from
        /// the outlet (index 0) down to the last point, as pieces between fractional grid indices.
        /// </summary>
        private List<(double From, double To, double[] MassFractions)> WellboreLayout(ConduitBranch annulus, ConduitBranch? openHole, int bit, int last)
        {
            var layout = new List<(double From, double To, double[] MassFractions)>();
            // The annulus runs upwards from N2: its index a is the wellbore point bit − a
            List<(double From, double To, double[] MassFractions)> annular = annulus.ExportLayout();
            for (int k = annular.Count - 1; k >= 0; k--)
                layout.Add((bit - annular[k].To, bit - annular[k].From, annular[k].MassFractions));
            if (openHole != null)
            {
                foreach (var (from, to, massFractions) in openHole.ExportLayout())
                    layout.Add((bit + from, bit + to, massFractions));
            }
            else if (last > bit)
            {
                layout.Add((bit, last, BitOutletNode.CarriesComposition ? BitOutletNode.StorageCompositionSpan.ToArray() : annular[0].MassFractions));
            }
            // Points appended at the bottom since hold the deepest fluid
            if (layout[^1].To < last)
                layout[^1] = (layout[^1].From, last, layout[^1].MassFractions);
            return layout;
        }

        /// <summary>
        /// The pieces of a wellbore layout between two wellbore indices, in the indices of a branch whose index 0 is the
        /// wellbore point <paramref name="origin"/>: x − origin downwards, origin − x upwards (<paramref name="reverse"/>),
        /// in the order of the branch.
        /// </summary>
        private static List<(double From, double To, double[] MassFractions)> Slice(List<(double From, double To, double[] MassFractions)> layout, double from, double to, double origin, bool reverse)
        {
            var slice = new List<(double From, double To, double[] MassFractions)>();
            foreach (var (pieceFrom, pieceTo, massFractions) in layout)
            {
                double a = Math.Max(pieceFrom, from), b = Math.Min(pieceTo, to);
                if (b > a)
                    slice.Add(reverse ? (origin - b, origin - a, massFractions) : (a - origin, b - origin, massFractions));
            }
            if (reverse)
                slice.Reverse();
            return slice;
        }

        /// <summary>
        /// Stage 12: the fluid temperature at every point of the wellbore grid, from the outlet down: the annulus and the open
        /// hole where they held the point, the storage of N2 for a lumped open hole, the deepest fluid for points appended
        /// at the bottom since.
        /// </summary>
        private double[] CollectWellboreTemperature(ConduitBranch annulus, ConduitBranch? openHole, int bit, int last, bool[] held, double time)
        {
            var temperature = new double[last + 1];
            int deepest = 0;
            for (int a = 0; a <= bit; a++)
                temperature[bit - a] = annulus.Temperature[a];
            deepest = bit;
            if (openHole != null)
            {
                for (int o = 1; o <= openHole.IntervalCount && bit + o <= last; o++)
                {
                    temperature[bit + o] = openHole.Temperature[o];
                    deepest = bit + o;
                }
            }
            double stored = BitOutletNode.StorageTemperature;
            for (int i = 0; i <= last; i++)
            {
                if (held[i] || i <= deepest)
                    continue;
                temperature[i] = openHole == null && stored > 0.0 ? stored : temperature[deepest] > 0.0 ? temperature[deepest] : TemperatureAt(wellboreDepth[i], time);
            }
            return temperature;
        }

        /// <summary>Stage 12: the rock around every point of the wellbore grid, from the branches that held it.</summary>
        private static FormationColumn?[] CollectWellboreRock(ConduitBranch annulus, ConduitBranch? openHole, int bit, int last)
        {
            var rock = new FormationColumn?[last + 1];
            for (int a = 0; a <= bit; a++)
                rock[bit - a] = annulus.FormationAt(a);
            if (openHole != null)
            {
                for (int o = 0; o <= openHole.IntervalCount && bit + o <= last; o++)
                    rock[bit + o] ??= openHole.FormationAt(o);
            }
            return rock;
        }

        /// <summary>Stage 12: a new column of rock takes the temperatures of the old one at the same MD.</summary>
        private static void CarryRock(FormationColumn? target, FormationColumn? source)
        {
            if (target != null && source != null && !ReferenceEquals(target, source) && target.CellCount == source.CellCount)
                target.CopyFrom(source);
        }

        /// <summary>Length-weighted mean of the mass fractions of pieces.</summary>
        private static double[] MeanComposition(List<(double From, double To, double[] MassFractions)> pieces)
        {
            var mean = new double[pieces[0].MassFractions.Length];
            double length = 0.0;
            foreach (var (from, to, massFractions) in pieces)
            {
                for (int k = 0; k < mean.Length; k++)
                    mean[k] += (to - from) * massFractions[k];
                length += to - from;
            }
            for (int k = 0; k < mean.Length; k++)
                mean[k] /= length;
            return mean;
        }

        /// <summary>Fractional grid index of a depth on a grid of increasing depths, clamped to the grid.</summary>
        private static double GridIndexOfDepth(double[] depths, double depth)
        {
            if (!(depth > depths[0]))
                return 0.0;
            int last = depths.Length - 1;
            if (!(depth < depths[last]))
                return last;
            int j = Array.BinarySearch(depths, depth);
            if (j >= 0)
                return j;
            j = ~j - 1;
            return j + (depth - depths[j]) / (depths[j + 1] - depths[j]);
        }

        /// <summary>Depth of a fractional grid index on a grid of depths.</summary>
        private static double DepthOfGridIndex(double[] depths, double x)
        {
            int j = Math.Clamp((int)Math.Floor(x), 0, depths.Length - 2);
            return depths[j] + (x - j) * (depths[j + 1] - depths[j]);
        }

        /// <summary>Pieces of the string at their MDs at the evaluated time, without the rest of the geometry.</summary>
        private void UpdatePieces()
        {
            StringKinematics kin = kinematics!;
            double poisson = kin.PoissonRatio;
            for (int p = 0; p < pieces.Length; p++)
            {
                StringPiece piece = pieces[p];
                int e = piece.Element;
                double fTop = kin.Fraction(e, kin.MaterialDepth(piece.Top));
                double fBottom = kin.Fraction(e, kin.MaterialDepth(piece.Bottom));
                pieceTop[p] = kin.DepthAt(e, fTop);
                pieceBottom[p] = kin.DepthAt(e, fBottom);
                double contraction = 1.0 - poisson * kin.Strain(e);
                pieceArea[p] = piece.ClosedArea * contraction * contraction;
                double middle = 0.5 * (fTop + fBottom);
                pieceVelocity[p] = kin.VelocityAt(e, middle);
                pieceAngularVelocity[p] = kin.AngularVelocityAt(e, middle);
                pieceOffset[p] = kin.LateralOffsetAt(e, middle);
            }
        }

        /// <summary>Hydrostatic pressure increment from one MD down to another, one Runge–Kutta step of dp = ρ(p, T)·g·dz [Pa].</summary>
        private double HydrostaticIncrement(double startPressure, double fromDepth, double toDepth, double time)
        {
            Func<double, double> tvd = definition.VerticalDepthAt;
            var pvt = definition.SubModels.LiquidPvt;
            double gdz = Constants.GravitationalAcceleration * (tvd(toDepth) - tvd(fromDepth));
            double t1 = TemperatureAt(fromDepth, time), t2 = TemperatureAt(0.5 * (fromDepth + toDepth), time), t3 = TemperatureAt(toDepth, time);
            double rho1 = pvt.Density(startPressure, t1);
            double rho2 = pvt.Density(startPressure + 0.5 * gdz * rho1, t2);
            double rho3 = pvt.Density(startPressure + 0.5 * gdz * rho2, t2);
            double rho4 = pvt.Density(startPressure + gdz * rho3, t3);
            return gdz * (rho1 + 2.0 * rho2 + 2.0 * rho3 + rho4) / 6.0;
        }
    }
}
