using NORCE.Drilling.Simulator4nDOF.ModelShared;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry
{
    /// <summary>
    /// One drill-string component as the hydraulic model sees it: its measured-depth range in the hole, the
    /// body diameters, its tool joints, and the hydraulic data of its parts.
    /// </summary>
    /// <remarks>
    /// A repeated component (drill pipe, heavy-weight pipe, collars) has a body, its longest part, and joints,
    /// its other parts. Each repetition holds one joint restriction: inside the string it narrows the bore to
    /// <see cref="JointInnerDiameter"/>, in the annulus it widens the string to <see cref="JointOuterDiameter"/>.
    /// The restrictions enter the conduits as distributed minor losses, not as grid features.
    /// </remarks>
    public sealed record StringComponentSection
    {
        /// <summary>Name of the component.</summary>
        public required string Name { get; init; }

        /// <summary>Component type.</summary>
        public required DrillStringComponentTypes Type { get; init; }

        /// <summary>MD of the top of the component in the hole [m].</summary>
        public required double TopDepth { get; init; }

        /// <summary>MD of the bottom of the component in the hole [m].</summary>
        public required double BottomDepth { get; init; }

        /// <summary>Length in the hole [m].</summary>
        public double Length => BottomDepth - TopDepth;

        /// <summary>Inner diameter of the body [m].</summary>
        public required double InnerDiameter { get; init; }

        /// <summary>Outer diameter of the body [m].</summary>
        public required double OuterDiameter { get; init; }

        /// <summary>Smallest inner diameter of the joints [m]; the body's when the component has no joints.</summary>
        public required double JointInnerDiameter { get; init; }

        /// <summary>Largest outer diameter of the joints [m]; the body's when the component has no joints.</summary>
        public required double JointOuterDiameter { get; init; }

        /// <summary>Joint restrictions per metre [1/m]; zero without joints.</summary>
        public required double JointsPerLength { get; init; }

        /// <summary>Pressure-loss constant below the threshold flow rate, from the parts [Pa·s²/m⁶]; null when not given.</summary>
        public double? LowFlowRateConstant { get; init; }

        /// <summary>Pressure-loss constant above the threshold flow rate [Pa·s²/m⁶]; null when not given.</summary>
        public double? HighFlowRateConstant { get; init; }

        /// <summary>Threshold flow rate between the two constants [m³/s]; null when not given.</summary>
        public double? ThresholdFlowRate { get; init; }

        /// <summary>Total flow area of the nozzles, for a bit [m²]; null when not given.</summary>
        public double? TotalFlowArea { get; init; }

        /// <summary>
        /// Mean closed cross-section of the component, Σ π·OD²/4·ℓ over its parts divided by their length, joints
        /// included [m²]: the steel and bore volume it displaces per metre (stage 6, note D2 section 2.10). Zero
        /// when not computed; <see cref="DisplacementArea"/> then falls back to the body.
        /// </summary>
        public double ClosedArea { get; init; }

        /// <summary>Closed cross-section for the displacement: <see cref="ClosedArea"/>, or that of the body when it is not given [m²].</summary>
        public double DisplacementArea => ClosedArea > 0.0 ? ClosedArea : 0.25 * Math.PI * OuterDiameter * OuterDiameter;

        /// <summary>True when the parts give pressure-loss constants.</summary>
        public bool HasPressureLossConstants => (LowFlowRateConstant ?? 0.0) > 0.0 || (HighFlowRateConstant ?? 0.0) > 0.0;

        /// <summary>
        /// Distributed minor loss of the joint restrictions inside the string, K_d = (joints per metre)·K, with K
        /// referred to the body velocity (<see cref="DrillStringHydraulicGeometry.RestrictionLossCoefficient"/>) [1/m].
        /// The area ratio is that of the bores, σ = (D_joint,inner/D_inner)²; without joints σ = 1 and K_d = 0.
        /// </summary>
        public double InteriorLossCoefficient =>
            JointsPerLength * DrillStringHydraulicGeometry.RestrictionLossCoefficient(JointInnerDiameter * JointInnerDiameter / (InnerDiameter * InnerDiameter));
    }

    /// <summary>
    /// Hydraulic geometry of the drill string, from the raw drill-string parts (stage 2 of the integration
    /// plan): one <see cref="StringComponentSection"/> per component in the hole, from the top of the string to
    /// the bit. The mechanical elements are not reused: they average diameters over merged components, while
    /// friction scales with D⁻⁴ to D⁻⁵.
    /// </summary>
    /// <remarks>
    /// The section list of the drill-string description may start at the bit or at the top; like
    /// <c>SimulatorDrillString</c>, a list starting with drill pipe or heavy-weight pipe is read top first.
    /// Components are stacked from the bit upwards and cut at the top of the string; the parts above it are not
    /// in the hole. The bit is a zero-length element hydraulically: its length is given to the component above
    /// it, and its nozzles become an orifice between the string and the annulus.
    /// </remarks>
    public sealed class DrillStringHydraulicGeometry
    {
        // 0.75 in² is a common total flow area, about three 18/32-in nozzles (3 × 0.249 in²)
        /// <summary>Total flow area used when the bit gives none: 0.75 in² [m²]. Shown in the model outputs.</summary>
        public const double DefaultBitTotalFlowArea = 0.75 * 0.0254 * 0.0254;

        /// <summary>Diameters closer than this are equal when components are compared [m].</summary>
        private const double DiameterTolerance = 1e-4;

        // Private: a geometry is only built by FromDrillString, which orders and cuts the components
        private DrillStringHydraulicGeometry(IReadOnlyList<StringComponentSection> components, StringComponentSection bit, double topDepth, double bitDepth, double bitLength)
        {
            Components = components;
            Bit = bit;
            TopDepth = topDepth;
            BitDepth = bitDepth;
            BitLength = bitLength;
        }

        /// <summary>
        /// Length of the bit [m]. Hydraulically the bit has no length (it is given to the component above it), but
        /// the displacement of a moving string sees its closed outer diameter over this length (stage 6).
        /// </summary>
        public double BitLength { get; }

        /// <summary>Components in the hole from the top of the string to the component above the bit.</summary>
        public IReadOnlyList<StringComponentSection> Components { get; }

        /// <summary>The bit, with a zero length at <see cref="BitDepth"/>.</summary>
        public StringComponentSection Bit { get; }

        /// <summary>MD of the top of the string [m].</summary>
        public double TopDepth { get; }

        /// <summary>MD of the bit [m].</summary>
        public double BitDepth { get; }

        /// <summary>Total flow area of the bit nozzles: the bit's own, or <see cref="DefaultBitTotalFlowArea"/> [m²].</summary>
        public double BitTotalFlowArea => Bit.TotalFlowArea ?? DefaultBitTotalFlowArea;

        /// <summary>True when the bit gave no total flow area and the default is used.</summary>
        public bool UsesDefaultBitTotalFlowArea => Bit.TotalFlowArea == null;

        /// <summary>Volume inside the string, bodies only [m³].</summary>
        public double InteriorVolume => Components.Sum(c => 0.25 * Math.PI * c.InnerDiameter * c.InnerDiameter * c.Length);

        /// <summary>
        /// Loss coefficient of one restriction of area ratio σ = A_restriction/A, referred to the velocity in
        /// A: the sudden contraction into the restriction, 0.5·(1 − σ) on the restriction velocity, and the
        /// Borda–Carnot expansion out of it, (1 − σ)² on the restriction velocity:
        /// K = [(1 − σ)² + 0.5·(1 − σ)]/σ². Zero when σ ≥ 1.
        /// </summary>
        public static double RestrictionLossCoefficient(double areaRatio)
        {
            // A closed restriction (σ = 0) would have an infinite loss; NaN is rejected too
            if (!(areaRatio > 0.0))
                throw new ArgumentOutOfRangeException(nameof(areaRatio), "The area ratio of a restriction must be positive.");
            // No narrowing, no loss
            if (areaRatio >= 1.0)
                return 0.0;
            // 1 − σ, the fraction of the area that the restriction blocks
            double open = 1.0 - areaRatio;
            // Expansion (1 − σ)² plus contraction 0.5·(1 − σ), both on the restriction velocity u/σ: dividing by σ²
            // refers them to the velocity u of the full area
            return (open * open + 0.5 * open) / (areaRatio * areaRatio);
        }

        /// <summary>Body outer diameter of the string at an MD [m]; zero above the string and below the bit.</summary>
        public double OuterDiameterAt(double measuredDepth) => ComponentAt(measuredDepth)?.OuterDiameter ?? 0.0;

        /// <summary>The component at an MD, the upper one on a boundary; null outside the string.</summary>
        public StringComponentSection? ComponentAt(double measuredDepth)
        {
            // Components are listed from the top, so on a boundary the first match is the upper component
            foreach (StringComponentSection component in Components)
            {
                if (measuredDepth >= component.TopDepth && measuredDepth <= component.BottomDepth)
                    return component;
            }
            // Above the top of the string or below the bit
            return null;
        }

        /// <summary>Builds the geometry of the part of the drill string that is in the hole.</summary>
        /// <remarks>
        /// A section with <c>Count = 0</c> is repeated zero times: it is not part of the string and is left out, as in
        /// <c>SimulatorDrillString</c>, so the hydraulic and mechanical strings have the same components and lengths.
        /// A negative count is not a valid description and is rejected.
        /// </remarks>
        /// <param name="drillString">Drill-string description with its sections, components and parts.</param>
        /// <param name="bitDepth">MD of the bit [m].</param>
        /// <param name="topOfStringDepth">MD of the top of the string [m]; the string is cut there.</param>
        public static DrillStringHydraulicGeometry FromDrillString(DrillString drillString, double bitDepth, double topOfStringDepth)
        {
            ArgumentNullException.ThrowIfNull(drillString);
            // Both depths finite, and the top of the string strictly above the bit
            if (!double.IsFinite(bitDepth) || !double.IsFinite(topOfStringDepth) || !(topOfStringDepth < bitDepth))
                throw new ArgumentOutOfRangeException(nameof(topOfStringDepth), "The top of the string must lie above the bit.");
            // The (component, repetitions) units of the description, ordered from the bit upwards
            List<(DrillStringComponent Component, int Count)> units = BitFirstUnits(drillString);
            if (units.Count == 0)
                throw new ArgumentException("The drill string has no component.", nameof(drillString));

            // Stack the components from the bit upwards: "bottom" is the MD reached by the stack so far, and
            // "pendingBitLength" the length of the bit, still to be given to the component above it
            var components = new List<StringComponentSection>();
            StringComponentSection? bit = null;
            double bottom = bitDepth;
            double pendingBitLength = 0.0;
            double bitLength = 0.0;
            foreach (var (component, count) in units)
            {
                // The stack has reached the top of the string: the remaining components are not in the hole
                if (!(bottom > topOfStringDepth))
                    break;
                // The parts that have a length; a component without any has no hydraulic extent and is skipped
                DrillStringComponentPart[] parts = component.PartList?.Where(part => part != null && part.TotalLength > 0.0).ToArray() ?? Array.Empty<DrillStringComponentPart>();
                if (parts.Length == 0)
                    continue;
                // Length of the component in the string: one repetition (the sum of its parts) times the
                // repetitions of its section, at least one since sections with Count = 0 are left out [m]
                double unitLength = count * parts.Sum(part => part.TotalLength);
                // A bit at the very bottom is the bit: a zero-length element at the bit depth, whose length is
                // passed on to the component above it so that the components keep their depths
                if (component.Type == DrillStringComponentTypes.Bit && bit == null && components.Count == 0)
                {
                    bit = Describe(component, parts, count, bitDepth, bitDepth);
                    pendingBitLength = unitLength;
                    bitLength = unitLength;
                    continue;
                }
                // Place the component on top of the stack, extended by the bit length when it sits on the bit,
                // and cut at the top of the string
                double length = unitLength + pendingBitLength;
                pendingBitLength = 0.0;
                double top = Math.Max(bottom - length, topOfStringDepth);
                components.Add(Describe(component, parts, count, top, bottom));
                bottom = top;
            }
            if (components.Count == 0)
                throw new ArgumentException("The drill string has no component above the bit inside the hole.", nameof(drillString));
            // No bit component: a bit without nozzle data (so the default total flow area applies), with the
            // diameters of the lowest component (components[0] while the list is still bit first)
            bit ??= new StringComponentSection
            {
                Name = "Bit",
                Type = DrillStringComponentTypes.Bit,
                TopDepth = bitDepth,
                BottomDepth = bitDepth,
                InnerDiameter = components[0].InnerDiameter,
                OuterDiameter = components[0].OuterDiameter,
                JointInnerDiameter = components[0].InnerDiameter,
                JointOuterDiameter = components[0].OuterDiameter,
                JointsPerLength = 0.0
            };
            // The stack was built from the bit upwards; the geometry lists the components from the top. The top
            // of the string is that of the uppermost component: the requested depth, or deeper when the string is
            // shorter than the hole
            components.Reverse();
            return new DrillStringHydraulicGeometry(components, bit, components[0].TopDepth, bitDepth, bitLength);
        }

        /// <summary>
        /// The (component, repetitions) units of the description, ordered from the bit upwards. Sections with
        /// <c>Count = 0</c> are left out; a negative count throws <see cref="ArgumentException"/>.
        /// </summary>
        private static List<(DrillStringComponent Component, int Count)> BitFirstUnits(DrillString drillString)
        {
            // Sections that have a component list
            var listed = drillString.DrillStringSectionList?.Where(section => section?.SectionComponentList != null).ToList() ?? new List<DrillStringSection>();
            if (listed.Any(section => section.Count < 0))
                throw new ArgumentException("A drill-string section has a negative count.", nameof(drillString));
            // A section repeated zero times is not in the string: leave it out before anything else, so that it
            // decides neither the order of the list below nor the length, the joints or the constants of the string
            var sections = listed.Where(section => section.Count > 0).ToList();
            // Every component of every section, with the repetition count of its section (as in
            // SimulatorDrillString, a repeated section is stacked component by component)
            var units = new List<(DrillStringComponent, int)>();
            foreach (DrillStringSection section in sections)
            {
                foreach (DrillStringComponent component in section.SectionComponentList)
                {
                    if (component != null)
                        units.Add((component, section.Count));
                }
            }
            // A list that starts with drill pipe or heavy-weight pipe is given top first: reverse it to start at
            // the bit, as SimulatorDrillString does
            if (units.Count > 0 && (units[0].Item1.Type == DrillStringComponentTypes.DrillPipe || units[0].Item1.Type == DrillStringComponentTypes.HeavyWeightDrillPipe))
                units.Reverse();
            return units;
        }

        /// <summary>Hydraulic description of one component placed between two MDs.</summary>
        /// <param name="component">The component.</param>
        /// <param name="parts">Its parts with a positive length.</param>
        /// <param name="count">Repetitions of its section, at least one.</param>
        /// <param name="top">MD of its top in the hole [m].</param>
        /// <param name="bottom">MD of its bottom in the hole [m].</param>
        private static StringComponentSection Describe(DrillStringComponent component, DrillStringComponentPart[] parts, int count, double top, double bottom)
        {
            // The body is the longest part (the tube of a pipe joint); the other parts are its joints
            DrillStringComponentPart body = parts.OrderByDescending(part => part.TotalLength).First();
            DrillStringComponentPart[] joints = parts.Where(part => !ReferenceEquals(part, body)).ToArray();
            double bodyInner = body.InnerDiameter;
            double bodyOuter = body.OuterDiameter;
            // The component has joints only when another part differs from the body in either diameter by more
            // than the tolerance; otherwise it is a plain tube
            bool hasJoints = joints.Any(part =>
                Math.Abs(part.InnerDiameter - bodyInner) > DiameterTolerance || Math.Abs(part.OuterDiameter - bodyOuter) > DiameterTolerance);
            // The joint restriction: the smallest bore (a part without a bore counts as the body's) and the
            // largest outer diameter, never wider than the body bore nor slimmer than the body
            double jointInner = hasJoints ? Math.Min(bodyInner, joints.Min(part => part.InnerDiameter > 0.0 ? part.InnerDiameter : bodyInner)) : bodyInner;
            double jointOuter = hasJoints ? Math.Max(bodyOuter, joints.Max(part => part.OuterDiameter)) : bodyOuter;
            // Length of one repetition, which holds one joint restriction [m]
            double repetitionLength = parts.Sum(part => part.TotalLength);

            // Pressure-loss constants of one repetition: the parts are in series, so their positive constants add
            // up; the first positive threshold flow rate applies
            double low = 0.0, high = 0.0;
            double? threshold = null;
            foreach (DrillStringComponentPart part in parts)
            {
                low += part.PressureLossConstantLowFlowRate is double l && l > 0.0 ? l : 0.0;
                high += part.PressureLossConstantHighFlowRate is double h && h > 0.0 ? h : 0.0;
                if (part.FlowrateThresholdValue is double q && q > 0.0)
                    threshold ??= q;
            }
            // Total flow area of the nozzles (bits): the first part that gives a positive one
            double? area = parts.Select(part => part.TotalFlowAreaCondition1).FirstOrDefault(value => value is double a && a > 0.0);

            return new StringComponentSection
            {
                // The component's name, or its type when it has none
                Name = string.IsNullOrWhiteSpace(component.Name) ? component.Type.ToString() : component.Name,
                Type = component.Type,
                TopDepth = top,
                BottomDepth = bottom,
                InnerDiameter = bodyInner,
                OuterDiameter = bodyOuter,
                JointInnerDiameter = jointInner,
                JointOuterDiameter = jointOuter,
                // One joint restriction per repetition length
                JointsPerLength = hasJoints && repetitionLength > 0.0 ? 1.0 / repetitionLength : 0.0,
                // Constants of the whole component: the repetitions are in series too, so the constants scale with
                // their number; null when no part gives one
                LowFlowRateConstant = low > 0.0 ? count * low : null,
                HighFlowRateConstant = high > 0.0 ? count * high : null,
                ThresholdFlowRate = threshold,
                TotalFlowArea = area,
                // Closed outer cross-section averaged over the parts of one repetition, joints included
                ClosedArea = repetitionLength > 0.0 ? parts.Sum(part => 0.25 * Math.PI * part.OuterDiameter * part.OuterDiameter * part.TotalLength) / repetitionLength : 0.25 * Math.PI * bodyOuter * bodyOuter
            };
        }
    }
}
