namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry
{
    /// <summary>One annular section of constant cross-section, between two measured depths.</summary>
    /// <param name="TopDepth">MD of the top [m].</param>
    /// <param name="BottomDepth">MD of the bottom [m].</param>
    /// <param name="HoleDiameter">Inner diameter of the casing or hole [m].</param>
    /// <param name="StringOuterDiameter">Outer diameter of the string body; zero above the string, where the section is a pipe [m].</param>
    /// <param name="DistributedLossCoefficient">Minor losses of the tool joints per metre, K_d [1/m].</param>
    /// <param name="Name">Name of the string component, or "Casing" or "Open hole".</param>
    public sealed record AnnularSection(double TopDepth, double BottomDepth, double HoleDiameter, double StringOuterDiameter, double DistributedLossCoefficient, string Name)
    {
        /// <summary>Length [m].</summary>
        public double Length => BottomDepth - TopDepth;

        /// <summary>Flow area [m²].</summary>
        public double Area => 0.25 * Math.PI * (HoleDiameter * HoleDiameter - StringOuterDiameter * StringOuterDiameter);
    }

    /// <summary>
    /// Annulus geometry for the static string of stages 3 to 5 (section "Stage 3" of the integration plan):
    /// the outer diameter from the hole and casing table, the inner diameter from the string body at its
    /// initial position. The annulus is cut into sections wherever either diameter changes; tool joints add a
    /// distributed minor loss.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The plan keeps string-OD changes inside the grid intervals as sub-interval segments, which prepares the
    /// moving string of stage 6. With the string fixed, cutting the annulus into conduits and lumped elements
    /// at every diameter change is exact for the steady friction as well, and reuses the stage 2 machinery.
    /// The segments are left to stage 6.
    /// </para>
    /// <para>
    /// A string component that almost fills the hole (a stabiliser, a near-gauge tool) would leave a
    /// vanishing concentric gap, while the fluid actually passes through its junk slots. The gap is therefore
    /// kept at <see cref="MinimumAnnularGap"/> at least.
    /// </para>
    /// </remarks>
    public static class AnnulusHydraulicGeometry
    {
        /// <summary>Smallest radial gap of a concentric annular section [m] (half an inch).</summary>
        public const double MinimumAnnularGap = 0.0127;

        private const double DiameterTolerance = 1e-4;
        private const double LossTolerance = 1e-9;

        /// <summary>
        /// Annular sections from the bit up to <paramref name="outletDepth"/>, ordered from the bottom.
        /// </summary>
        /// <param name="drillString">Hydraulic geometry of the string.</param>
        /// <param name="holeDiameterAt">Casing or hole inner diameter at an MD [m], for example <c>SimulatorWellbore.HoleDiameterAt</c>.</param>
        /// <param name="holeSectionBottomDepths">MDs at which the hole diameter changes [m].</param>
        /// <param name="outletDepth">MD of the annulus outlet, the wellhead [m].</param>
        public static IReadOnlyList<AnnularSection> Build(DrillStringHydraulicGeometry drillString, Func<double, double> holeDiameterAt, IEnumerable<double> holeSectionBottomDepths, double outletDepth)
        {
            ArgumentNullException.ThrowIfNull(drillString);
            ArgumentNullException.ThrowIfNull(holeDiameterAt);
            double bottom = drillString.BitDepth;
            if (!(outletDepth < bottom))
                throw new ArgumentOutOfRangeException(nameof(outletDepth), "The annulus outlet must lie above the bit.");

            var cuts = new SortedSet<double> { outletDepth, bottom };
            foreach (StringComponentSection component in drillString.Components)
            {
                cuts.Add(Math.Clamp(component.TopDepth, outletDepth, bottom));
                cuts.Add(Math.Clamp(component.BottomDepth, outletDepth, bottom));
            }
            foreach (double depth in holeSectionBottomDepths ?? Enumerable.Empty<double>())
            {
                if (depth > outletDepth && depth < bottom)
                    cuts.Add(depth);
            }

            var pieces = new List<AnnularSection>();
            double[] points = cuts.ToArray();
            for (int k = points.Length - 1; k > 0; k--)
            {
                double top = points[k - 1], low = points[k];
                if (!(low - top > 1e-9))
                    continue;
                double middle = 0.5 * (top + low);
                double hole = holeDiameterAt(middle);
                if (!(hole > 0.0) || double.IsInfinity(hole))
                    throw new ArgumentException($"The hole diameter at MD {middle:F1} m is {hole} m.");
                StringComponentSection? component = drillString.ComponentAt(middle);
                if (component == null)
                {
                    pieces.Add(new AnnularSection(top, low, hole, 0.0, 0.0, "No string"));
                    continue;
                }
                double outer = Math.Min(component.OuterDiameter, hole - 2.0 * MinimumAnnularGap);
                if (!(outer > 0.0))
                    throw new ArgumentException($"The hole diameter {hole} m at MD {middle:F1} m leaves no annulus around component '{component.Name}'.");
                double joint = Math.Min(Math.Max(component.JointOuterDiameter, outer), hole - 2.0 * MinimumAnnularGap);
                double areaRatio = (hole * hole - joint * joint) / (hole * hole - outer * outer);
                double loss = component.JointsPerLength * DrillStringHydraulicGeometry.RestrictionLossCoefficient(areaRatio);
                pieces.Add(new AnnularSection(top, low, hole, outer, loss, component.Name));
            }

            // Merge neighbours with the same cross-section, from the bottom up
            var sections = new List<AnnularSection>();
            foreach (AnnularSection piece in pieces)
            {
                if (sections.Count > 0)
                {
                    AnnularSection below = sections[^1];
                    if (Math.Abs(below.HoleDiameter - piece.HoleDiameter) <= DiameterTolerance &&
                        Math.Abs(below.StringOuterDiameter - piece.StringOuterDiameter) <= DiameterTolerance &&
                        Math.Abs(below.DistributedLossCoefficient - piece.DistributedLossCoefficient) <= LossTolerance * Math.Max(1.0, below.DistributedLossCoefficient))
                    {
                        sections[^1] = below with { TopDepth = piece.TopDepth, Name = below.Name == piece.Name ? below.Name : $"{below.Name}, {piece.Name}" };
                        continue;
                    }
                }
                sections.Add(piece);
            }
            return sections;
        }

        /// <summary>
        /// Volume-equivalent diameter of the open hole between two MDs, √(4V/(πL)), from the hole diameters
        /// sampled every metre at least [m].
        /// </summary>
        public static double EquivalentHoleDiameter(Func<double, double> holeDiameterAt, double topDepth, double bottomDepth)
        {
            ArgumentNullException.ThrowIfNull(holeDiameterAt);
            double length = bottomDepth - topDepth;
            if (!(length > 0.0))
                return holeDiameterAt(topDepth);
            int samples = Math.Max(2, (int)Math.Ceiling(length));
            double sum = 0.0;
            for (int k = 0; k < samples; k++)
            {
                double diameter = holeDiameterAt(topDepth + (k + 0.5) * length / samples);
                sum += diameter * diameter;
            }
            return Math.Sqrt(sum / samples);
        }
    }
}
