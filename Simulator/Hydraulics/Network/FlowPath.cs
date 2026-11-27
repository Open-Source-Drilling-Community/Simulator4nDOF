namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>End of a flow path.</summary>
    public enum FlowPathEnd
    {
        /// <summary>s = 0.</summary>
        Inlet,
        /// <summary>s = L.</summary>
        Outlet
    }

    /// <summary>
    /// Geometry of a flow path as the steady-state march sees it: the abscissa s runs from the inlet
    /// (s = 0) to the outlet (s = L), and z(s) is the true vertical depth, positive downwards.
    /// </summary>
    public sealed class FlowPath
    {
        // z(s), the TVD at an abscissa [m]
        private readonly Func<double, double> verticalDepthAt;

        /// <param name="length">L [m].</param>
        /// <param name="verticalDepthAt">z(s) [m] for s in [0, L].</param>
        public FlowPath(double length, Func<double, double> verticalDepthAt)
        {
            // L must be finite and non-negative (a zero-length path is allowed); the negated test also rejects NaN
            if (!(length >= 0.0) || double.IsInfinity(length))
                throw new ArgumentOutOfRangeException(nameof(length), "The length must be non-negative and finite.");
            Length = length;
            this.verticalDepthAt = verticalDepthAt ?? throw new ArgumentNullException(nameof(verticalDepthAt));
        }

        /// <summary>L [m].</summary>
        public double Length { get; }

        /// <summary>z(s) [m].</summary>
        public double VerticalDepthAt(double abscissa) => verticalDepthAt(abscissa);

        /// <summary>
        /// Straight path with a constant dz/ds: z(s) = <paramref name="inletVerticalDepth"/> + s·<paramref name="verticalDepthGradient"/>.
        /// </summary>
        /// <param name="length">L [m].</param>
        /// <param name="inletVerticalDepth">z at s = 0 [m].</param>
        /// <param name="verticalDepthGradient">dz/ds in [−1, 1]: +1 vertical downwards, 0 horizontal, −1 vertical upwards.</param>
        public static FlowPath Straight(double length, double inletVerticalDepth, double verticalDepthGradient)
        {
            // dz/ds is the cosine of the inclination: the TVD cannot change faster than the length along the path
            if (!(Math.Abs(verticalDepthGradient) <= 1.0))
                throw new ArgumentOutOfRangeException(nameof(verticalDepthGradient), "dz/ds must lie in [−1, 1].");
            if (!double.IsFinite(inletVerticalDepth))
                throw new ArgumentOutOfRangeException(nameof(inletVerticalDepth), "The inlet vertical depth must be finite.");
            // z is linear in s
            return new FlowPath(length, s => inletVerticalDepth + s * verticalDepthGradient);
        }

        /// <summary>
        /// Path along the well with s increasing downwards, s = MD − <paramref name="topMeasuredDepth"/>:
        /// the string interior, or the open hole below the bit.
        /// </summary>
        /// <param name="verticalDepthAtMeasuredDepth">TVD [m] at an MD [m], for example <c>SimulatorTrajectory.VerticalDepthAt</c>.</param>
        public static FlowPath Downward(Func<double, double> verticalDepthAtMeasuredDepth, double topMeasuredDepth, double bottomMeasuredDepth)
        {
            ArgumentNullException.ThrowIfNull(verticalDepthAtMeasuredDepth);
            // L = bottom MD − top MD, and z(s) is the TVD of the trajectory at MD = top + s
            return new FlowPath(bottomMeasuredDepth - topMeasuredDepth, s => verticalDepthAtMeasuredDepth(topMeasuredDepth + s));
        }

        /// <summary>
        /// Path along the well with s increasing upwards, s = <paramref name="bottomMeasuredDepth"/> − MD:
        /// the annulus from the bit to the wellhead.
        /// </summary>
        /// <param name="verticalDepthAtMeasuredDepth">TVD [m] at an MD [m], for example <c>SimulatorTrajectory.VerticalDepthAt</c>.</param>
        public static FlowPath Upward(Func<double, double> verticalDepthAtMeasuredDepth, double bottomMeasuredDepth, double topMeasuredDepth)
        {
            ArgumentNullException.ThrowIfNull(verticalDepthAtMeasuredDepth);
            // L = bottom MD − top MD, and z(s) is the TVD of the trajectory at MD = bottom − s, so s runs up the well
            return new FlowPath(bottomMeasuredDepth - topMeasuredDepth, s => verticalDepthAtMeasuredDepth(bottomMeasuredDepth - s));
        }
    }

    /// <summary>Steady profile along a flow path, at the abscissae requested from the march.</summary>
    public sealed class FlowPathProfile
    {
        /// <param name="count">Number of output points.</param>
        internal FlowPathProfile(int count)
        {
            // One entry per requested abscissa in every array; the march fills them
            Abscissa = new double[count];
            VerticalDepth = new double[count];
            Pressure = new double[count];
            Density = new double[count];
            Temperature = new double[count];
            Velocity = new double[count];
        }

        /// <summary>s [m].</summary>
        public double[] Abscissa { get; }

        /// <summary>z [m].</summary>
        public double[] VerticalDepth { get; }

        /// <summary>Absolute pressure [Pa].</summary>
        public double[] Pressure { get; }

        /// <summary>Density ρ(p, T) [kg/m³].</summary>
        public double[] Density { get; }

        /// <summary>Temperature [K].</summary>
        public double[] Temperature { get; }

        /// <summary>Velocity ṁ/(ρA), positive towards increasing s; zero at rest [m/s].</summary>
        public double[] Velocity { get; }
    }
}
