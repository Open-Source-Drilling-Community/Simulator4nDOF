using NORCE.Drilling.Simulator4nDOF.ModelShared;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>
    /// Frozen geothermal temperature: the fluid has the formation temperature at its true vertical depth, at
    /// all times (stage 2 of the integration plan; the assumption of <c>SimulatorFlow</c>). T(z) is piecewise
    /// linear through the geothermal points and continues with a gradient above the first and below the last
    /// point. ∂T/∂s = (dT/dz)·(dz/ds) and ∂T/∂t = 0.
    /// </summary>
    /// <remarks>
    /// The temperature is a field over z, held in arrays, so stage 12 can replace it by a transient model
    /// without touching the solver. Along a conduit that crosses the gradient, the fluid heats or cools as it
    /// flows, which is the DT/Dt = u·∂T/∂s of the thermal term s₁* (derivation note D1).
    /// </remarks>
    public sealed class FrozenGeothermalTemperature : IThermalModel
    {
        /// <summary>Gradient used when the data give none [K/m].</summary>
        public const double DefaultGradient = 0.03;

        /// <summary>
        /// Geothermal data whose lowest temperature lies below this value are read as degrees Celsius: no
        /// formation is colder than 150 K, and no data set starting at the surface is above 150 °C. The unit
        /// of the GeothermalProperties service is open question 1 of the plan.
        /// </summary>
        public const double CelsiusDetectionThreshold = 150.0;

        // The points as parallel arrays sorted by depth (z [m], T [K]), and the extrapolation gradients [K/m]
        private readonly double[] depth;
        private readonly double[] temperature;
        private readonly double gradientAbove;
        private readonly double gradientBelow;

        /// <summary>Piecewise-linear field through geothermal points.</summary>
        /// <param name="points">(z [m], T [K]) pairs, at least one; sorted by z on construction.</param>
        /// <param name="gradientAbove">dT/dz above the first point [K/m]; the slope of the first segment, or <see cref="DefaultGradient"/>, when null.</param>
        /// <param name="gradientBelow">dT/dz below the last point [K/m]; the slope of the last segment, or <see cref="DefaultGradient"/>, when null.</param>
        public FrozenGeothermalTemperature(IEnumerable<(double VerticalDepth, double Temperature)> points, double? gradientAbove = null, double? gradientBelow = null)
        {
            ArgumentNullException.ThrowIfNull(points);
            // Sort the points by depth; at least one is needed
            var sorted = points.OrderBy(point => point.VerticalDepth).ToArray();
            if (sorted.Length == 0)
                throw new ArgumentException("At least one geothermal point is needed.", nameof(points));
            // Finite depths, and positive, finite temperatures (kelvin, so above zero)
            if (sorted.Any(point => !double.IsFinite(point.VerticalDepth) || !(point.Temperature > 0.0) || double.IsInfinity(point.Temperature)))
                throw new ArgumentException("Geothermal points need finite depths and positive temperatures in kelvin.", nameof(points));
            // Distinct depths, so that every segment has a finite slope
            for (int i = 1; i < sorted.Length; i++)
            {
                if (sorted[i].VerticalDepth == sorted[i - 1].VerticalDepth)
                    throw new ArgumentException($"Two geothermal points share the depth {sorted[i].VerticalDepth} m.", nameof(points));
            }
            depth = sorted.Select(point => point.VerticalDepth).ToArray();
            temperature = sorted.Select(point => point.Temperature).ToArray();
            // Default extrapolation: continue the first and last segments, or the default gradient for a single
            // point; gradients given explicitly take precedence
            double firstSlope = depth.Length > 1 ? (temperature[1] - temperature[0]) / (depth[1] - depth[0]) : DefaultGradient;
            double lastSlope = depth.Length > 1 ? (temperature[^1] - temperature[^2]) / (depth[^1] - depth[^2]) : DefaultGradient;
            this.gradientAbove = gradientAbove ?? firstSlope;
            this.gradientBelow = gradientBelow ?? lastSlope;
            if (!double.IsFinite(this.gradientAbove) || !double.IsFinite(this.gradientBelow))
                throw new ArgumentException("The geothermal gradients must be finite.");
        }

        /// <summary>Linear field T = T₀ + γ·z.</summary>
        /// <param name="surfaceTemperature">T₀ at z = 0 [K].</param>
        /// <param name="gradient">γ [K/m].</param>
        public static FrozenGeothermalTemperature Linear(double surfaceTemperature, double gradient = DefaultGradient) =>
            // A single point at the surface, extrapolated with γ both ways
            new(new[] { (0.0, surfaceTemperature) }, gradient, gradient);

        /// <summary>
        /// Field of a <see cref="GeothermalProperties"/> record: its points with a depth and a temperature,
        /// the gradients given at the first and last points for the extrapolation, and Celsius data converted
        /// to kelvin (see <see cref="CelsiusDetectionThreshold"/>). Without usable points, the linear field
        /// starting at <paramref name="fallbackSurfaceTemperature"/> with <see cref="DefaultGradient"/>, as in
        /// <c>SimulatorFlow</c>.
        /// </summary>
        /// <param name="properties">Geothermal data; null when not available.</param>
        /// <param name="fallbackSurfaceTemperature">Surface temperature without data [K].</param>
        public static FrozenGeothermalTemperature FromGeothermalProperties(GeothermalProperties? properties, double fallbackSurfaceTemperature)
        {
            // Usable points: depth and temperature both given and finite, the first one at each depth, sorted
            // by depth
            GeothermalData[] data = properties?.GeothermalDataList?
                .Where(point => point?.VerticalDepth != null && point.Temperature != null && double.IsFinite(point.VerticalDepth.Value) && double.IsFinite(point.Temperature.Value))
                .GroupBy(point => point!.VerticalDepth!.Value)
                .Select(group => group.First()!)
                .OrderBy(point => point.VerticalDepth!.Value)
                .ToArray() ?? Array.Empty<GeothermalData>();
            // No usable point: linear field from the fallback surface temperature with the default gradient
            if (data.Length == 0)
                return Linear(fallbackSurfaceTemperature);

            // Unit detection: a lowest temperature under 150 means Celsius data, shifted by 273.15 to kelvin
            double offset = data.Min(point => point.Temperature!.Value) < CelsiusDetectionThreshold ? 273.15 : 0.0;
            var points = data.Select(point => (point.VerticalDepth!.Value, point.Temperature!.Value + offset)).ToArray();
            // Extrapolation gradients: those given at the first and last points; otherwise null (the slope of the
            // end segment), or the default gradient for a single point. A gradient is the same in K/m and °C/m.
            double? above = data[0].TemperatureGradient is double first && double.IsFinite(first) ? first : (data.Length > 1 ? null : DefaultGradient);
            double? below = data[^1].TemperatureGradient is double last && double.IsFinite(last) ? last : (data.Length > 1 ? null : DefaultGradient);
            return new FrozenGeothermalTemperature(points, above, below);
        }

        /// <summary>Temperature at a true vertical depth [K].</summary>
        public double TemperatureAt(double verticalDepth) => Evaluate(verticalDepth).Temperature;

        /// <inheritdoc/>
        public ThermalState Evaluate(in ThermalContext context)
        {
            // T and dT/dz at the true vertical depth of the point
            (double t, double gradient) = Evaluate(context.VerticalDepth);
            // Frozen field: ∂T/∂t = 0; along the conduit, ∂T/∂s = (dT/dz)·(dz/ds)
            return new ThermalState(t, 0.0, gradient * context.VerticalDepthGradient);
        }

        /// <summary>Temperature [K] and dT/dz [K/m] at a true vertical depth z [m].</summary>
        private (double Temperature, double Gradient) Evaluate(double z)
        {
            // Above the first point: linear extrapolation with the upper gradient
            if (z <= depth[0])
                return (temperature[0] + gradientAbove * (z - depth[0]), gradientAbove);
            // Below the last point: linear extrapolation with the lower gradient
            if (z >= depth[^1])
                return (temperature[^1] + gradientBelow * (z - depth[^1]), gradientBelow);
            // Inside the data: binary search, which returns the index of a point equal to z, or the bitwise
            // complement of the index of the first deeper point
            int upper = Array.BinarySearch(depth, z);
            if (upper >= 0)
            {
                // On a point: the slope of the segment below it
                int segment = Math.Min(upper, depth.Length - 2);
                return (temperature[upper], (temperature[segment + 1] - temperature[segment]) / (depth[segment + 1] - depth[segment]));
            }
            // Between two points: linear interpolation on the segment [lower, upper]
            upper = ~upper;
            int lower = upper - 1;
            double slope = (temperature[upper] - temperature[lower]) / (depth[upper] - depth[lower]);
            return (temperature[lower] + slope * (z - depth[lower]), slope);
        }
    }
}
