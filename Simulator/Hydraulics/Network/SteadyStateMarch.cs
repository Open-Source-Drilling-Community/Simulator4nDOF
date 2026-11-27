using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Steady profiles along a flow path, marched from a known pressure at one end. Used for the initial
    /// state of the transient model and as a test reference.
    /// </summary>
    /// <remarks>
    /// The zero-flow case is the hydrostatic reference: dp/ds = ρ(p, T)·g·dz/ds, with z the TVD. Unlike the
    /// static integration of <c>SimulatorFlow</c>, the pressure follows TVD rather than MD, each step spans
    /// exactly the interval between two output points, and every requested point is filled, both ends
    /// included. The flowing case adds the wall friction at a constant mass rate,
    /// dp/ds = ρ(p, T)·g·dz/ds − F_w(ṁ/(ρA)), through the same sub-models as the transient model, so it is a
    /// consistency check of the transient scheme, not an independent validation (section 7 of the plan).
    /// <para>
    /// Each interval between output points is split into sub-steps no longer than the maximum step
    /// length. Within a sub-step z is taken as linear in s, and the classical fourth-order Runge–Kutta
    /// scheme integrates the equation. When T depends on z only, the hydrostatic pressure depends on z only,
    /// so the result is fourth-order accurate whatever the kinks of the trajectory.
    /// </para>
    /// </remarks>
    public sealed class SteadyStateMarch
    {
        /// <summary>Default maximum sub-step length [m].</summary>
        public const double DefaultMaximumStepLength = 10.0;

        private readonly ILiquidPvtModel pvt;
        private readonly IThermalModel thermal;
        private readonly HydraulicSubModels? subModels;
        private readonly double maximumStepLength;

        /// <param name="pvt">Liquid PVT law.</param>
        /// <param name="thermal">Temperature field.</param>
        /// <param name="maximumStepLength">Maximum sub-step length [m].</param>
        public SteadyStateMarch(ILiquidPvtModel pvt, IThermalModel thermal, double maximumStepLength = DefaultMaximumStepLength)
        {
            this.pvt = pvt ?? throw new ArgumentNullException(nameof(pvt));
            this.thermal = thermal ?? throw new ArgumentNullException(nameof(thermal));
            if (!(maximumStepLength > 0.0) || double.IsInfinity(maximumStepLength))
                throw new ArgumentOutOfRangeException(nameof(maximumStepLength), "The maximum step length must be positive and finite.");
            this.maximumStepLength = maximumStepLength;
        }

        /// <param name="subModels">Closure laws; the flowing case needs the rheology and the wall friction.</param>
        /// <param name="maximumStepLength">Maximum sub-step length [m].</param>
        public SteadyStateMarch(HydraulicSubModels subModels, double maximumStepLength = DefaultMaximumStepLength)
            : this(subModels?.LiquidPvt!, subModels?.Thermal!, maximumStepLength)
        {
            this.subModels = subModels;
        }

        /// <summary>
        /// Hydrostatic profile of a fluid at rest: dp/ds = ρ(p, T)·g·dz/ds, from a pressure prescribed at one
        /// end of the path.
        /// </summary>
        /// <param name="path">Flow path.</param>
        /// <param name="abscissae">Output abscissae s [m], non-decreasing, within [0, L].</param>
        /// <param name="boundaryPressure">Absolute pressure at <paramref name="boundaryEnd"/> [Pa].</param>
        /// <param name="boundaryEnd">End at which the pressure is known.</param>
        /// <param name="time">Time passed to the thermal model [s].</param>
        public FlowPathProfile AtRest(FlowPath path, IReadOnlyList<double> abscissae, double boundaryPressure, FlowPathEnd boundaryEnd = FlowPathEnd.Inlet, double time = 0.0) =>
            March(path, null, abscissae, 0.0, boundaryPressure, boundaryEnd, time);

        /// <summary>
        /// Steady profile at a constant mass rate through a conduit: dp/ds = ρ(p, T)·g·dz/ds − F_w(ṁ/(ρA)),
        /// from a pressure prescribed at one end. Needs the constructor with <see cref="HydraulicSubModels"/>.
        /// </summary>
        /// <param name="geometry">Cross-section and path of the conduit.</param>
        /// <param name="abscissae">Output abscissae s [m], non-decreasing, within [0, L].</param>
        /// <param name="massRate">ṁ, positive towards increasing s [kg/s].</param>
        /// <param name="boundaryPressure">Absolute pressure at <paramref name="boundaryEnd"/> [Pa].</param>
        /// <param name="boundaryEnd">End at which the pressure is known.</param>
        /// <param name="time">Time passed to the thermal model [s].</param>
        public FlowPathProfile Flowing(ConduitGeometry geometry, IReadOnlyList<double> abscissae, double massRate, double boundaryPressure, FlowPathEnd boundaryEnd = FlowPathEnd.Outlet, double time = 0.0)
        {
            ArgumentNullException.ThrowIfNull(geometry);
            if (subModels == null)
                throw new InvalidOperationException("The flowing march needs the rheology and the wall friction: build it with HydraulicSubModels.");
            if (!double.IsFinite(massRate))
                throw new ArgumentOutOfRangeException(nameof(massRate), "The mass rate must be finite.");
            return March(geometry.Path, geometry, abscissae, massRate, boundaryPressure, boundaryEnd, time);
        }

        /// <summary>
        /// Upstream pressure p₁ of a lumped element that carries <paramref name="massRate"/> from node 1 to node 2,
        /// given the downstream pressure p₂: the solution of ṁ(p₁ + ρ·g·Δz, p₂) = ṁ, with Δz = z₂ − z₁ and the
        /// density of the fluid in the element. Used to march across bit nozzles and tools.
        /// </summary>
        /// <param name="element">The lumped element.</param>
        /// <param name="massRate">ṁ from node 1 to node 2 [kg/s].</param>
        /// <param name="downstreamPressure">p₂, absolute [Pa].</param>
        /// <param name="verticalDepthChange">Δz = z₂ − z₁ [m].</param>
        /// <param name="temperature">Temperature of the fluid in the element [K].</param>
        public double UpstreamPressureOfElement(ILumpedHydraulicElement element, double massRate, double downstreamPressure, double verticalDepthChange, double temperature)
        {
            ArgumentNullException.ThrowIfNull(element);
            double p1 = downstreamPressure;
            double density = pvt.Density(downstreamPressure, temperature);
            for (int iteration = 0; iteration < 4; iteration++)
            {
                double head = density * Constants.GravitationalAcceleration * verticalDepthChange;
                double effective = LumpedElementSolver.UpstreamPressure(element, massRate, downstreamPressure, density, temperature);
                p1 = effective - head;
                density = 0.5 * (pvt.Density(p1, temperature) + pvt.Density(downstreamPressure, temperature));
            }
            return p1;
        }

        private FlowPathProfile March(FlowPath path, ConduitGeometry? geometry, IReadOnlyList<double> abscissae, double massRate, double boundaryPressure, FlowPathEnd boundaryEnd, double time)
        {
            ArgumentNullException.ThrowIfNull(path);
            ArgumentNullException.ThrowIfNull(abscissae);
            if (!(boundaryPressure > 0.0) || double.IsInfinity(boundaryPressure))
                throw new ArgumentOutOfRangeException(nameof(boundaryPressure), "The boundary pressure must be a positive absolute pressure.");
            ValidateAbscissae(path, abscissae);

            int count = abscissae.Count;
            var profile = new FlowPathProfile(count);
            double s = boundaryEnd == FlowPathEnd.Inlet ? 0.0 : path.Length;
            double z = path.VerticalDepthAt(s);
            double p = boundaryPressure;
            double gradient = 0.0;
            for (int k = 0; k < count; k++)
            {
                int i = boundaryEnd == FlowPathEnd.Inlet ? k : count - 1 - k;
                double target = abscissae[i];
                (p, z, gradient) = Integrate(path, geometry, massRate, s, z, p, target, gradient, time);
                s = target;

                double temperature = thermal.Evaluate(new ThermalContext { VerticalDepth = z, VerticalDepthGradient = gradient, Time = time }).Temperature;
                double density = pvt.Density(p, temperature);
                profile.Abscissa[i] = s;
                profile.VerticalDepth[i] = z;
                profile.Pressure[i] = p;
                profile.Temperature[i] = temperature;
                profile.Density[i] = density;
                profile.Velocity[i] = geometry == null ? 0.0 : massRate / (density * geometry.Area);
            }
            return profile;
        }

        /// <summary>Marches from (s_from, z_from, p) to s_to; returns p, z and dz/ds of the last sub-step there.</summary>
        private (double Pressure, double VerticalDepth, double Gradient) Integrate(
            FlowPath path, ConduitGeometry? geometry, double massRate, double sFrom, double zFrom, double p, double sTo, double gradient, double time)
        {
            double length = sTo - sFrom;
            if (length == 0.0)
                return (p, zFrom, gradient);

            int steps = Math.Max(1, (int)Math.Ceiling(Math.Abs(length) / maximumStepLength));
            double step = length / steps;
            double g = Constants.GravitationalAcceleration;
            double sa = sFrom;
            double za = zFrom;
            for (int k = 1; k <= steps; k++)
            {
                double sb = k == steps ? sTo : sFrom + k * step;
                double zb = path.VerticalDepthAt(sb);
                double dz = zb - za;
                gradient = dz / (sb - sa);

                double ta = TemperatureAt(za, gradient, time);
                double tm = TemperatureAt(0.5 * (za + zb), gradient, time);
                double tb = TemperatureAt(zb, gradient, time);

                double gdz = g * dz;
                if (geometry == null)
                {
                    // At rest: classical RK4 in the fraction of the sub-step, with dp = ρ g dz.
                    double rho1 = pvt.Density(p, ta);
                    double rho2 = pvt.Density(p + 0.5 * gdz * rho1, tm);
                    double rho3 = pvt.Density(p + 0.5 * gdz * rho2, tm);
                    double rho4 = pvt.Density(p + gdz * rho3, tb);
                    p += gdz * (rho1 + 2.0 * rho2 + 2.0 * rho3 + rho4) / 6.0;
                }
                else
                {
                    // Classical RK4 of dp/ds = ρ·g·dz/ds − F_w(ṁ/(ρA)) over the signed step h.
                    double h = sb - sa;
                    double k1 = h * FlowingGradient(geometry, massRate, p, ta, gdz / h);
                    double k2 = h * FlowingGradient(geometry, massRate, p + 0.5 * k1, tm, gdz / h);
                    double k3 = h * FlowingGradient(geometry, massRate, p + 0.5 * k2, tm, gdz / h);
                    double k4 = h * FlowingGradient(geometry, massRate, p + k3, tb, gdz / h);
                    p += (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
                }

                sa = sb;
                za = zb;
            }
            return (p, za, gradient);
        }

        private double FlowingGradient(ConduitGeometry geometry, double massRate, double p, double t, double gravityPerLength)
        {
            double rho = pvt.Density(p, t);
            double velocity = massRate / (rho * geometry.Area);
            double friction = ConduitFriction.Force(subModels!.FrictionFor(geometry.CrossSection), geometry, velocity, rho, subModels.Rheology.At(p, t));
            return rho * gravityPerLength - friction;
        }

        private double TemperatureAt(double verticalDepth, double gradient, double time) =>
            thermal.Evaluate(new ThermalContext { VerticalDepth = verticalDepth, VerticalDepthGradient = gradient, Time = time }).Temperature;

        private static void ValidateAbscissae(FlowPath path, IReadOnlyList<double> abscissae)
        {
            double tolerance = 1e-9 * Math.Max(1.0, path.Length);
            for (int i = 0; i < abscissae.Count; i++)
            {
                double s = abscissae[i];
                if (!double.IsFinite(s) || s < -tolerance || s > path.Length + tolerance)
                    throw new ArgumentOutOfRangeException(nameof(abscissae), $"Abscissa {s} m lies outside the path [0, {path.Length}] m.");
                if (i > 0 && s < abscissae[i - 1])
                    throw new ArgumentException("The abscissae must be in non-decreasing order.", nameof(abscissae));
            }
        }
    }
}
