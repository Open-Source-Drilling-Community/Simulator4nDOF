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

        // Closure laws: the PVT law and the temperature field always, the full set (rheology and wall
        // friction) only for the flowing march
        private readonly ILiquidPvtModel pvt;
        private readonly IThermalModel thermal;
        private readonly HydraulicSubModels? subModels;
        private readonly double maximumStepLength;

        /// <summary>A march for fluids at rest only (<see cref="AtRest"/>).</summary>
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

        /// <summary>A march for fluids at rest and flowing (<see cref="AtRest"/> and <see cref="Flowing"/>).</summary>
        /// <param name="subModels">Closure laws; the flowing case needs the rheology and the wall friction.</param>
        /// <param name="maximumStepLength">Maximum sub-step length [m].</param>
        public SteadyStateMarch(HydraulicSubModels subModels, double maximumStepLength = DefaultMaximumStepLength)
            : this(subModels?.LiquidPvt!, subModels?.Thermal!, maximumStepLength)
        {
            // The PVT law and the temperature field come from the container (a null container fails in the other
            // constructor); keep the container for the rheology and the wall friction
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
            // The friction term needs the rheology and the wall-friction laws, which only the container provides
            if (subModels == null)
                throw new InvalidOperationException("The flowing march needs the rheology and the wall friction: build it with HydraulicSubModels.");
            if (!double.IsFinite(massRate))
                throw new ArgumentOutOfRangeException(nameof(massRate), "The mass rate must be finite.");
            // Same march as at rest, along the conduit's path, with the cross-section for the friction term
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
            // First estimate of the element's density: that at the downstream pressure
            double p1 = downstreamPressure;
            double density = pvt.Density(downstreamPressure, temperature);
            // Fixed point on the density, which depends only weakly on the pressure: a few passes are enough
            for (int iteration = 0; iteration < 4; iteration++)
            {
                // Hydrostatic head across the element, ρ·g·Δz [Pa]
                double head = density * Constants.GravitationalAcceleration * verticalDepthChange;
                // Invert the element law for its effective upstream pressure p₁ + ρ·g·Δz, then remove the head
                double effective = LumpedElementSolver.UpstreamPressure(element, massRate, downstreamPressure, density, temperature);
                p1 = effective - head;
                // Density of the element as the link computes it in the transient model: the mean of its two ends
                density = 0.5 * (pvt.Density(p1, temperature) + pvt.Density(downstreamPressure, temperature));
            }
            return p1;
        }

        /// <summary>Marches from the boundary end through the requested points, in the order met from that end.</summary>
        private FlowPathProfile March(FlowPath path, ConduitGeometry? geometry, IReadOnlyList<double> abscissae, double massRate, double boundaryPressure, FlowPathEnd boundaryEnd, double time)
        {
            ArgumentNullException.ThrowIfNull(path);
            ArgumentNullException.ThrowIfNull(abscissae);
            if (!(boundaryPressure > 0.0) || double.IsInfinity(boundaryPressure))
                throw new ArgumentOutOfRangeException(nameof(boundaryPressure), "The boundary pressure must be a positive absolute pressure.");
            ValidateAbscissae(path, abscissae);

            int count = abscissae.Count;
            var profile = new FlowPathProfile(count);
            // Start at the end where the pressure is known: s = 0 at the inlet, s = L at the outlet
            double s = boundaryEnd == FlowPathEnd.Inlet ? 0.0 : path.Length;
            double z = path.VerticalDepthAt(s);
            double p = boundaryPressure;
            // dz/ds of the last sub-step, passed to the thermal model; zero until a step has been taken
            double gradient = 0.0;
            for (int k = 0; k < count; k++)
            {
                // Output points in the order the march meets them: increasing s from the inlet, decreasing s
                // from the outlet
                int i = boundaryEnd == FlowPathEnd.Inlet ? k : count - 1 - k;
                double target = abscissae[i];
                // Integrate from the previous point to this one
                (p, z, gradient) = Integrate(path, geometry, massRate, s, z, p, target, gradient, time);
                s = target;

                // State at the point: temperature from the thermal field, density from the PVT law, and the
                // velocity of the constant mass rate, u = ṁ/(ρA) (zero at rest)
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
            // A point that coincides with the previous one: nothing to integrate
            double length = sTo - sFrom;
            if (length == 0.0)
                return (p, zFrom, gradient);

            // Equal sub-steps no longer than the maximum step length; the step is signed (negative when
            // marching from the outlet towards the inlet)
            int steps = Math.Max(1, (int)Math.Ceiling(Math.Abs(length) / maximumStepLength));
            double step = length / steps;
            double g = Constants.GravitationalAcceleration;
            double sa = sFrom;
            double za = zFrom;
            for (int k = 1; k <= steps; k++)
            {
                // End of the sub-step (exactly s_to on the last one, free of round-off) and its TVD; z is taken as
                // linear in s within the sub-step, with slope dz/ds
                double sb = k == steps ? sTo : sFrom + k * step;
                double zb = path.VerticalDepthAt(sb);
                double dz = zb - za;
                gradient = dz / (sb - sa);

                // Temperatures at the start, middle and end of the sub-step: the three abscissae at which RK4
                // evaluates the right-hand side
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
                    // Weighted mean of the four stage densities times g·dz: the pressure increment of the sub-step
                    p += gdz * (rho1 + 2.0 * rho2 + 2.0 * rho3 + rho4) / 6.0;
                }
                else
                {
                    // Classical RK4 of dp/ds = ρ·g·dz/ds − F_w(ṁ/(ρA)) over the signed step h.
                    double h = sb - sa;
                    // Four stage increments of p, with g·dz/ds constant over the sub-step (z linear in s)
                    double k1 = h * FlowingGradient(geometry, massRate, p, ta, gdz / h);
                    double k2 = h * FlowingGradient(geometry, massRate, p + 0.5 * k1, tm, gdz / h);
                    double k3 = h * FlowingGradient(geometry, massRate, p + 0.5 * k2, tm, gdz / h);
                    double k4 = h * FlowingGradient(geometry, massRate, p + k3, tb, gdz / h);
                    p += (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
                }

                // The end of this sub-step is the start of the next
                sa = sb;
                za = zb;
            }
            return (p, za, gradient);
        }

        /// <summary>dp/ds = ρ·g·dz/ds − F_w(ṁ/(ρA)) at a pressure and a temperature [Pa/m].</summary>
        private double FlowingGradient(ConduitGeometry geometry, double massRate, double p, double t, double gravityPerLength)
        {
            // Local density, and the velocity that carries the constant mass rate at that density
            double rho = pvt.Density(p, t);
            double velocity = massRate / (rho * geometry.Area);
            // Friction force per unit volume, with the wall-friction law of this cross-section (pipe or annulus)
            // and the rheology at the local pressure and temperature: the same law as the transient branch
            double friction = ConduitFriction.Force(subModels!.FrictionFor(geometry.CrossSection), geometry, velocity, rho, subModels.Rheology.At(p, t));
            // Gravity raises the pressure along s where the path goes down; friction lowers it along the flow
            return rho * gravityPerLength - friction;
        }

        /// <summary>Temperature of the thermal field at a TVD, for a path with slope dz/ds [K].</summary>
        private double TemperatureAt(double verticalDepth, double gradient, double time) =>
            thermal.Evaluate(new ThermalContext { VerticalDepth = verticalDepth, VerticalDepthGradient = gradient, Time = time }).Temperature;

        /// <summary>Checks that the output abscissae are finite, within the path and in non-decreasing order.</summary>
        private static void ValidateAbscissae(FlowPath path, IReadOnlyList<double> abscissae)
        {
            // Tolerance for round-off at the two ends of the path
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
