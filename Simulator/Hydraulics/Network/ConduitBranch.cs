using System.Collections.ObjectModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Numerics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>How the wall friction enters the compatibility relations.</summary>
    public enum FrictionTreatment
    {
        /// <summary>F_w evaluated at the previous level and interpolated at the foot of each characteristic.</summary>
        ExplicitAtFoot,
        /// <summary>
        /// F_w linearised around the previous velocity at the grid point, F_w(u) ≈ F_w(u⁰) + (∂F_w/∂u)(u − u⁰),
        /// and applied to the new velocity.
        /// </summary>
        SemiImplicit
    }

    /// <summary>
    /// A conduit solved with the method of characteristics (section 3.4 of the integration plan; eq. 31–55
    /// of Cayeux, OMAE2026-176602): one liquid, a constant cross-section, grid points i = 0…N with
    /// Δs = L/N. The branch owns the state (p, u) and evaluates the closure laws through
    /// <see cref="HydraulicSubModels"/>. Its ends are set by the <see cref="HydraulicNode"/>s they are
    /// attached to.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Compatibility relations.</b> With ρ_ref, c and Z = ρ_ref·c frozen at the previous level and
    /// interpolated at the feet A (C⁺) and B (C⁻):
    /// u_P + p_P/Z_A = u_A + p_A/Z_A + Δt·S⁺_A and u_P − p_P/Z_B = u_B − p_B/Z_B + Δt·S⁻_B, with
    /// S^± = (s₂ − u·s₁ ± c·s₁*)/ρ_ref. In a conduit of constant area without mass sources s₁ = 0,
    /// s₂ = −F_w + ρ·g·dz/ds, and s₁* = −(∂ρ/∂T)·DT/Dt is the thermal term of derivation note D1, zero in the
    /// isothermal stage 1 cases.
    /// </para>
    /// <para>
    /// <b>Gravity.</b> The term ρ·g·dz/ds along a characteristic whose foot lies in the interval
    /// [s_j, s_j+1] is the discrete hydrostatic gradient of that interval, H_j/Δs, where H_j is the
    /// hydrostatic pressure increment over the interval integrated by one classical Runge–Kutta step from
    /// p_j, as in <see cref="SteadyStateMarch"/>. With linear interpolation of p this keeps a fluid at rest
    /// exactly at rest (to round-off), whatever the compressibility and the variation of Z along the branch.
    /// Plain ρ_A·g·dz/ds would leave spurious velocities proportional to the curvature of the hydrostatic
    /// profile.
    /// </para>
    /// <para>
    /// <b>Storage.</b> Plain arrays, no allocation in the time step (design principle 6). The state of the
    /// previous level is overwritten when the step is committed.
    /// </para>
    /// <para>
    /// <b>Order of a time step</b>, driven by <see cref="HydraulicNetwork.Step"/>:
    /// <see cref="ComputeCharacteristics"/> builds, from the current level, the two characteristic relations
    /// that reach each grid point at the new level; <see cref="UpdateInterior"/> intersects them at the
    /// interior points; the nodes then close the two ends through <see cref="EndCharacteristic"/> and
    /// <see cref="SetEndPressure"/>; <see cref="Commit"/> makes the new level current and re-evaluates the
    /// properties and sources there.
    /// </para>
    /// </remarks>
    public sealed class ConduitBranch
    {
        // Closure laws, taken once from the sub-model container: the solver only talks to interfaces
        private readonly ILiquidPvtModel pvt;
        private readonly ISoundSpeedModel soundSpeedModel;
        private readonly IRheologyProvider rheology;
        private readonly IWallFrictionModel friction;
        private readonly IThermalModel thermal;

        // Grid: N intervals of equal length Δs over a cross-section of constant area A
        private readonly int intervalCount;
        private readonly double gridSpacing;
        private readonly double area;

        // Geometry and temperature field per grid point; midTemperature per interval
        private readonly double[] abscissa;
        private readonly double[] verticalDepth;
        private readonly double[] verticalDepthGradient;
        private readonly double[] temperature;
        private readonly double[] temperatureTimeDerivative;
        private readonly double[] temperatureAbscissaDerivative;
        private readonly double[] midTemperature;

        // State at the current level, and the new level being built. At a vapour cavity a grid point carries two
        // velocities, on its left (towards lower s) and on its right; elsewhere both equal the velocity.
        private readonly double[] pressure;
        private readonly double[] velocity;
        private readonly double[] velocityLeft;
        private readonly double[] velocityRight;
        private readonly double[] cavity;
        private readonly double[] nextPressure;
        private readonly double[] nextVelocity;
        private readonly double[] nextVelocityLeft;
        private readonly double[] nextVelocityRight;
        private readonly double[] nextCavity;

        // Properties and sources at the current level
        private readonly double[] density;
        private readonly double[] densityTemperatureDerivative;
        private readonly double[] soundSpeed;
        private readonly double[] frictionForce;
        private readonly double[] frictionForceDerivative;
        private readonly double[] thermalSource;          // c·s₁* is formed at the foot; this is s₁* [kg/(m³·s)]
        private readonly double[] hydrostaticGradient;    // per interval, H_j/Δs [Pa/m]

        // Characteristic constants in normalised form: u = C⁺ − p·Y⁺ (C⁺ family), u = C⁻ + p·Y⁻ (C⁻ family)
        private readonly double[] plusConstant;
        private readonly double[] plusAdmittance;
        private readonly double[] minusConstant;
        private readonly double[] minusAdmittance;

        /// <param name="name">Name used in messages and outputs.</param>
        /// <param name="geometry">Cross-section and path.</param>
        /// <param name="intervalCount">N ≥ 1; see <see cref="HydraulicTimeStepping.IntervalCount"/>.</param>
        /// <param name="subModels">Closure laws.</param>
        /// <param name="frictionTreatment">How friction enters the compatibility relations.</param>
        public ConduitBranch(string name, ConduitGeometry geometry, int intervalCount, HydraulicSubModels subModels, FrictionTreatment frictionTreatment = FrictionTreatment.ExplicitAtFoot)
        {
            // Validate the arguments: a name, a geometry and the closure laws are compulsory, and the grid needs
            // at least one interval
            Name = name ?? throw new ArgumentNullException(nameof(name));
            Geometry = geometry ?? throw new ArgumentNullException(nameof(geometry));
            ArgumentNullException.ThrowIfNull(subModels);
            if (intervalCount < 1)
                throw new ArgumentOutOfRangeException(nameof(intervalCount), "A conduit needs at least one interval.");

            // Keep references to the closure laws; the wall friction is the one of this cross-section (pipe or
            // annulus), as the container may hold different laws for the two
            pvt = subModels.LiquidPvt ?? throw new ArgumentException("No PVT model.", nameof(subModels));
            soundSpeedModel = subModels.SoundSpeed ?? throw new ArgumentException("No sound-speed model.", nameof(subModels));
            rheology = subModels.Rheology ?? throw new ArgumentException("No rheology provider.", nameof(subModels));
            friction = subModels.FrictionFor(geometry.CrossSection) ?? throw new ArgumentException("No wall-friction model.", nameof(subModels));
            thermal = subModels.Thermal ?? throw new ArgumentException("No thermal model.", nameof(subModels));
            FrictionTreatment = frictionTreatment;
            // The vapour pressure is the floor of the pressure: below it the column separates (discrete vapour
            // cavity model in UpdateInterior)
            if (!double.IsFinite(subModels.VapourPressure))
                throw new ArgumentException("The vapour pressure must be finite.", nameof(subModels));
            VapourPressure = subModels.VapourPressure;

            // Uniform grid: Δs = L/N, A from the cross-section, N + 1 grid points including both ends
            this.intervalCount = intervalCount;
            gridSpacing = geometry.Length / intervalCount;
            area = geometry.Area;
            int points = intervalCount + 1;

            // Allocate every array once: nothing is allocated during a time step (design principle 6)
            abscissa = new double[points];
            verticalDepth = new double[points];
            verticalDepthGradient = new double[points];
            temperature = new double[points];
            temperatureTimeDerivative = new double[points];
            temperatureAbscissaDerivative = new double[points];
            midTemperature = new double[intervalCount];
            pressure = new double[points];
            velocity = new double[points];
            velocityLeft = new double[points];
            velocityRight = new double[points];
            cavity = new double[points];
            nextPressure = new double[points];
            nextVelocity = new double[points];
            nextVelocityLeft = new double[points];
            nextVelocityRight = new double[points];
            nextCavity = new double[points];
            density = new double[points];
            densityTemperatureDerivative = new double[points];
            soundSpeed = new double[points];
            frictionForce = new double[points];
            frictionForceDerivative = new double[points];
            thermalSource = new double[points];
            hydrostaticGradient = new double[intervalCount];
            plusConstant = new double[points];
            plusAdmittance = new double[points];
            minusConstant = new double[points];
            minusAdmittance = new double[points];

            // Abscissa s_i = i·Δs (the last point exactly at L, free of round-off) and the TVD z_i of each grid
            // point, read from the path of the conduit
            for (int i = 0; i < points; i++)
            {
                abscissa[i] = i == intervalCount ? geometry.Length : i * gridSpacing;
                verticalDepth[i] = geometry.Path.VerticalDepthAt(abscissa[i]);
            }
            // dz/ds at each grid point by central differences, one-sided at the two ends; the thermal model
            // uses it to turn dT/dz into dT/ds
            for (int i = 0; i < points; i++)
            {
                int lower = Math.Max(i - 1, 0), upper = Math.Min(i + 1, intervalCount);
                verticalDepthGradient[i] = (verticalDepth[upper] - verticalDepth[lower]) / (abscissa[upper] - abscissa[lower]);
            }

            // Read-only views of the arrays for callers: they follow the arrays without copying them
            Abscissa = Array.AsReadOnly(abscissa);
            VerticalDepth = Array.AsReadOnly(verticalDepth);
            Pressure = Array.AsReadOnly(pressure);
            Velocity = Array.AsReadOnly(velocity);
            Density = Array.AsReadOnly(density);
            SoundSpeed = Array.AsReadOnly(soundSpeed);
            Temperature = Array.AsReadOnly(temperature);

            // A neutral initial state, atmospheric pressure and no flow, so that every property is defined
            // until SetState, InitializeAtRest or InitializeSteadyFlow sets the real one
            Array.Fill(pressure, HydraulicConventions.AtmosphericPressure);
            RefreshTemperature(0.0);
            RefreshProperties();
        }

        /// <summary>Name of the branch.</summary>
        public string Name { get; }

        /// <summary>Cross-section and path.</summary>
        public ConduitGeometry Geometry { get; }

        /// <summary>How friction enters the compatibility relations.</summary>
        public FrictionTreatment FrictionTreatment { get; }

        /// <summary>N, the number of intervals.</summary>
        public int IntervalCount => intervalCount;

        /// <summary>Δs = L/N [m].</summary>
        public double IntervalLength => gridSpacing;

        /// <summary>Flow area A [m²].</summary>
        public double Area => area;

        /// <summary>s at the grid points [m].</summary>
        public ReadOnlyCollection<double> Abscissa { get; }

        /// <summary>z at the grid points [m].</summary>
        public ReadOnlyCollection<double> VerticalDepth { get; }

        /// <summary>Absolute pressure at the grid points [Pa].</summary>
        public ReadOnlyCollection<double> Pressure { get; }

        /// <summary>Velocity at the grid points, positive towards increasing s [m/s].</summary>
        public ReadOnlyCollection<double> Velocity { get; }

        /// <summary>Density ρ(p, T) at the grid points [kg/m³].</summary>
        public ReadOnlyCollection<double> Density { get; }

        /// <summary>Sound speed at the grid points [m/s].</summary>
        public ReadOnlyCollection<double> SoundSpeed { get; }

        /// <summary>Temperature at the grid points [K].</summary>
        public ReadOnlyCollection<double> Temperature { get; }

        /// <summary>
        /// Mass of liquid in the conduit, M = Σ ρ·A·Δs with half weights at the two ends, less the liquid that
        /// vapour cavities displace, Σ ρ·V_cav [kg] (section 7 of the plan).
        /// </summary>
        public double Mass
        {
            get
            {
                // Trapezoidal quadrature of ρ along the conduit: half weights at the two ends, full weights inside
                double sum = 0.5 * (density[0] + density[intervalCount]);
                for (int i = 1; i < intervalCount; i++)
                    sum += density[i];
                double mass = sum * area * gridSpacing;
                // A cavity is a volume without liquid: remove the liquid it displaces (ends hold no cavity, the
                // nodes book theirs)
                for (int i = 1; i < intervalCount; i++)
                {
                    if (cavity[i] > 0.0)
                        mass -= density[i] * cavity[i];
                }
                return mass;
            }
        }

        /// <summary>Vapour pressure, the pressure at a cavity [Pa].</summary>
        public double VapourPressure { get; }

        /// <summary>Total volume of the vapour cavities at the interior grid points [m³].</summary>
        public double CavityVolume
        {
            get
            {
                // Sum of the cavity volumes lumped at the interior grid points
                double sum = 0.0;
                for (int i = 1; i < intervalCount; i++)
                    sum += cavity[i];
                return sum;
            }
        }

        /// <summary>Number of interior grid points that hold a vapour cavity.</summary>
        public int CavitatingPointCount
        {
            get
            {
                // Count the interior grid points whose cavity volume is positive
                int count = 0;
                for (int i = 1; i < intervalCount; i++)
                {
                    if (cavity[i] > 0.0)
                        count++;
                }
                return count;
            }
        }

        /// <summary>Mass rate through the inlet, ρ·A·u at s = 0, positive towards increasing s [kg/s].</summary>
        public double InletMassRate => density[0] * area * velocity[0];

        /// <summary>Mass rate through the outlet, ρ·A·u at s = L, positive towards increasing s [kg/s].</summary>
        public double OutletMassRate => density[intervalCount] * area * velocity[intervalCount];

        /// <summary>Mass that entered through the inlet since the state was set, trapezoidal in time [kg].</summary>
        public double CumulativeInletMass { get; private set; }

        /// <summary>Mass that left through the outlet since the state was set, trapezoidal in time [kg].</summary>
        public double CumulativeOutletMass { get; private set; }

        /// <summary>max(|u| + c) over the grid points [m/s], which sets the CFL limit.</summary>
        public double MaximumCharacteristicSpeed
        {
            get
            {
                // The fastest characteristic of the conduit, u + c or c − u, whichever is larger at any point
                double maximum = 0.0;
                for (int i = 0; i <= intervalCount; i++)
                    maximum = Math.Max(maximum, Math.Abs(velocity[i]) + soundSpeed[i]);
                return maximum;
            }
        }

        /// <summary>Pressure at one end [Pa].</summary>
        public double EndPressure(FlowPathEnd end) => pressure[EndIndex(end)];

        /// <summary>Velocity at one end [m/s].</summary>
        public double EndVelocity(FlowPathEnd end) => velocity[EndIndex(end)];

        /// <summary>
        /// Sets the state. The temperature field is evaluated at <paramref name="time"/>, the cumulative
        /// boundary masses are reset.
        /// </summary>
        /// <param name="pressures">Absolute pressure at the N + 1 grid points [Pa].</param>
        /// <param name="velocities">Velocity at the N + 1 grid points [m/s].</param>
        /// <param name="time">Time of the state [s].</param>
        public void SetState(IReadOnlyList<double> pressures, IReadOnlyList<double> velocities, double time = 0.0)
        {
            // One value per grid point for each variable
            ArgumentNullException.ThrowIfNull(pressures);
            ArgumentNullException.ThrowIfNull(velocities);
            if (pressures.Count != intervalCount + 1 || velocities.Count != intervalCount + 1)
                throw new ArgumentException($"The state needs {intervalCount + 1} values per variable.");
            // Copy the state after checking each value: absolute pressures must be positive, velocities finite
            for (int i = 0; i <= intervalCount; i++)
            {
                if (!(pressures[i] > 0.0) || double.IsInfinity(pressures[i]))
                    throw new ArgumentOutOfRangeException(nameof(pressures), "Pressures must be positive absolute pressures.");
                if (!double.IsFinite(velocities[i]))
                    throw new ArgumentOutOfRangeException(nameof(velocities), "Velocities must be finite.");
                pressure[i] = pressures[i];
                velocity[i] = velocities[i];
            }
            // A state set from outside is all liquid; temperature, properties and sources follow from it, and the
            // boundary mass counters restart from zero
            ClearCavities();
            RefreshTemperature(time);
            RefreshProperties();
            CumulativeInletMass = 0.0;
            CumulativeOutletMass = 0.0;
        }

        /// <summary>A liquid state without cavities: the same velocity on both sides of every grid point.</summary>
        private void ClearCavities()
        {
            // Both side velocities take the velocity of the point, and every cavity volume is reset to zero
            Array.Copy(velocity, velocityLeft, velocity.Length);
            Array.Copy(velocity, velocityRight, velocity.Length);
            Array.Clear(cavity);
        }

        /// <summary>
        /// Fluid at rest in the discrete hydrostatic balance of the branch: each interval carries the
        /// increment H_j of the gravity term, so the state stays at rest to round-off.
        /// </summary>
        /// <param name="boundaryPressure">Absolute pressure at <paramref name="boundaryEnd"/> [Pa].</param>
        /// <param name="boundaryEnd">End at which the pressure is known.</param>
        /// <param name="time">Time of the state [s].</param>
        public void InitializeAtRest(double boundaryPressure, FlowPathEnd boundaryEnd, double time = 0.0)
        {
            if (!(boundaryPressure > 0.0) || double.IsInfinity(boundaryPressure))
                throw new ArgumentOutOfRangeException(nameof(boundaryPressure), "The boundary pressure must be a positive absolute pressure.");
            // The temperature field is needed first: the hydrostatic increments use ρ(p, T)
            RefreshTemperature(time);
            // No flow anywhere
            Array.Clear(velocity);
            if (boundaryEnd == FlowPathEnd.Inlet)
            {
                // Known pressure at s = 0: march forward, p_j+1 = p_j + H_j, interval by interval
                pressure[0] = boundaryPressure;
                for (int j = 0; j < intervalCount; j++)
                    pressure[j + 1] = pressure[j] + HydrostaticIncrement(pressure[j], j, forward: true);
            }
            else
            {
                // Known pressure at s = L: march backward, p_j = p_j+1 + H_j (H_j computed from the lower end)
                pressure[intervalCount] = boundaryPressure;
                for (int j = intervalCount - 1; j >= 0; j--)
                    pressure[j] = pressure[j + 1] + HydrostaticIncrement(pressure[j + 1], j, forward: false);
            }
            // All liquid, properties at the new state, boundary mass counters restarted
            ClearCavities();
            RefreshProperties();
            CumulativeInletMass = 0.0;
            CumulativeOutletMass = 0.0;
        }

        /// <summary>
        /// Steady flow at a constant mass rate, marched over the grid of the branch from a pressure known at
        /// one end: dp/ds = ρ(p, T)·g·dz/ds − F_w, one Runge–Kutta step per interval with the closures of the
        /// transient scheme. Velocities are ṁ/(ρA). This is the start of a simulation without spurious
        /// transients; the transient scheme keeps it to its first-order discretisation error.
        /// </summary>
        /// <param name="massRate">ṁ, positive towards increasing s [kg/s].</param>
        /// <param name="boundaryPressure">Absolute pressure at <paramref name="boundaryEnd"/> [Pa].</param>
        /// <param name="boundaryEnd">End at which the pressure is known.</param>
        /// <param name="time">Time of the state [s].</param>
        public void InitializeSteadyFlow(double massRate, double boundaryPressure, FlowPathEnd boundaryEnd, double time = 0.0)
        {
            if (!double.IsFinite(massRate))
                throw new ArgumentOutOfRangeException(nameof(massRate), "The mass rate must be finite.");
            if (!(boundaryPressure > 0.0) || double.IsInfinity(boundaryPressure))
                throw new ArgumentOutOfRangeException(nameof(boundaryPressure), "The boundary pressure must be a positive absolute pressure.");
            // The temperature field is needed first: density and rheology depend on it
            RefreshTemperature(time);
            if (boundaryEnd == FlowPathEnd.Inlet)
            {
                // Known pressure at s = 0: march forward with gravity and friction, interval by interval
                pressure[0] = boundaryPressure;
                for (int j = 0; j < intervalCount; j++)
                    pressure[j + 1] = pressure[j] + SteadyIncrement(pressure[j], j, forward: true, massRate);
            }
            else
            {
                // Known pressure at s = L: march backward (the usual case: the outlet pressure is known and the
                // flow comes from the inlet)
                pressure[intervalCount] = boundaryPressure;
                for (int j = intervalCount - 1; j >= 0; j--)
                    pressure[j] = pressure[j + 1] + SteadyIncrement(pressure[j + 1], j, forward: false, massRate);
            }
            // Check the marched pressures, then set the velocity that carries the mass rate at each point,
            // u = ṁ/(ρA), with the local density: the velocity follows the density, the mass rate is constant
            for (int i = 0; i <= intervalCount; i++)
            {
                if (!(pressure[i] > 0.0) || double.IsInfinity(pressure[i]))
                    throw new InvalidOperationException($"Branch '{Name}': the steady pressure at s = {abscissa[i]:G6} m is {pressure[i]:G6} Pa, not a positive absolute pressure.");
                velocity[i] = massRate / (pvt.Density(pressure[i], temperature[i]) * area);
            }
            // All liquid, properties at the new state, boundary mass counters restarted
            ClearCavities();
            RefreshProperties();
            CumulativeInletMass = 0.0;
            CumulativeOutletMass = 0.0;
        }

        /// <summary>Pressure at an abscissa, by linear interpolation between grid points [Pa].</summary>
        public double PressureAt(double s) => InterpolateAt(pressure, s);

        /// <summary>Velocity at an abscissa, by linear interpolation between grid points [m/s].</summary>
        public double VelocityAt(double s) => InterpolateAt(velocity, s);

        /// <summary>Density at an abscissa, by linear interpolation between grid points [kg/m³].</summary>
        public double DensityAt(double s) => InterpolateAt(density, s);

        /// <summary>True vertical depth at an abscissa, by linear interpolation between grid points [m].</summary>
        public double VerticalDepthAt(double s) => InterpolateAt(verticalDepth, s);

        /// <summary>Temperature at one end [K].</summary>
        public double EndTemperature(FlowPathEnd end) => temperature[EndIndex(end)];

        /// <summary>True vertical depth at one end [m].</summary>
        public double EndVerticalDepth(FlowPathEnd end) => verticalDepth[EndIndex(end)];

        /// <summary>(∂ρ/∂p)_T at one end for a given pressure, at the temperature of that end [kg/(m³·Pa)].</summary>
        public double EndDensityPressureDerivative(FlowPathEnd end, double endPressure) =>
            pvt.Evaluate(endPressure, temperature[EndIndex(end)]).DensityPressureDerivative;

        /// <summary>Mass rate ρ·A·u at one end, positive towards increasing s [kg/s].</summary>
        public double EndMassRate(FlowPathEnd end) => end == FlowPathEnd.Outlet ? OutletMassRate : InletMassRate;

        // ------------------------------------------------------------------------------------------------
        // Time step, driven by HydraulicNetwork
        // ------------------------------------------------------------------------------------------------

        /// <summary>
        /// Characteristic constants of the new level: C⁺ at points 1…N, C⁻ at points 0…N−1. A characteristic
        /// whose foot lies in interval [j, j+1] sees the velocity on the right of point j and on the left of
        /// point j + 1, which differ only at a vapour cavity.
        /// </summary>
        internal void ComputeCharacteristics(double timeStep)
        {
            bool semiImplicit = FrictionTreatment == FrictionTreatment.SemiImplicit;

            // C⁺ family (speed u + c, travels towards +s): the characteristic reaching point p at the new level
            // left the interval [p−1, p] at the current level. Point 0 has no C⁺ from inside; the inlet node
            // supplies that information.
            for (int p = 1; p <= intervalCount; p++)
            {
                // n is the upstream neighbour of p for this family
                int n = p - 1;
                // θ = distance from p back to the foot, in units of Δs, for the speed u + c varying linearly over
                // the interval (throws if the step breaks the CFL condition)
                double theta = CharacteristicFoot.Locate(velocityLeft[p] + soundSpeed[p], velocityRight[n] + soundSpeed[n], gridSpacing, timeStep);
                // State at the foot by linear interpolation between p and n: velocity, pressure, density, sound
                // speed and the thermal source s₁*
                double uFoot = CharacteristicFoot.Interpolate(velocityLeft[p], velocityRight[n], theta);
                double pFoot = CharacteristicFoot.Interpolate(pressure[p], pressure[n], theta);
                double rhoFoot = CharacteristicFoot.Interpolate(density[p], density[n], theta);
                double cFoot = CharacteristicFoot.Interpolate(soundSpeed[p], soundSpeed[n], theta);
                double thermalFoot = CharacteristicFoot.Interpolate(thermalSource[p], thermalSource[n], theta);
                // Impedance Z_A = ρ_ref·c at the foot, frozen at the previous level
                double impedance = rhoFoot * cFoot;
                // Source terms of S⁺ (times ρ_ref): gravity as the well-balanced hydrostatic gradient H_j/Δs of
                // the interval the foot lies in, plus c·s₁* for the thermal term of note D1
                double sources = hydrostaticGradient[n] + cFoot * thermalFoot;
                if (semiImplicit)
                {
                    // Friction linearised at the grid point: F_w(u) ≈ F_w(u⁰) + F_w'·(u − u⁰). The part with the
                    // new velocity, Δt·F_w'·u/ρ, moves to the left-hand side, which divides the relation by
                    // factor = 1 + Δt·F_w'/ρ; the rest stays among the sources.
                    double factor = 1.0 + timeStep * frictionForceDerivative[p] / rhoFoot;
                    sources -= frictionForce[p] - frictionForceDerivative[p] * velocityLeft[p];
                    // Normalised C⁺ relation u_P = C⁺ − p_P·Y⁺, with C⁺ = (u_A + p_A/Z + Δt·S⁺)/factor
                    plusConstant[p] = (uFoot + pFoot / impedance + timeStep * sources / rhoFoot) / factor;
                    // and admittance Y⁺ = 1/(Z·factor)
                    plusAdmittance[p] = 1.0 / (impedance * factor);
                }
                else
                {
                    // Explicit friction: F_w of the previous level, interpolated at the foot like the rest
                    sources -= CharacteristicFoot.Interpolate(frictionForce[p], frictionForce[n], theta);
                    // Normalised C⁺ relation u_P = C⁺ − p_P·Y⁺, C⁺ = u_A + p_A/Z + Δt·S⁺ (eq. 53 in compatibility form)
                    plusConstant[p] = uFoot + pFoot / impedance + timeStep * sources / rhoFoot;
                    plusAdmittance[p] = 1.0 / impedance;
                }
            }

            // C⁻ family (speed u − c, travels towards −s): the characteristic reaching point p left the interval
            // [p, p+1]. Point N has no C⁻ from inside; the outlet node supplies that information.
            for (int p = 0; p < intervalCount; p++)
            {
                // n is the upstream neighbour of p for this family
                int n = p + 1;
                // θ for the speed towards p, c − u, varying linearly over the interval
                double theta = CharacteristicFoot.Locate(soundSpeed[p] - velocityRight[p], soundSpeed[n] - velocityLeft[n], gridSpacing, timeStep);
                // State at the foot B by linear interpolation between p and n
                double uFoot = CharacteristicFoot.Interpolate(velocityRight[p], velocityLeft[n], theta);
                double pFoot = CharacteristicFoot.Interpolate(pressure[p], pressure[n], theta);
                double rhoFoot = CharacteristicFoot.Interpolate(density[p], density[n], theta);
                double cFoot = CharacteristicFoot.Interpolate(soundSpeed[p], soundSpeed[n], theta);
                double thermalFoot = CharacteristicFoot.Interpolate(thermalSource[p], thermalSource[n], theta);
                // Impedance Z_B = ρ_ref·c at the foot
                double impedance = rhoFoot * cFoot;
                // Sources of S⁻ (times ρ_ref): the same gravity of interval [p, p+1], and −c·s₁* (the thermal term
                // enters the two families with opposite signs)
                double sources = hydrostaticGradient[p] - cFoot * thermalFoot;
                if (semiImplicit)
                {
                    // Same linearisation of the friction as for C⁺, around the velocity on the right of p
                    double factor = 1.0 + timeStep * frictionForceDerivative[p] / rhoFoot;
                    sources -= frictionForce[p] - frictionForceDerivative[p] * velocityRight[p];
                    // Normalised C⁻ relation u_P = C⁻ + p_P·Y⁻, C⁻ = (u_B − p_B/Z + Δt·S⁻)/factor
                    minusConstant[p] = (uFoot - pFoot / impedance + timeStep * sources / rhoFoot) / factor;
                    minusAdmittance[p] = 1.0 / (impedance * factor);
                }
                else
                {
                    // Explicit friction interpolated at the foot
                    sources -= CharacteristicFoot.Interpolate(frictionForce[p], frictionForce[n], theta);
                    // Normalised C⁻ relation u_P = C⁻ + p_P·Y⁻, C⁻ = u_B − p_B/Z + Δt·S⁻ (eq. 54 in compatibility form)
                    minusConstant[p] = uFoot - pFoot / impedance + timeStep * sources / rhoFoot;
                    minusAdmittance[p] = 1.0 / impedance;
                }
            }
        }

        /// <summary>
        /// Interior points 1…N−1 of the new level: p = (C⁺ − C⁻)/(Y⁺ + Y⁻), u = C⁺ − p·Y⁺, with the discrete vapour
        /// cavity model where that pressure would fall below the vapour pressure.
        /// </summary>
        /// <remarks>
        /// <b>Discrete vapour cavity model</b> (Wylie and Streeter, Fluid Transients, ch. 8). A cavity is lumped
        /// at the grid point: the pressure there is the vapour pressure p_v, the two characteristics give the
        /// velocities on either side, u_left = C⁺ − p_v·Y⁺ and u_right = C⁻ + p_v·Y⁻, and the cavity volume
        /// follows the imbalance, dV/dt = A·(u_right − u_left), integrated with equal weights on the two time
        /// levels. When V would turn negative the cavity collapses and the point is liquid again. This is what
        /// happens at the top of a string whose mud free-falls after the pumps stop. The liquid inventory is
        /// reduced by ρ·V.
        /// </remarks>
        /// <param name="timeStep">Δt [s].</param>
        internal void UpdateInterior(double timeStep)
        {
            for (int p = 1; p < intervalCount; p++)
            {
                // Intersection of the two relations u = C⁺ − p·Y⁺ and u = C⁻ + p·Y⁻: the liquid solution
                double newPressure = (plusConstant[p] - minusConstant[p]) / (plusAdmittance[p] + minusAdmittance[p]);
                // A cavity exists at the point, or the liquid solution falls below the vapour pressure: the column
                // separates here
                if (cavity[p] > 0.0 || newPressure < VapourPressure)
                {
                    // At the vapour pressure each characteristic gives its own velocity: the fluid arriving from the
                    // left (C⁺) and the fluid leaving to the right (C⁻)
                    double left = plusConstant[p] - VapourPressure * plusAdmittance[p];
                    double right = minusConstant[p] + VapourPressure * minusAdmittance[p];
                    // The cavity grows by the outflow minus the inflow, A·(u_right − u_left), averaged over the old
                    // and the new level (trapezoidal rule)
                    double volume = cavity[p] + 0.5 * timeStep * area * ((right - left) + (velocityRight[p] - velocityLeft[p]));
                    if (volume > 0.0)
                    {
                        // The cavity persists: pressure held at p_v, two velocities, the mean as the point velocity
                        nextPressure[p] = VapourPressure;
                        nextVelocityLeft[p] = left;
                        nextVelocityRight[p] = right;
                        nextVelocity[p] = 0.5 * (left + right);
                        nextCavity[p] = volume;
                        continue;
                    }
                    // The cavity has been refilled within the step: it collapses and the point is liquid again,
                    // with a pressure at least the vapour pressure
                    newPressure = Math.Max(newPressure, VapourPressure);
                }
                // Liquid point: the velocity from the C⁺ relation, the same on both sides, no cavity
                double newVelocity = plusConstant[p] - newPressure * plusAdmittance[p];
                nextPressure[p] = newPressure;
                nextVelocity[p] = newVelocity;
                nextVelocityLeft[p] = newVelocity;
                nextVelocityRight[p] = newVelocity;
                nextCavity[p] = 0.0;
            }
        }

        /// <summary>
        /// The characteristic that reaches an end from inside: (C⁺, Y⁺) at the outlet, where u = C⁺ − p·Y⁺, and
        /// (C⁻, Y⁻) at the inlet, where u = C⁻ + p·Y⁻.
        /// </summary>
        internal (double Constant, double Admittance) EndCharacteristic(FlowPathEnd end) =>
            end == FlowPathEnd.Outlet
                ? (plusConstant[intervalCount], plusAdmittance[intervalCount])
                : (minusConstant[0], minusAdmittance[0]);

        /// <summary>Density at an end for a given pressure, at the temperature of that end [kg/m³].</summary>
        internal double EndDensity(FlowPathEnd end, double endPressure) => pvt.Density(endPressure, temperature[EndIndex(end)]);

        /// <summary>Sets the new pressure at an end; the velocity follows from the characteristic.</summary>
        /// <returns>The new velocity at that end [m/s].</returns>
        internal double SetEndPressure(FlowPathEnd end, double endPressure)
        {
            int i = EndIndex(end);
            // The only relation that reaches this end from inside the conduit
            (double constant, double admittance) = EndCharacteristic(end);
            // With the pressure solved by the node, that relation gives the velocity: u = C⁺ − p·Y⁺ at the
            // outlet, u = C⁻ + p·Y⁻ at the inlet
            double endVelocity = end == FlowPathEnd.Outlet ? constant - endPressure * admittance : constant + endPressure * admittance;
            // Store the new state of the end point; ends never hold a cavity (the node does)
            nextPressure[i] = endPressure;
            nextVelocity[i] = endVelocity;
            nextVelocityLeft[i] = endVelocity;
            nextVelocityRight[i] = endVelocity;
            nextCavity[i] = 0.0;
            return endVelocity;
        }

        /// <summary>Makes the new level current and evaluates properties and sources there.</summary>
        internal void Commit(double timeStep, double time)
        {
            // Mass rates at the ends before the step, for the trapezoidal integration of the boundary fluxes
            double inletBefore = InletMassRate;
            double outletBefore = OutletMassRate;
            // The new level becomes the current one
            Array.Copy(nextPressure, pressure, pressure.Length);
            Array.Copy(nextVelocity, velocity, velocity.Length);
            Array.Copy(nextVelocityLeft, velocityLeft, velocityLeft.Length);
            Array.Copy(nextVelocityRight, velocityRight, velocityRight.Length);
            Array.Copy(nextCavity, cavity, cavity.Length);
            // Temperature at the new time, then density, sound speed, friction and sources at the new state
            RefreshTemperature(time);
            RefreshProperties();
            // Mass through each end over the step, trapezoidal in time: ½·Δt·(ṁ_before + ṁ_after)
            CumulativeInletMass += 0.5 * timeStep * (inletBefore + InletMassRate);
            CumulativeOutletMass += 0.5 * timeStep * (outletBefore + OutletMassRate);
        }

        // ------------------------------------------------------------------------------------------------
        // Properties and sources
        // ------------------------------------------------------------------------------------------------

        // Grid index of an end: N at the outlet (s = L), 0 at the inlet (s = 0)
        private int EndIndex(FlowPathEnd end) => end == FlowPathEnd.Outlet ? intervalCount : 0;

        private void RefreshTemperature(double time)
        {
            // Temperature and its derivatives at every grid point, from the thermal model at the point's TVD;
            // ∂T/∂s needs dz/ds of the conduit there
            for (int i = 0; i <= intervalCount; i++)
            {
                ThermalState state = thermal.Evaluate(new ThermalContext { VerticalDepth = verticalDepth[i], VerticalDepthGradient = verticalDepthGradient[i], Time = time });
                temperature[i] = state.Temperature;
                temperatureTimeDerivative[i] = state.TimeDerivative;
                temperatureAbscissaDerivative[i] = state.AbscissaDerivative;
            }
            // Temperature at the middle of each interval, for the midpoint stages of the Runge–Kutta increments
            for (int j = 0; j < intervalCount; j++)
            {
                double gradient = (verticalDepth[j + 1] - verticalDepth[j]) / (abscissa[j + 1] - abscissa[j]);
                midTemperature[j] = thermal.Evaluate(new ThermalContext { VerticalDepth = 0.5 * (verticalDepth[j] + verticalDepth[j + 1]), VerticalDepthGradient = gradient, Time = time }).Temperature;
            }
        }

        private void RefreshProperties()
        {
            bool semiImplicit = FrictionTreatment == FrictionTreatment.SemiImplicit;
            for (int i = 0; i <= intervalCount; i++)
            {
                // Density and its derivatives at (p, T) from the PVT law
                LiquidPvtState state = pvt.Evaluate(pressure[i], temperature[i]);
                density[i] = state.Density;
                densityTemperatureDerivative[i] = state.DensityTemperatureDerivative;
                // Sound speed from the PVT state, c = (∂ρ/∂p)^−½ for rigid walls
                soundSpeed[i] = soundSpeedModel.SoundSpeed(new SoundSpeedContext { Density = state.Density, DensityPressureDerivative = state.DensityPressureDerivative });
                // Rheology valid at the local (p, T), then the friction force per unit volume at the local velocity
                IRheologyModel localRheology = rheology.At(pressure[i], temperature[i]);
                frictionForce[i] = FrictionForce(velocity[i], state.Density, localRheology);
                if (semiImplicit)
                {
                    // ∂F_w/∂u by a central difference of the friction law, with a step relative to |u| (and a
                    // floor, so that it stays defined at rest)
                    double delta = 1e-6 * (Math.Abs(velocity[i]) + 1e-3);
                    frictionForceDerivative[i] = (FrictionForce(velocity[i] + delta, state.Density, localRheology) - FrictionForce(velocity[i] - delta, state.Density, localRheology)) / (2.0 * delta);
                }
                // s₁* = s₁ − (∂ρ/∂T)·DT/Dt with s₁ = 0 in a conduit of constant area without sources
                thermalSource[i] = -state.DensityTemperatureDerivative * (temperatureTimeDerivative[i] + velocity[i] * temperatureAbscissaDerivative[i]);
            }
            // Well-balanced gravity: the hydrostatic increment of each interval at the current pressure, divided by
            // its length, is the gravity source of every characteristic whose foot lies in that interval
            for (int j = 0; j < intervalCount; j++)
                hydrostaticGradient[j] = HydrostaticIncrement(pressure[j], j, forward: true) / (abscissa[j + 1] - abscissa[j]);
        }

        /// <summary>
        /// F_w = (τ_i·P_i + τ_o·P_o)/A + K_d·ρ·u|u|/2 [N/m³], positive when it drags the fluid towards −s
        /// (eq. 23, see <see cref="ConduitFriction"/>).
        /// </summary>
        private double FrictionForce(double bulkVelocity, double localDensity, IRheologyModel localRheology) =>
            ConduitFriction.Force(friction, Geometry, bulkVelocity, localDensity, localRheology);

        /// <summary>
        /// Steady pressure increment across interval j at a constant mass rate, from
        /// <paramref name="startPressure"/> at its upper end in s (forward) or at its lower end (backward): one
        /// classical Runge–Kutta step of dp/ds = ρ(p, T)·g·dz/ds − F_w(ṁ/(ρA)). At zero mass rate this is
        /// <see cref="HydrostaticIncrement"/>. The convective term ρu·∂u/∂s is neglected; it is of order
        /// u²·∂ρ/∂s, far below gravity and friction for a liquid.
        /// </summary>
        private double SteadyIncrement(double startPressure, int interval, bool forward, double massRate)
        {
            // The step runs from point "from" to point "to": forward from j to j+1, backward from j+1 to j
            int from = forward ? interval : interval + 1;
            int to = forward ? interval + 1 : interval;
            // Signed step length h (negative when marching backward) and g·dz/ds over the interval
            double step = abscissa[to] - abscissa[from];
            double gravity = Constants.GravitationalAcceleration * (verticalDepth[to] - verticalDepth[from]) / step;
            // Right-hand side of the steady momentum balance at a pressure and temperature: gravity minus the
            // wall friction at the velocity that carries the mass rate with the local density
            double Gradient(double p, double t)
            {
                double rho = pvt.Density(p, t);
                return rho * gravity - FrictionForce(massRate / (rho * area), rho, rheology.At(p, t));
            }
            // Classical Runge–Kutta stages: start of the interval, twice the midpoint, end of the interval
            double k1 = Gradient(startPressure, temperature[from]);
            double k2 = Gradient(startPressure + 0.5 * step * k1, midTemperature[interval]);
            double k3 = Gradient(startPressure + 0.5 * step * k2, midTemperature[interval]);
            double k4 = Gradient(startPressure + step * k3, temperature[to]);
            // Weighted average of the stages times the step: the pressure change over the interval
            return step * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
        }

        /// <summary>Linear interpolation of a grid-point array at an abscissa, clamped to [0, L].</summary>
        private double InterpolateAt(double[] values, double s)
        {
            // Outside the conduit: hold the value of the nearest end
            if (!(s > 0.0))
                return values[0];
            if (!(s < abscissa[intervalCount]))
                return values[intervalCount];
            // Interval j containing s: the estimate s/Δs, corrected by a step either way for round-off
            int j = Math.Min((int)(s / gridSpacing), intervalCount - 1);
            while (j > 0 && s < abscissa[j])
                j--;
            while (j < intervalCount - 1 && s > abscissa[j + 1])
                j++;
            // Linear interpolation between the two ends of the interval
            double fraction = (s - abscissa[j]) / (abscissa[j + 1] - abscissa[j]);
            return values[j] + fraction * (values[j + 1] - values[j]);
        }

        /// <summary>
        /// Hydrostatic pressure increment across interval j, from <paramref name="startPressure"/> at its
        /// upper end in s (forward) or at its lower end (backward): one classical Runge–Kutta step of
        /// dp = ρ(p, T(z))·g·dz, with the arithmetic of <see cref="SteadyStateMarch"/>.
        /// </summary>
        private double HydrostaticIncrement(double startPressure, int interval, bool forward)
        {
            // From point "from" to point "to", as in SteadyIncrement
            int from = forward ? interval : interval + 1;
            int to = forward ? interval + 1 : interval;
            // g·Δz across the interval (negative when the step goes up)
            double gdz = Constants.GravitationalAcceleration * (verticalDepth[to] - verticalDepth[from]);
            // Runge–Kutta stages of dp = ρ(p, T)·g·dz, written in terms of the densities: at the start, twice at
            // the midpoint (with the pressures they predict) and at the end
            double rho1 = pvt.Density(startPressure, temperature[from]);
            double rho2 = pvt.Density(startPressure + 0.5 * gdz * rho1, midTemperature[interval]);
            double rho3 = pvt.Density(startPressure + 0.5 * gdz * rho2, midTemperature[interval]);
            double rho4 = pvt.Density(startPressure + gdz * rho3, temperature[to]);
            // Increment H_j = g·Δz times the Runge–Kutta mean density
            return gdz * (rho1 + 2.0 * rho2 + 2.0 * rho3 + rho4) / 6.0;
        }
    }
}
