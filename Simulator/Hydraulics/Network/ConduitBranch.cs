using System.Collections.ObjectModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Geometry;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Numerics;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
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
    /// of Cayeux, OMAE2026-176602): one liquid, grid points i = 0…N. The branch owns the state (p, u) and
    /// evaluates the closure laws through <see cref="HydraulicSubModels"/>. Its ends are set by the
    /// <see cref="HydraulicNode"/>s they are attached to.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Compatibility relations.</b> With ρ_ref, c and Z = ρ_ref·c frozen at the previous level and
    /// interpolated at the feet A (C⁺) and B (C⁻):
    /// u_P + p_P/Z_A = u_A + p_A/Z_A + Δt·S⁺_A and u_P − p_P/Z_B = u_B − p_B/Z_B + Δt·S⁻_B, with
    /// S^± = (R ± c·s₁*)/ρ_ref. In a conduit of constant area without mass sources s₁ = 0,
    /// R = −F_w + ρ·g·dz/ds, and s₁* = −(∂ρ/∂T)·DT/Dt is the thermal term of derivation note D1, zero in the
    /// isothermal stage 1 cases.
    /// </para>
    /// <para>
    /// <b>Gravity.</b> The term ρ·g·dz/ds along a characteristic whose foot lies in the interval
    /// [s_j, s_j+1] is the discrete hydrostatic gradient of that interval, H_j/Δs_j, where H_j is the
    /// hydrostatic pressure increment over the interval integrated by one classical Runge–Kutta step from
    /// p_j, as in <see cref="SteadyStateMarch"/>. With linear interpolation of p this keeps a fluid at rest
    /// exactly at rest (to round-off), whatever the compressibility and the variation of Z along the branch.
    /// </para>
    /// <para>
    /// <b>Moving control volumes</b> (stage 6, derivation note D2). Each interval j has a fluid volume V_j and
    /// an equivalent area A_j = V_j/Δs_j. When V_j changes over a step, the interval source
    /// s̄₁,j = −ρ̄_j·(V_j^n+1 − V_j^n)/(V_j^n+1·Δt) enters s₁* of the characteristics whose foot lies in it (D2
    /// sections 2.6 and 2.8): the string moving through an annulus interval, or a pipe interval that stretches.
    /// Where the area jumps at a grid point, the point carries two velocities and keeps the mass rate
    /// continuous, p_P = (A_L·C⁺ − A_R·C⁻)/(A_L·Y⁺ + A_R·Y⁻) (D2 eq. 2.8). An interval of the wellbore grid can
    /// hold several pieces of different cross-sections (<see cref="FrictionSegment"/>); its friction is the
    /// length-weighted mean of their pressure gradients, each at its own velocity, with the string surface
    /// moving (clinging). A branch inside the string can follow the pipe (D2 section 1): its grid points are
    /// material points of the pipe, the velocity is the velocity w relative to the pipe, and R gets the
    /// inertial force −ρ·(a + w·∂v/∂s) of the pipe frame; DT/Dt uses the absolute velocity w + v.
    /// </para>
    /// <para>
    /// A branch without any of these (a uniform branch) uses exactly the formulas of stages 1 to 5.
    /// </para>
    /// <para>
    /// <b>Storage.</b> Plain arrays, no allocation in the time step (design principle 6). The state of the
    /// previous level is overwritten when the step is committed.
    /// </para>
    /// <para>
    /// <b>Order of a time step</b>, driven by <see cref="HydraulicNetwork.Step"/>: <see cref="PrepareStep"/>
    /// forms the interval sources of the step; <see cref="ComputeCharacteristics"/> builds, from the current
    /// level, the two characteristic relations that reach each grid point at the new level;
    /// <see cref="UpdateInterior"/> intersects them at the interior points; the nodes then close the two ends
    /// through <see cref="EndCharacteristic"/> and <see cref="SetEndPressure"/>; <see cref="Commit"/> makes the
    /// new level (state and geometry) current and re-evaluates the properties and sources there.
    /// </para>
    /// </remarks>
    public sealed class ConduitBranch
    {
        // Closure laws, taken once from the sub-model container: the solver only talks to interfaces. The pipe
        // and annulus laws are both kept for the pieces of a wellbore interval.
        private readonly ILiquidPvtModel pvt;
        private readonly ISoundSpeedModel soundSpeedModel;
        private readonly IRheologyProvider rheology;
        private readonly IWallFrictionModel friction;
        private readonly IWallFrictionModel pipeFriction;
        private readonly IWallFrictionModel annulusFriction;
        private readonly IThermalModel thermal;
        // Correction of the annular pieces for the eccentricity and rotation of the string (stage 7), and the inputs
        // outside its fitted ranges since they were last taken: per kind, the smallest and largest value and the
        // first and last interval where they were seen
        private readonly IAnnularFlowCorrection annularCorrection;
        private AnnularCorrectionRange correctionRangesSeen;
        private readonly double[] correctionMinimum = new double[AnnularCorrectionRanges.KindCount];
        private readonly double[] correctionMaximum = new double[AnnularCorrectionRanges.KindCount];
        private readonly int[] correctionFirstInterval = new int[AnnularCorrectionRanges.KindCount];
        private readonly int[] correctionLastInterval = new int[AnnularCorrectionRanges.KindCount];

        // Grid: N intervals; Δs = L/N for a uniform grid (the nominal spacing otherwise); nominal area A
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

        // Per interval: length Δs_j, fluid volume V_j and equivalent area A_j = V_j/Δs_j, at the current level and
        // at the new one, and the volume source s̄₁,j of the step [kg/(m³·s)]
        private readonly double[] intervalLength;
        private readonly double[] intervalVolume;
        private readonly double[] nextIntervalVolume;
        private readonly double[] intervalArea;
        private readonly double[] nextIntervalArea;
        private readonly double[] volumeSource;
        // True while the new level's volumes differ from the current ones, and while the step uses sources
        private bool volumeChanged;
        private bool volumeSourcesActive;
        // True when the grid, the areas and the friction are those of stages 1 to 5: one cross-section, one law
        private bool uniform = true;

        // Pieces of the intervals for the friction (wellbore grid): interval j holds the pieces
        // segmentStart[j] … segmentStart[j+1] − 1 of the buffer; null when the branch has one cross-section
        private FrictionSegment[] segmentBuffer = Array.Empty<FrictionSegment>();
        private int[]? segmentStart;
        private int segmentCount;
        private int segmentInterval;

        // Pipe frame of a branch inside a moving string (null otherwise): at each grid point the pipe velocity v
        // and acceleration a (positive towards +s), at the current and the new level, the new positions, and the
        // inertial force −ρ·(a + w·∂v/∂s) of the frame [N/m³]
        private double[]? frameVelocity;
        private double[]? frameAcceleration;
        private double[]? nextFrameVelocity;
        private double[]? nextFrameAcceleration;
        private double[]? nextAbscissa;
        private double[]? nextVerticalDepth;
        private double[]? frameForce;
        private bool geometryChanged;

        // State at the current level, and the new level being built. At a vapour cavity, or where the area jumps,
        // a grid point carries two velocities, on its left (towards lower s) and on its right; elsewhere both
        // equal the velocity.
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

        // Properties and sources at the current level. The friction is held on both sides of each point: the left
        // side belongs to interval i − 1, the right side to interval i.
        private readonly double[] density;
        private readonly double[] densityTemperatureDerivative;
        private readonly double[] soundSpeed;
        private readonly double[] frictionLeft;
        private readonly double[] frictionRight;
        private readonly double[] frictionDerivativeLeft;
        private readonly double[] frictionDerivativeRight;
        private readonly double[] thermalSource;          // c·s₁* is formed at the foot; this is s₁* [kg/(m³·s)]
        private readonly double[] hydrostaticGradient;    // per interval, H_j/Δs_j [Pa/m]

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
            : this(name, geometry, UniformAbscissa(geometry, intervalCount), subModels, frictionTreatment)
        {
            // Uniform grid s_i = i·Δs, with the last point exactly at L
        }

        /// <summary>A conduit on a given grid, for example the wellbore grid of stage 6, whose spacing can change along it.</summary>
        /// <param name="name">Name used in messages and outputs.</param>
        /// <param name="geometry">Nominal cross-section and path; the path length is the last abscissa.</param>
        /// <param name="gridAbscissa">s at the N + 1 grid points, from 0 to L, strictly increasing [m].</param>
        /// <param name="subModels">Closure laws.</param>
        /// <param name="frictionTreatment">How friction enters the compatibility relations.</param>
        public ConduitBranch(string name, ConduitGeometry geometry, IReadOnlyList<double> gridAbscissa, HydraulicSubModels subModels, FrictionTreatment frictionTreatment = FrictionTreatment.ExplicitAtFoot)
        {
            // Validate the arguments: a name, a geometry and the closure laws are compulsory, and the grid needs
            // at least one interval
            Name = name ?? throw new ArgumentNullException(nameof(name));
            Geometry = geometry ?? throw new ArgumentNullException(nameof(geometry));
            ArgumentNullException.ThrowIfNull(subModels);
            ArgumentNullException.ThrowIfNull(gridAbscissa);
            if (gridAbscissa.Count < 2)
                throw new ArgumentOutOfRangeException(nameof(gridAbscissa), "A conduit needs at least one interval.");

            // Keep references to the closure laws; the wall friction is the one of this cross-section (pipe or
            // annulus), as the container may hold different laws for the two
            pvt = subModels.LiquidPvt ?? throw new ArgumentException("No PVT model.", nameof(subModels));
            soundSpeedModel = subModels.SoundSpeed ?? throw new ArgumentException("No sound-speed model.", nameof(subModels));
            rheology = subModels.Rheology ?? throw new ArgumentException("No rheology provider.", nameof(subModels));
            friction = subModels.FrictionFor(geometry.CrossSection) ?? throw new ArgumentException("No wall-friction model.", nameof(subModels));
            pipeFriction = subModels.FrictionFor(FlowGeometry.Pipe) ?? friction;
            annulusFriction = subModels.FrictionFor(FlowGeometry.Annulus) ?? friction;
            thermal = subModels.Thermal ?? throw new ArgumentException("No thermal model.", nameof(subModels));
            annularCorrection = subModels.AnnularCorrection ?? NoAnnularCorrection.Instance;
            FrictionTreatment = frictionTreatment;
            // The vapour pressure is the floor of the pressure: below it the column separates (discrete vapour
            // cavity model in UpdateInterior)
            if (!double.IsFinite(subModels.VapourPressure))
                throw new ArgumentException("The vapour pressure must be finite.", nameof(subModels));
            VapourPressure = subModels.VapourPressure;

            // N intervals, N + 1 grid points including both ends, A from the cross-section
            this.intervalCount = gridAbscissa.Count - 1;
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
            intervalLength = new double[intervalCount];
            intervalVolume = new double[intervalCount];
            nextIntervalVolume = new double[intervalCount];
            intervalArea = new double[intervalCount];
            nextIntervalArea = new double[intervalCount];
            volumeSource = new double[intervalCount];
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
            frictionLeft = new double[points];
            frictionRight = new double[points];
            frictionDerivativeLeft = new double[points];
            frictionDerivativeRight = new double[points];
            thermalSource = new double[points];
            hydrostaticGradient = new double[intervalCount];
            plusConstant = new double[points];
            plusAdmittance = new double[points];
            minusConstant = new double[points];
            minusAdmittance = new double[points];

            // Abscissa s_i and the TVD z_i of each grid point, read from the path of the conduit
            bool evenlySpaced = true;
            for (int i = 0; i < points; i++)
            {
                abscissa[i] = gridAbscissa[i];
                if (!double.IsFinite(abscissa[i]) || (i > 0 && !(abscissa[i] > abscissa[i - 1])))
                    throw new ArgumentException("The grid abscissae must be finite and strictly increasing.", nameof(gridAbscissa));
                verticalDepth[i] = geometry.Path.VerticalDepthAt(abscissa[i]);
                // A uniform grid is exactly the one UniformAbscissa makes
                evenlySpaced &= abscissa[i] == (i == intervalCount ? geometry.Length : i * gridSpacing);
            }
            if (Math.Abs(abscissa[0]) > 1e-9 || Math.Abs(abscissa[intervalCount] - geometry.Length) > 1e-6 * Math.Max(1.0, geometry.Length))
                throw new ArgumentException("The grid must run from 0 to the length of the path.", nameof(gridAbscissa));
            RefreshVerticalDepthGradient();
            // Interval lengths: Δs on a uniform grid (the value the stage 1 scheme uses everywhere), the point
            // differences otherwise; volumes and areas of the nominal cross-section
            for (int j = 0; j < intervalCount; j++)
            {
                intervalLength[j] = evenlySpaced ? gridSpacing : abscissa[j + 1] - abscissa[j];
                intervalArea[j] = area;
                nextIntervalArea[j] = area;
                intervalVolume[j] = area * intervalLength[j];
                nextIntervalVolume[j] = intervalVolume[j];
            }
            uniform = evenlySpaced;

            // Read-only views of the arrays for callers: they follow the arrays without copying them
            Abscissa = Array.AsReadOnly(abscissa);
            VerticalDepth = Array.AsReadOnly(verticalDepth);
            Pressure = Array.AsReadOnly(pressure);
            Velocity = Array.AsReadOnly(velocity);
            Density = Array.AsReadOnly(density);
            SoundSpeed = Array.AsReadOnly(soundSpeed);
            Temperature = Array.AsReadOnly(temperature);
            IntervalVolume = Array.AsReadOnly(intervalVolume);
            IntervalArea = Array.AsReadOnly(intervalArea);

            // A neutral initial state, atmospheric pressure and no flow, so that every property is defined
            // until SetState, InitializeAtRest or InitializeSteadyFlow sets the real one
            Array.Fill(pressure, HydraulicConventions.AtmosphericPressure);
            RefreshTemperature(0.0);
            RefreshProperties();
        }

        /// <summary>s_i = i·L/N, the last point exactly at L.</summary>
        private static double[] UniformAbscissa(ConduitGeometry geometry, int intervalCount)
        {
            ArgumentNullException.ThrowIfNull(geometry);
            if (intervalCount < 1)
                throw new ArgumentOutOfRangeException(nameof(intervalCount), "A conduit needs at least one interval.");
            double spacing = geometry.Length / intervalCount;
            var s = new double[intervalCount + 1];
            for (int i = 0; i <= intervalCount; i++)
                s[i] = i == intervalCount ? geometry.Length : i * spacing;
            return s;
        }

        /// <summary>Name of the branch.</summary>
        public string Name { get; }

        /// <summary>Nominal cross-section and path.</summary>
        public ConduitGeometry Geometry { get; }

        /// <summary>How friction enters the compatibility relations.</summary>
        public FrictionTreatment FrictionTreatment { get; }

        /// <summary>N, the number of intervals.</summary>
        public int IntervalCount => intervalCount;

        /// <summary>Δs = L/N [m]: the spacing of a uniform grid, the mean spacing otherwise.</summary>
        public double IntervalLength => gridSpacing;

        /// <summary>Nominal flow area A [m²], that of <see cref="Geometry"/>.</summary>
        public double Area => area;

        /// <summary>True when the grid points follow a moving pipe (stage 6).</summary>
        public bool FollowsPipe => frameVelocity != null;

        /// <summary>s at the grid points [m].</summary>
        public ReadOnlyCollection<double> Abscissa { get; }

        /// <summary>z at the grid points [m].</summary>
        public ReadOnlyCollection<double> VerticalDepth { get; }

        /// <summary>Absolute pressure at the grid points [Pa].</summary>
        public ReadOnlyCollection<double> Pressure { get; }

        /// <summary>
        /// Velocity at the grid points, positive towards increasing s [m/s]; relative to the pipe in a branch that
        /// follows it. At a point with two velocities, their mean.
        /// </summary>
        public ReadOnlyCollection<double> Velocity { get; }

        /// <summary>Density ρ(p, T) at the grid points [kg/m³].</summary>
        public ReadOnlyCollection<double> Density { get; }

        /// <summary>Sound speed at the grid points [m/s].</summary>
        public ReadOnlyCollection<double> SoundSpeed { get; }

        /// <summary>Temperature at the grid points [K].</summary>
        public ReadOnlyCollection<double> Temperature { get; }

        /// <summary>Fluid volume of each interval at the current level [m³].</summary>
        public ReadOnlyCollection<double> IntervalVolume { get; }

        /// <summary>Equivalent area V_j/Δs_j of each interval at the current level [m²].</summary>
        public ReadOnlyCollection<double> IntervalArea { get; }

        /// <summary>Velocity on the left (towards lower s) of a grid point [m/s].</summary>
        public double VelocityLeftAt(int index) => velocityLeft[index];

        /// <summary>Velocity on the right (towards higher s) of a grid point [m/s].</summary>
        public double VelocityRightAt(int index) => velocityRight[index];

        /// <summary>Volume of the vapour cavity at a grid point [m³].</summary>
        public double CavityAt(int index) => cavity[index];

        /// <summary>
        /// Mass of liquid in the conduit, M = Σ_j ½(ρ_j + ρ_j+1)·V_j (the trapezoidal rule, interval by interval,
        /// D2 section 5), less the liquid that vapour cavities displace, Σ ρ·V_cav [kg] (section 7 of the plan).
        /// </summary>
        public double Mass
        {
            get
            {
                double mass;
                if (uniform)
                {
                    // Trapezoidal quadrature of ρ along the conduit: half weights at the two ends, full weights inside
                    double sum = 0.5 * (density[0] + density[intervalCount]);
                    for (int i = 1; i < intervalCount; i++)
                        sum += density[i];
                    mass = sum * area * gridSpacing;
                }
                else
                {
                    // Interval by interval, with the fluid volume of each interval
                    mass = 0.0;
                    for (int j = 0; j < intervalCount; j++)
                        mass += 0.5 * (density[j] + density[j + 1]) * intervalVolume[j];
                }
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

        /// <summary>Fluid volume of the conduit at the current level, Σ V_j [m³].</summary>
        public double Volume
        {
            get
            {
                double sum = 0.0;
                for (int j = 0; j < intervalCount; j++)
                    sum += intervalVolume[j];
                return sum;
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
        public double InletMassRate => density[0] * intervalArea[0] * velocity[0];

        /// <summary>Mass rate through the outlet, ρ·A·u at s = L, positive towards increasing s [kg/s].</summary>
        public double OutletMassRate => density[intervalCount] * intervalArea[intervalCount - 1] * velocity[intervalCount];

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

        /// <summary>
        /// Largest time step at Courant number 1 [s]: Δs/max(|u| + c) on a uniform grid, the smallest
        /// Δs_j/max(|u| + c over the interval) otherwise.
        /// </summary>
        public double CourantLimitedTimeStep()
        {
            if (uniform)
                return gridSpacing / MaximumCharacteristicSpeed;
            // Interval by interval: the time a characteristic needs to cross it at the fastest speed on its two sides
            double step = double.PositiveInfinity;
            for (int j = 0; j < intervalCount; j++)
            {
                double speed = Math.Max(Math.Max(Math.Abs(velocityRight[j]), Math.Abs(velocity[j])) + soundSpeed[j],
                    Math.Max(Math.Abs(velocityLeft[j + 1]), Math.Abs(velocity[j + 1])) + soundSpeed[j + 1]);
                step = Math.Min(step, intervalLength[j] / speed);
            }
            return step;
        }

        /// <summary>Pressure at one end [Pa].</summary>
        public double EndPressure(FlowPathEnd end) => pressure[EndIndex(end)];

        /// <summary>Velocity at one end [m/s].</summary>
        public double EndVelocity(FlowPathEnd end) => velocity[EndIndex(end)];

        /// <summary>Flow area at one end, that of its interval, at the current level [m²].</summary>
        public double EndArea(FlowPathEnd end) => end == FlowPathEnd.Outlet ? intervalArea[intervalCount - 1] : intervalArea[0];

        /// <summary>Flow area at one end at the level being built, which the nodes use to balance the mass rates [m²].</summary>
        internal double EndStepArea(FlowPathEnd end) => end == FlowPathEnd.Outlet ? nextIntervalArea[intervalCount - 1] : nextIntervalArea[0];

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

        /// <summary>
        /// Sets the full state, two velocities and a cavity volume per point, for example when an event of stage 6
        /// moves the state of grid points from one branch to another. The cumulative boundary masses are reset.
        /// </summary>
        internal void SetFullState(ReadOnlySpan<double> pressures, ReadOnlySpan<double> left, ReadOnlySpan<double> right, ReadOnlySpan<double> cavities, double time)
        {
            int points = intervalCount + 1;
            if (pressures.Length != points || left.Length != points || right.Length != points || cavities.Length != points)
                throw new ArgumentException($"The state needs {points} values per variable.");
            for (int i = 0; i < points; i++)
            {
                if (!(pressures[i] > 0.0) || double.IsInfinity(pressures[i]) || !double.IsFinite(left[i]) || !double.IsFinite(right[i]))
                    throw new ArgumentOutOfRangeException(nameof(pressures), $"Branch '{Name}': the state at point {i} is not valid.");
                pressure[i] = pressures[i];
                // The ends carry one velocity: that of their only interval
                velocityLeft[i] = i == 0 ? right[i] : left[i];
                velocityRight[i] = i == intervalCount ? left[i] : right[i];
                velocity[i] = 0.5 * (velocityLeft[i] + velocityRight[i]);
                // Ends never hold a cavity
                cavity[i] = i > 0 && i < intervalCount ? Math.Max(cavities[i], 0.0) : 0.0;
            }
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
            SetSteadyVelocities(massRate, 0);
            CumulativeInletMass = 0.0;
            CumulativeOutletMass = 0.0;
        }

        /// <summary>
        /// Points <paramref name="first"/>…N carry the velocities of a steady mass rate with their pressures: one
        /// velocity ṁ/(ρA) on a uniform branch, ṁ/(ρA_L) and ṁ/(ρA_R) on the two sides otherwise. All liquid;
        /// properties refreshed.
        /// </summary>
        private void SetSteadyVelocities(double massRate, int first)
        {
            // Check the marched pressures, then set the velocity that carries the mass rate at each point,
            // u = ṁ/(ρA), with the local density: the velocity follows the density, the mass rate is constant
            for (int i = 0; i <= intervalCount; i++)
            {
                if (!(pressure[i] > 0.0) || double.IsInfinity(pressure[i]))
                    throw new InvalidOperationException($"Branch '{Name}': the steady pressure at s = {abscissa[i]:G6} m is {pressure[i]:G6} Pa, not a positive absolute pressure.");
                if (i < first)
                    continue;
                double rho = pvt.Density(pressure[i], temperature[i]);
                if (uniform)
                {
                    velocity[i] = massRate / (rho * area);
                    velocityLeft[i] = velocity[i];
                    velocityRight[i] = velocity[i];
                }
                else
                {
                    // Each side with the area of its interval; the ends with that of their only interval
                    velocityLeft[i] = massRate / (rho * intervalArea[Math.Max(i - 1, 0)]);
                    velocityRight[i] = massRate / (rho * intervalArea[Math.Min(i, intervalCount - 1)]);
                    velocity[i] = 0.5 * (velocityLeft[i] + velocityRight[i]);
                }
                cavity[i] = 0.0;
            }
            RefreshProperties();
        }

        /// <summary>
        /// Steady flow at a constant mass rate from grid point <paramref name="index"/>, whose state is kept, back
        /// to the inlet: the new part of a string branch that a new stand lengthens (stage 6 step 4).
        /// </summary>
        internal void MarchSteadyTowardsInlet(int index, double massRate, double time)
        {
            if (index < 0 || index > intervalCount)
                throw new ArgumentOutOfRangeException(nameof(index));
            RefreshTemperature(time);
            for (int j = index - 1; j >= 0; j--)
                pressure[j] = pressure[j + 1] + SteadyIncrement(pressure[j + 1], j, forward: false, massRate);
            // Points 0 … index − 1 take the steady velocities; the others keep theirs
            for (int i = 0; i < index; i++)
            {
                double rho = pvt.Density(pressure[i], temperature[i]);
                velocityLeft[i] = massRate / (rho * intervalArea[Math.Max(i - 1, 0)]);
                velocityRight[i] = massRate / (rho * intervalArea[Math.Min(i, intervalCount - 1)]);
                velocity[i] = 0.5 * (velocityLeft[i] + velocityRight[i]);
                cavity[i] = 0.0;
            }
            if (index > 0 && index < intervalCount)
            {
                // The joining point takes the steady velocity on its new side
                double rho = pvt.Density(pressure[index], temperature[index]);
                velocityLeft[index] = massRate / (rho * intervalArea[index - 1]);
                velocity[index] = 0.5 * (velocityLeft[index] + velocityRight[index]);
            }
            RefreshProperties();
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
        // Moving geometry (stage 6), set by the circulation system before each step
        // ------------------------------------------------------------------------------------------------

        /// <summary>
        /// Makes the branch follow a moving pipe: its grid points become material points of the pipe (D2
        /// section 1). Set their positions, velocities and accelerations with <see cref="SetNextFrame"/>, then
        /// apply them with <see cref="ApplyNextGeometry"/>.
        /// </summary>
        internal void EnableMovingFrame()
        {
            if (frameVelocity != null)
                return;
            int points = intervalCount + 1;
            frameVelocity = new double[points];
            frameAcceleration = new double[points];
            nextFrameVelocity = new double[points];
            nextFrameAcceleration = new double[points];
            nextAbscissa = new double[points];
            nextVerticalDepth = new double[points];
            frameForce = new double[points];
            Array.Copy(abscissa, nextAbscissa, points);
            Array.Copy(verticalDepth, nextVerticalDepth, points);
            uniform = false;
        }

        /// <summary>
        /// Position and motion of grid point <paramref name="index"/> at the new level, in a branch that follows
        /// the pipe: abscissa from the inlet, TVD, and the pipe velocity and acceleration towards +s.
        /// </summary>
        internal void SetNextFrame(int index, double pointAbscissa, double pointVerticalDepth, double pipeVelocity, double pipeAcceleration)
        {
            nextAbscissa![index] = pointAbscissa;
            nextVerticalDepth![index] = pointVerticalDepth;
            nextFrameVelocity![index] = pipeVelocity;
            nextFrameAcceleration![index] = pipeAcceleration;
            geometryChanged = true;
        }

        /// <summary>Fluid volume of interval <paramref name="interval"/> at the new level [m³].</summary>
        internal void SetNextIntervalVolume(int interval, double volume)
        {
            if (!(volume > 0.0) || double.IsInfinity(volume))
                throw new InvalidOperationException($"Branch '{Name}': the fluid volume of interval {interval} is {volume} m³.");
            if (volume != nextIntervalVolume[interval])
            {
                nextIntervalVolume[interval] = volume;
                volumeChanged = true;
                uniform = false;
            }
        }

        /// <summary>Starts a new list of interval pieces for the friction (wellbore grid).</summary>
        internal void BeginSegments()
        {
            segmentStart ??= new int[intervalCount + 1];
            segmentCount = 0;
            segmentInterval = 0;
            segmentStart[0] = 0;
            uniform = false;
        }

        /// <summary>Adds a piece to interval <paramref name="interval"/>; the intervals come in increasing order.</summary>
        internal void AddSegment(int interval, in FrictionSegment segment)
        {
            if (interval < segmentInterval || interval >= intervalCount)
                throw new ArgumentOutOfRangeException(nameof(interval), "The pieces must be added interval by interval, in order.");
            // Close the intervals before this one
            while (segmentInterval < interval)
                segmentStart![++segmentInterval] = segmentCount;
            if (segmentCount == segmentBuffer.Length)
                Array.Resize(ref segmentBuffer, Math.Max(16, 2 * segmentBuffer.Length));
            segmentBuffer[segmentCount++] = segment;
        }

        /// <summary>Closes the list of pieces: the intervals after the last one given have none.</summary>
        internal void EndSegments()
        {
            while (segmentInterval < intervalCount)
                segmentStart![++segmentInterval] = segmentCount;
        }

        /// <summary>
        /// Makes the geometry of the new level current without a time step (initial state, events) and
        /// re-evaluates temperature and properties at <paramref name="time"/>.
        /// </summary>
        internal void ApplyNextGeometry(double time)
        {
            CommitGeometry();
            RefreshTemperature(time);
            RefreshProperties();
        }

        // ------------------------------------------------------------------------------------------------
        // Time step, driven by HydraulicNetwork
        // ------------------------------------------------------------------------------------------------

        /// <summary>
        /// Interval sources of the step from the volumes of the two levels, s̄₁,j = −ρ̄_j^n·ΔV_j/(V_j^n+1·Δt), with
        /// the density at the old level and the volume at the new one (D2 section 2.8).
        /// </summary>
        internal void PrepareStep(double timeStep)
        {
            volumeSourcesActive = volumeChanged;
            if (!volumeChanged)
                return;
            for (int j = 0; j < intervalCount; j++)
            {
                double meanDensity = 0.5 * (density[j] + density[j + 1]);
                volumeSource[j] = -meanDensity * (nextIntervalVolume[j] - intervalVolume[j]) / (nextIntervalVolume[j] * timeStep);
                // The equivalent area of the new level, used by the interior points and the nodes
                nextIntervalArea[j] = nextIntervalVolume[j] / (nextAbscissa != null ? nextAbscissa[j + 1] - nextAbscissa[j] : intervalLength[j]);
            }
        }

        /// <summary>
        /// Characteristic constants of the new level: C⁺ at points 1…N, C⁻ at points 0…N−1. A characteristic
        /// whose foot lies in interval [j, j+1] sees the velocity on the right of point j and on the left of
        /// point j + 1, which differ at a vapour cavity or an area jump.
        /// </summary>
        internal void ComputeCharacteristics(double timeStep)
        {
            bool semiImplicit = FrictionTreatment == FrictionTreatment.SemiImplicit;
            bool moving = frameForce != null;

            // C⁺ family (speed u + c, travels towards +s): the characteristic reaching point p at the new level
            // left the interval [p−1, p] at the current level. Point 0 has no C⁺ from inside; the inlet node
            // supplies that information.
            for (int p = 1; p <= intervalCount; p++)
            {
                // n is the upstream neighbour of p for this family
                int n = p - 1;
                // θ = distance from p back to the foot, in units of Δs, for the speed u + c varying linearly over
                // the interval (throws if the step breaks the CFL condition)
                double theta = CharacteristicFoot.Locate(velocityLeft[p] + soundSpeed[p], velocityRight[n] + soundSpeed[n], intervalLength[n], timeStep);
                // State at the foot by linear interpolation between p and n: velocity, pressure, density, sound
                // speed and the thermal source s₁*
                double uFoot = CharacteristicFoot.Interpolate(velocityLeft[p], velocityRight[n], theta);
                double pFoot = CharacteristicFoot.Interpolate(pressure[p], pressure[n], theta);
                double rhoFoot = CharacteristicFoot.Interpolate(density[p], density[n], theta);
                double cFoot = CharacteristicFoot.Interpolate(soundSpeed[p], soundSpeed[n], theta);
                double thermalFoot = CharacteristicFoot.Interpolate(thermalSource[p], thermalSource[n], theta);
                // The volume source of the interval that holds the foot joins s₁* (stage 6)
                if (volumeSourcesActive)
                    thermalFoot += volumeSource[n];
                // Impedance Z_A = ρ_ref·c at the foot, frozen at the previous level
                double impedance = rhoFoot * cFoot;
                // Source terms of S⁺ (times ρ_ref): gravity as the well-balanced hydrostatic gradient H_j/Δs of
                // the interval the foot lies in, plus c·s₁* for the thermal term of note D1
                double sources = hydrostaticGradient[n] + cFoot * thermalFoot;
                // Inertial force of the pipe frame, −ρ·(a + w·∂v/∂s), in a branch that follows the pipe
                if (moving)
                    sources += CharacteristicFoot.Interpolate(frameForce![p], frameForce[n], theta);
                if (semiImplicit)
                {
                    // Friction linearised at the grid point: F_w(u) ≈ F_w(u⁰) + F_w'·(u − u⁰). The part with the
                    // new velocity, Δt·F_w'·u/ρ, moves to the left-hand side, which divides the relation by
                    // factor = 1 + Δt·F_w'/ρ; the rest stays among the sources.
                    double factor = 1.0 + timeStep * frictionDerivativeLeft[p] / rhoFoot;
                    sources -= frictionLeft[p] - frictionDerivativeLeft[p] * velocityLeft[p];
                    // Normalised C⁺ relation u_P = C⁺ − p_P·Y⁺, with C⁺ = (u_A + p_A/Z + Δt·S⁺)/factor
                    plusConstant[p] = (uFoot + pFoot / impedance + timeStep * sources / rhoFoot) / factor;
                    // and admittance Y⁺ = 1/(Z·factor)
                    plusAdmittance[p] = 1.0 / (impedance * factor);
                }
                else
                {
                    // Explicit friction: F_w of the previous level on both sides of the interval, interpolated at
                    // the foot like the rest
                    sources -= CharacteristicFoot.Interpolate(frictionLeft[p], frictionRight[n], theta);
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
                double theta = CharacteristicFoot.Locate(soundSpeed[p] - velocityRight[p], soundSpeed[n] - velocityLeft[n], intervalLength[p], timeStep);
                // State at the foot B by linear interpolation between p and n
                double uFoot = CharacteristicFoot.Interpolate(velocityRight[p], velocityLeft[n], theta);
                double pFoot = CharacteristicFoot.Interpolate(pressure[p], pressure[n], theta);
                double rhoFoot = CharacteristicFoot.Interpolate(density[p], density[n], theta);
                double cFoot = CharacteristicFoot.Interpolate(soundSpeed[p], soundSpeed[n], theta);
                double thermalFoot = CharacteristicFoot.Interpolate(thermalSource[p], thermalSource[n], theta);
                if (volumeSourcesActive)
                    thermalFoot += volumeSource[p];
                // Impedance Z_B = ρ_ref·c at the foot
                double impedance = rhoFoot * cFoot;
                // Sources of S⁻ (times ρ_ref): the same gravity of interval [p, p+1], and −c·s₁* (the thermal term
                // enters the two families with opposite signs)
                double sources = hydrostaticGradient[p] - cFoot * thermalFoot;
                if (moving)
                    sources += CharacteristicFoot.Interpolate(frameForce![p], frameForce[n], theta);
                if (semiImplicit)
                {
                    // Same linearisation of the friction as for C⁺, around the velocity on the right of p
                    double factor = 1.0 + timeStep * frictionDerivativeRight[p] / rhoFoot;
                    sources -= frictionRight[p] - frictionDerivativeRight[p] * velocityRight[p];
                    // Normalised C⁻ relation u_P = C⁻ + p_P·Y⁻, C⁻ = (u_B − p_B/Z + Δt·S⁻)/factor
                    minusConstant[p] = (uFoot - pFoot / impedance + timeStep * sources / rhoFoot) / factor;
                    minusAdmittance[p] = 1.0 / (impedance * factor);
                }
                else
                {
                    // Explicit friction interpolated at the foot
                    sources -= CharacteristicFoot.Interpolate(frictionRight[p], frictionLeft[n], theta);
                    // Normalised C⁻ relation u_P = C⁻ + p_P·Y⁻, C⁻ = u_B − p_B/Z + Δt·S⁻ (eq. 54 in compatibility form)
                    minusConstant[p] = uFoot - pFoot / impedance + timeStep * sources / rhoFoot;
                    minusAdmittance[p] = 1.0 / impedance;
                }
            }
        }

        /// <summary>
        /// Interior points 1…N−1 of the new level: p = (C⁺ − C⁻)/(Y⁺ + Y⁻), u = C⁺ − p·Y⁺, or the two-velocity
        /// form where the area jumps, with the discrete vapour cavity model where that pressure would fall below
        /// the vapour pressure.
        /// </summary>
        /// <remarks>
        /// <b>Discrete vapour cavity model</b> (Wylie and Streeter, Fluid Transients, ch. 8). A cavity is lumped
        /// at the grid point: the pressure there is the vapour pressure p_v, the two characteristics give the
        /// velocities on either side, u_left = C⁺ − p_v·Y⁺ and u_right = C⁻ + p_v·Y⁻, and the cavity volume
        /// follows the imbalance, dV/dt = A_R·u_right − A_L·u_left, integrated with equal weights on the two time
        /// levels. When V would turn negative the cavity collapses and the point is liquid again. This is what
        /// happens at the top of a string whose mud free-falls after the pumps stop. The liquid inventory is
        /// reduced by ρ·V.
        /// </remarks>
        /// <param name="timeStep">Δt [s].</param>
        internal void UpdateInterior(double timeStep)
        {
            for (int p = 1; p < intervalCount; p++)
            {
                // Areas on the two sides at the new level; equal on a uniform branch
                double areaLeft = nextIntervalArea[p - 1];
                double areaRight = nextIntervalArea[p];
                bool jump = !uniform && areaLeft != areaRight;
                // Intersection of the two relations u = C⁺ − p·Y⁺ and u = C⁻ + p·Y⁻ (equal areas), or of
                // A_L·(C⁺ − p·Y⁺) = A_R·(C⁻ + p·Y⁻) (continuous mass rate across an area jump): the liquid solution
                double newPressure = jump
                    ? (areaLeft * plusConstant[p] - areaRight * minusConstant[p]) / (areaLeft * plusAdmittance[p] + areaRight * minusAdmittance[p])
                    : (plusConstant[p] - minusConstant[p]) / (plusAdmittance[p] + minusAdmittance[p]);
                // A cavity exists at the point, or the liquid solution falls below the vapour pressure: the column
                // separates here
                if (cavity[p] > 0.0 || newPressure < VapourPressure)
                {
                    // At the vapour pressure each characteristic gives its own velocity: the fluid arriving from the
                    // left (C⁺) and the fluid leaving to the right (C⁻)
                    double left = plusConstant[p] - VapourPressure * plusAdmittance[p];
                    double right = minusConstant[p] + VapourPressure * minusAdmittance[p];
                    // The cavity grows by the outflow minus the inflow, A_R·u_right − A_L·u_left, averaged over the
                    // old and the new level (trapezoidal rule)
                    double volume = uniform
                        ? cavity[p] + 0.5 * timeStep * area * ((right - left) + (velocityRight[p] - velocityLeft[p]))
                        : cavity[p] + 0.5 * timeStep * ((areaRight * right - areaLeft * left) + (intervalArea[p] * velocityRight[p] - intervalArea[p - 1] * velocityLeft[p]));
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
                nextPressure[p] = newPressure;
                nextCavity[p] = 0.0;
                if (jump)
                {
                    // Liquid point at an area jump: each side takes the velocity of its characteristic, which keep
                    // ρ·A·u continuous across the point
                    double left = plusConstant[p] - newPressure * plusAdmittance[p];
                    double right = minusConstant[p] + newPressure * minusAdmittance[p];
                    nextVelocityLeft[p] = left;
                    nextVelocityRight[p] = right;
                    nextVelocity[p] = 0.5 * (left + right);
                    continue;
                }
                // Liquid point: the velocity from the C⁺ relation, the same on both sides, no cavity
                double newVelocity = plusConstant[p] - newPressure * plusAdmittance[p];
                nextVelocity[p] = newVelocity;
                nextVelocityLeft[p] = newVelocity;
                nextVelocityRight[p] = newVelocity;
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
            // And so does the geometry of the new level: volumes, areas and, in a moving pipe, positions
            CommitGeometry();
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

        /// <summary>The geometry of the new level becomes current: positions, interval lengths, volumes and areas.</summary>
        private void CommitGeometry()
        {
            if (geometryChanged && nextAbscissa != null)
            {
                // A branch that follows the pipe: its points have moved and its intervals have stretched
                Array.Copy(nextAbscissa, abscissa, abscissa.Length);
                Array.Copy(nextVerticalDepth!, verticalDepth, verticalDepth.Length);
                Array.Copy(nextFrameVelocity!, frameVelocity!, frameVelocity!.Length);
                Array.Copy(nextFrameAcceleration!, frameAcceleration!, frameAcceleration!.Length);
                for (int j = 0; j < intervalCount; j++)
                    intervalLength[j] = abscissa[j + 1] - abscissa[j];
                RefreshVerticalDepthGradient();
                geometryChanged = false;
            }
            if (volumeChanged || !uniform)
            {
                for (int j = 0; j < intervalCount; j++)
                {
                    intervalVolume[j] = nextIntervalVolume[j];
                    intervalArea[j] = intervalVolume[j] / intervalLength[j];
                    nextIntervalArea[j] = intervalArea[j];
                }
                volumeChanged = false;
            }
        }

        private void RefreshVerticalDepthGradient()
        {
            // dz/ds at each grid point by central differences, one-sided at the two ends; the thermal model
            // uses it to turn dT/dz into dT/ds
            for (int i = 0; i <= intervalCount; i++)
            {
                int lower = Math.Max(i - 1, 0), upper = Math.Min(i + 1, intervalCount);
                verticalDepthGradient[i] = (verticalDepth[upper] - verticalDepth[lower]) / (abscissa[upper] - abscissa[lower]);
            }
        }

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
                if (uniform)
                {
                    // One cross-section, one law: the same value on both sides of the point
                    double force = FrictionForce(velocity[i], state.Density, localRheology);
                    frictionLeft[i] = force;
                    frictionRight[i] = force;
                    if (semiImplicit)
                    {
                        // ∂F_w/∂u by a central difference of the friction law, with a step relative to |u| (and a
                        // floor, so that it stays defined at rest)
                        double delta = 1e-6 * (Math.Abs(velocity[i]) + 1e-3);
                        double derivative = (FrictionForce(velocity[i] + delta, state.Density, localRheology) - FrictionForce(velocity[i] - delta, state.Density, localRheology)) / (2.0 * delta);
                        frictionDerivativeLeft[i] = derivative;
                        frictionDerivativeRight[i] = derivative;
                    }
                }
                else
                {
                    // Each side with the law of its interval and its own velocity; an end has only one side
                    int leftInterval = Math.Max(i - 1, 0), rightInterval = Math.Min(i, intervalCount - 1);
                    frictionLeft[i] = IntervalForce(leftInterval, velocityLeft[i], state.Density, localRheology, monitor: true);
                    // The same interval law at the same velocity needs no second evaluation
                    frictionRight[i] = rightInterval == leftInterval && velocityRight[i] == velocityLeft[i]
                        ? frictionLeft[i]
                        : segmentStart == null && velocityRight[i] == velocityLeft[i]
                            ? frictionLeft[i]
                            : IntervalForce(rightInterval, velocityRight[i], state.Density, localRheology, monitor: true);
                    if (semiImplicit)
                    {
                        frictionDerivativeLeft[i] = IntervalForceDerivative(leftInterval, velocityLeft[i], state.Density, localRheology);
                        frictionDerivativeRight[i] = IntervalForceDerivative(rightInterval, velocityRight[i], state.Density, localRheology);
                    }
                }
                // s₁* = s₁ − (∂ρ/∂T)·DT/Dt; s₁ = 0 here (the interval volume sources are added at the foot). DT/Dt
                // follows the fluid with its absolute velocity, w + v in a branch that follows the pipe
                double absoluteVelocity = frameVelocity != null ? velocity[i] + frameVelocity[i] : velocity[i];
                thermalSource[i] = -state.DensityTemperatureDerivative * (temperatureTimeDerivative[i] + absoluteVelocity * temperatureAbscissaDerivative[i]);
            }
            if (frameForce != null)
            {
                // Inertial force of the pipe frame at each point, −ρ·(a + w·∂v/∂s), with ∂v/∂s by central
                // differences (one-sided at the ends); ∂v/∂s is constant along a lateral element of the mechanics
                for (int i = 0; i <= intervalCount; i++)
                {
                    int lower = Math.Max(i - 1, 0), upper = Math.Min(i + 1, intervalCount);
                    double strainRate = (frameVelocity![upper] - frameVelocity[lower]) / (abscissa[upper] - abscissa[lower]);
                    frameForce[i] = -density[i] * (frameAcceleration![i] + velocity[i] * strainRate);
                }
            }
            // Well-balanced gravity: the hydrostatic increment of each interval at the current pressure, divided by
            // its length, is the gravity source of every characteristic whose foot lies in that interval
            for (int j = 0; j < intervalCount; j++)
                hydrostaticGradient[j] = HydrostaticIncrement(pressure[j], j, forward: true) / (abscissa[j + 1] - abscissa[j]);
        }

        /// <summary>
        /// F_w = (τ_i·P_i + τ_o·P_o)/A + K_d·ρ·u|u|/2 [N/m³], positive when it drags the fluid towards −s
        /// (eq. 23, see <see cref="ConduitFriction"/>), for the nominal cross-section.
        /// </summary>
        private double FrictionForce(double bulkVelocity, double localDensity, IRheologyModel localRheology) =>
            ConduitFriction.Force(friction, Geometry, bulkVelocity, localDensity, localRheology);

        /// <summary>
        /// Friction force of interval j at the velocity u of its equivalent area [N/m³]: the nominal law, or the
        /// length-weighted mean of the pressure gradients of its pieces, each at the velocity ρA_j·u/(ρA_s) that
        /// carries the same mass rate through its own flow area (D2 section 2.9). The annular pieces carry the
        /// correction for the eccentricity and rotation of the string (stage 7).
        /// </summary>
        /// <param name="monitor">Records the inputs of the correction outside its fitted ranges: the evaluations of the
        /// friction itself, not those of its derivative or of the steady state.</param>
        private double IntervalForce(int interval, double intervalVelocity, double localDensity, IRheologyModel localRheology, bool monitor = false)
        {
            if (segmentStart == null || segmentStart[interval + 1] == segmentStart[interval])
                return FrictionForce(intervalVelocity, localDensity, localRheology);
            double sum = 0.0;
            double intervalFlowArea = intervalArea[interval];
            for (int k = segmentStart[interval]; k < segmentStart[interval + 1]; k++)
            {
                ref readonly FrictionSegment segment = ref segmentBuffer[k];
                IWallFrictionModel law = segment.CrossSection == FlowGeometry.Annulus && segment.InnerDiameter > 0.0 ? annulusFriction : pipeFriction;
                double segmentVelocity = intervalVelocity * intervalFlowArea / segment.FlowArea;
                sum += segment.Length * ConduitFriction.Force(segment, law, annularCorrection, segmentVelocity, localDensity, localRheology, out AnnularCorrection applied);
                if (monitor && applied.OutsideFittedRange != AnnularCorrectionRange.Within)
                    RecordCorrectionRange(interval, applied);
            }
            return sum / intervalLength[interval];
        }

        /// <summary>Records the inputs of a correction outside its fitted ranges, in interval j.</summary>
        private void RecordCorrectionRange(int interval, in AnnularCorrection applied)
        {
            for (int k = 0; k < AnnularCorrectionRanges.KindCount; k++)
            {
                AnnularCorrectionRange kind = AnnularCorrectionRanges.Kind(k);
                if ((applied.OutsideFittedRange & kind) == 0)
                    continue;
                double value = applied.ValueOf(kind);
                if ((correctionRangesSeen & kind) == 0)
                {
                    correctionRangesSeen |= kind;
                    correctionMinimum[k] = value;
                    correctionMaximum[k] = value;
                    correctionFirstInterval[k] = interval;
                    correctionLastInterval[k] = interval;
                    continue;
                }
                correctionMinimum[k] = Math.Min(correctionMinimum[k], value);
                correctionMaximum[k] = Math.Max(correctionMaximum[k], value);
                correctionFirstInterval[k] = Math.Min(correctionFirstInterval[k], interval);
                correctionLastInterval[k] = Math.Max(correctionLastInterval[k], interval);
            }
        }

        /// <summary>
        /// Adds to <paramref name="samples"/> the inputs of the annular correction that lay outside its fitted ranges
        /// since the last call, one sample per kind, and clears the record.
        /// </summary>
        internal void TakeCorrectionRanges(List<AnnularCorrectionRangeSample> samples)
        {
            if (correctionRangesSeen == AnnularCorrectionRange.Within)
                return;
            for (int k = 0; k < AnnularCorrectionRanges.KindCount; k++)
            {
                AnnularCorrectionRange kind = AnnularCorrectionRanges.Kind(k);
                if ((correctionRangesSeen & kind) != 0)
                    samples.Add(new AnnularCorrectionRangeSample(kind, correctionMinimum[k], correctionMaximum[k], correctionFirstInterval[k], correctionLastInterval[k]));
            }
            correctionRangesSeen = AnnularCorrectionRange.Within;
        }

        /// <summary>∂F_w/∂u of interval j by a central difference, as for the uniform branch.</summary>
        private double IntervalForceDerivative(int interval, double intervalVelocity, double localDensity, IRheologyModel localRheology)
        {
            double delta = 1e-6 * (Math.Abs(intervalVelocity) + 1e-3);
            return (IntervalForce(interval, intervalVelocity + delta, localDensity, localRheology) - IntervalForce(interval, intervalVelocity - delta, localDensity, localRheology)) / (2.0 * delta);
        }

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
                return uniform
                    ? rho * gravity - FrictionForce(massRate / (rho * area), rho, rheology.At(p, t))
                    : rho * gravity - IntervalForce(interval, massRate / (rho * intervalArea[interval]), rho, rheology.At(p, t));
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
            if (!(s > abscissa[0]))
                return values[0];
            if (!(s < abscissa[intervalCount]))
                return values[intervalCount];
            int j;
            if (uniform)
            {
                // Interval j containing s: the estimate s/Δs, corrected by a step either way for round-off
                j = Math.Min((int)(s / gridSpacing), intervalCount - 1);
                while (j > 0 && s < abscissa[j])
                    j--;
                while (j < intervalCount - 1 && s > abscissa[j + 1])
                    j++;
            }
            else
            {
                // Non-uniform grid: bisection for the interval that contains s
                j = Array.BinarySearch(abscissa, s);
                j = j >= 0 ? Math.Min(j, intervalCount - 1) : Math.Min(~j - 1, intervalCount - 1);
                j = Math.Max(j, 0);
            }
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
