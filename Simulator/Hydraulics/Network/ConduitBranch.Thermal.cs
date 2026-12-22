using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// The transient temperature of a conduit (stage 12 of the integration plan, derivation note D5), driven by the
    /// network's <see cref="ThermalTransport"/>. Without <see cref="SubModels.HydraulicSubModels.HeatTransfer"/> none of
    /// this runs and the temperature is the prescribed field of the thermal model.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Energy equation.</b> ρc_p·DT/Dt = βT·Dp/Dt + Φ + q (D5 eq. 2.4), with β = −(∂ρ/∂T)/ρ the expansivity, Φ = F_w·u
    /// the heat of wall friction per unit volume and q the heat the walls give per unit volume. Each grid point i
    /// represents the half intervals on its two sides (its dual cell, of length ℓ_i and fluid volume V_i); the heat the
    /// walls give it over a step is gathered in <c>heatInput</c> [W].
    /// </para>
    /// <para>
    /// <b>Advection.</b> Finite volumes on the dual cells, explicit: the mass rate through each face (the interval midpoints
    /// and the two ends, in the frame of the grid) carries the temperature of the face, which the upwind side reconstructs
    /// with Koren's limiter, T_f = T_U + ½·φ(r)·(1 − C)·(T_D − T_U) with r = (T_U − T_UU)/(T_D − T_U): third order where the
    /// temperature is smooth, total-variation diminishing at a front (no new extremum). A face at an end takes the
    /// temperature of the node when the fluid enters there and that of the end point when it leaves. The update is the
    /// conservative one written with the mass balance of the cell, m_i·ΔT_i = Δt·Σ ṁ_f·(T_f − T_i) over the faces, oriented
    /// into the cell, plus Δt times the sources, DT/Dt = R_i. A uniform temperature stays uniform, and the heat of the fluid
    /// is conserved but for the mass residual of the hydraulic step times the temperature. At the Courant numbers of the
    /// flow on the grid of the pressure waves (|u|·Δt/Δs ≈ |u|/c ≈ 10⁻³) a semi-Lagrangian step loses heat at the half
    /// cells of the ends, and one with monotone cubic interpolation does not move a front at all (the slope at the foot of
    /// a front is zero, so the value moves by the square of the Courant number).
    /// </para>
    /// <para>
    /// <b>Coupling to the pressure.</b> The thermal term s₁* = −(∂ρ/∂T)·DT/Dt of the compatibility relations (note D1) takes
    /// DT/Dt = (T_i^n+1 − T_i^n)/Δt + u_i·∂T/∂s, the change at the point over the step plus the advection with the centred
    /// gradient at mid-step, the form the prescribed temperature uses. It is R_i where the temperature is smooth; at a front
    /// it keeps the mass balance of the hydraulic step consistent with the temperature the finite volumes carry, which
    /// R_i alone does not (the change of the density at a point would then follow two different advections). Dp/Dt is that
    /// of the previous step, (p_i^n+1 − p^n at the foot of the path line)/Δt, so the pressure work lags by one step (D5
    /// section 2.4): the sound speed of the scheme stays the isothermal one, and the pressure work makes the waves
    /// isentropic within a few steps.
    /// </para>
    /// <para>
    /// <b>Walls.</b> A point of the annulus or of the open hole can hold the rock around it (a <see cref="FormationColumn"/>)
    /// and the string conduit inside it at the same MD (its partner). The heat between the two fluids crosses the films on
    /// both sides of the pipe and the pipe wall, which stores no heat: q' = (T_s − T_a)/R' per unit length with
    /// R' = 1/(h_b·π·D_i) + ln(D_o/D_i)/(2π·k_w) + 1/(h_p·π·D_o). It is evaluated at the annulus point, with the string
    /// temperature interpolated linearly at the partner abscissa, and given to the two string points with the same
    /// weights, so that what the annulus gains the string loses exactly.
    /// </para>
    /// </remarks>
    public sealed partial class ConduitBranch
    {
        // Settings of the transient temperature; null when the temperature is prescribed
        private HeatTransferSettings? heatTransfer;
        // False until the first thermal step (or a temperature set from outside): the thermal model sets the temperature
        // until then, so that the start follows the geometry of the initial state
        private bool temperatureIsState;
        // Per grid point: DT/Dt of the last thermal step for s₁* [K/s], c_p [J/(kg·K)], heat from the walls over the step [W],
        // Dp/Dt of the last step [Pa/s], the pressure at the foot of the path line [Pa], the new temperature [K]
        private double[]? materialRate;
        private double[]? heatCapacity;
        private double[]? heatInput;
        private double[]? pressureRate;
        private double[]? footPressure;
        private double[]? nextTemperature;
        // Per face of the dual cells (the inlet end, the interval midpoints, the outlet end): mass rate towards increasing s
        // [kg/s] and the temperature it carries [K]
        private double[]? faceMassRate;
        private double[]? faceTemperature;
        // Film coefficients [W/(m²·K)]: in a pipe on its bore (outer); in an annulus on the string (inner) and the hole
        // (outer). Refreshed every HeatTransferSettings.FilmCoefficientInterval
        private double[]? filmInner;
        private double[]? filmOuter;
        private double filmTime = double.NaN;
        // True when an annulus exchanges heat with this conduit
        private bool isHeatPartner;
        // Walls of an annulus or open-hole point (null when the branch has none): hole diameter (0 without rock), the rock,
        // the string conduit inside and the abscissa there, the pipe diameters
        private double[]? holeDiameter;
        private FormationColumn?[]? formation;
        private ConduitBranch?[]? partner;
        private double[]? partnerAbscissa;
        private double[]? pipeInnerDiameter;
        private double[]? pipeOuterDiameter;

        /// <summary>Allocates the arrays of the thermal step (constructor).</summary>
        private void AllocateThermal(HeatTransferSettings settings, int points)
        {
            settings.Validate();
            heatTransfer = settings;
            materialRate = new double[points];
            heatCapacity = new double[points];
            heatInput = new double[points];
            pressureRate = new double[points];
            footPressure = new double[points];
            nextTemperature = new double[points];
            faceMassRate = new double[points + 1];
            faceTemperature = new double[points + 1];
            filmInner = new double[points];
            filmOuter = new double[points];
        }

        /// <summary>True when the temperature is a state of the branch, carried with the flow (stage 12).</summary>
        public bool HasTransientTemperature => heatTransfer != null;

        /// <summary>The settings of the transient temperature; null when the temperature is prescribed.</summary>
        internal HeatTransferSettings? HeatTransfer => heatTransfer;

        /// <summary>The equation of state of the drilling fluid (fluid 0).</summary>
        internal ILiquidPvtModel FluidPvt => pvt;

        /// <summary>Temperature at an abscissa, by linear interpolation between grid points [K].</summary>
        public double TemperatureAt(double s) => InterpolateAt(temperature, s);

        /// <summary>Temperature at the midpoint of each interval: the mean of its two ends, once the temperature is a state.</summary>
        private void RefreshMidTemperature()
        {
            for (int j = 0; j < intervalCount; j++)
                midTemperature[j] = 0.5 * (temperature[j] + temperature[j + 1]);
        }

        /// <summary>
        /// Sets the temperature at the grid points of a branch with a transient temperature [K], for example a profile of an
        /// earlier run; it is a state from then on, which the thermal model no longer sets.
        /// </summary>
        public void SetTemperatureProfile(IReadOnlyList<double> temperatures)
        {
            ArgumentNullException.ThrowIfNull(temperatures);
            if (heatTransfer == null)
                throw new InvalidOperationException($"Branch '{Name}' has a prescribed temperature: set HydraulicSubModels.HeatTransfer for a transient one.");
            if (temperatures.Count != intervalCount + 1)
                throw new ArgumentException($"The profile needs {intervalCount + 1} temperatures.", nameof(temperatures));
            var values = new double[temperatures.Count];
            for (int i = 0; i < values.Length; i++)
                values[i] = temperatures[i];
            SetTemperatureState(values);
        }

        /// <summary>Sets the temperature state at the grid points and refreshes the properties [K].</summary>
        internal void SetTemperatureState(ReadOnlySpan<double> temperatures)
        {
            for (int i = 0; i <= intervalCount; i++)
            {
                if (!(temperatures[i] > 0.0) || double.IsInfinity(temperatures[i]))
                    throw new ArgumentOutOfRangeException(nameof(temperatures), $"Branch '{Name}': the temperature at point {i} is not a positive absolute temperature.");
                temperature[i] = temperatures[i];
            }
            temperatureIsState = true;
            RefreshMidTemperature();
            RefreshProperties();
        }

        // ------------------------------------------------------------------------------------------------
        // Walls: the rock around an annulus or open-hole point and the string conduit inside it
        // ------------------------------------------------------------------------------------------------

        /// <summary>
        /// The walls of grid point <paramref name="point"/> of an annulus or an open hole: the hole and the rock around it,
        /// and the string conduit inside at the same MD (null where there is none, below the bit or along a lumped item).
        /// </summary>
        /// <param name="point">Grid point.</param>
        /// <param name="hole">Hole (or casing) diameter [m]; 0 for no rock.</param>
        /// <param name="undisturbedTemperature">Temperature of the rock far from the hole [K].</param>
        /// <param name="partnerBranch">The string conduit inside, or null.</param>
        /// <param name="abscissaInPartner">Abscissa of the MD in the string conduit [m].</param>
        /// <param name="innerDiameter">Pipe bore [m].</param>
        /// <param name="outerDiameter">Pipe outer diameter [m]; 0 without string.</param>
        internal void SetWall(int point, double hole, double undisturbedTemperature, ConduitBranch? partnerBranch, double abscissaInPartner, double innerDiameter, double outerDiameter)
        {
            HeatTransferSettings settings = heatTransfer ?? throw new InvalidOperationException($"Branch '{Name}' has a prescribed temperature.");
            int points = intervalCount + 1;
            if (holeDiameter == null)
            {
                holeDiameter = new double[points];
                formation = new FormationColumn?[points];
                partner = new ConduitBranch?[points];
                partnerAbscissa = new double[points];
                pipeInnerDiameter = new double[points];
                pipeOuterDiameter = new double[points];
                filmTime = double.NaN;
            }
            if (hole > 0.0)
            {
                // A new column, or a new one where the hole changed size; an existing one keeps its temperatures
                FormationColumn? column = formation![point];
                if (column == null || Math.Abs(column.WallRadius - 0.5 * hole) > 1e-9)
                    formation[point] = new FormationColumn(0.5 * hole, settings.Formation, undisturbedTemperature);
            }
            else
            {
                formation![point] = null;
            }
            holeDiameter[point] = hole;
            bool exchanges = partnerBranch != null && innerDiameter > 0.0 && outerDiameter > innerDiameter;
            partner![point] = exchanges ? partnerBranch : null;
            partnerAbscissa![point] = abscissaInPartner;
            pipeInnerDiameter![point] = innerDiameter;
            pipeOuterDiameter![point] = outerDiameter;
            if (exchanges && !partnerBranch!.isHeatPartner)
            {
                partnerBranch.isHeatPartner = true;
                partnerBranch.filmTime = double.NaN;
            }
        }

        /// <summary>The rock around grid point <paramref name="point"/>, or null.</summary>
        internal FormationColumn? FormationAt(int point) => formation?[point];

        /// <summary>Heat content of the rock along the branch, Σ ℓ_i·Σ C_k·T_k [J].</summary>
        internal double FormationHeatContent
        {
            get
            {
                if (formation == null)
                    return 0.0;
                double sum = 0.0;
                for (int i = 0; i <= intervalCount; i++)
                {
                    if (formation[i] is FormationColumn column)
                        sum += column.HeatContent * DualLength(i);
                }
                return sum;
            }
        }

        /// <summary>Heat content of the fluid of the branch relative to 0 K, Σ ρ_i·V_i·c_p,i·T_i over the dual cells [J].</summary>
        internal double FluidHeatContent
        {
            get
            {
                double sum = 0.0;
                for (int i = 0; i <= intervalCount; i++)
                    sum += density[i] * DualVolume(i) * SpecificHeatCapacityAt(i) * temperature[i];
                return sum;
            }
        }

        /// <summary>c_p at an end at the last thermal step [J/(kg·K)].</summary>
        internal double EndHeatCapacity(FlowPathEnd end) => SpecificHeatCapacityAt(EndIndex(end));

        /// <summary>Length of the dual cell of point i: the halves of the intervals on its two sides [m].</summary>
        private double DualLength(int i) =>
            0.5 * ((i > 0 ? abscissa[i] - abscissa[i - 1] : 0.0) + (i < intervalCount ? abscissa[i + 1] - abscissa[i] : 0.0));

        /// <summary>Fluid volume of the dual cell of point i [m³].</summary>
        private double DualVolume(int i) =>
            0.5 * ((i > 0 ? intervalVolume[i - 1] : 0.0) + (i < intervalCount ? intervalVolume[i] : 0.0));

        /// <summary>c_p of the fluid at point i: its own fluid's, or the mass-weighted mean of a mixture [J/(kg·K)].</summary>
        private double SpecificHeatCapacityAt(int i)
        {
            HeatTransferSettings settings = heatTransfer!;
            if (fluids == null)
                return settings.Fluid.SpecificHeatCapacity(temperature[i]);
            int fluid = pointFluid![i];
            return fluid >= 0
                ? (fluids.Fluids[fluid].ThermalProperties ?? settings.Fluid).SpecificHeatCapacity(temperature[i])
                : fluids.SpecificHeatCapacity(temperature[i], pointComposition.AsSpan(i * fluidCount, fluidCount), settings.Fluid);
        }

        /// <summary>k of the fluid at point i [W/(m·K)].</summary>
        private double ThermalConductivityAt(int i)
        {
            HeatTransferSettings settings = heatTransfer!;
            if (fluids == null)
                return settings.Fluid.ThermalConductivity(temperature[i]);
            int fluid = pointFluid![i];
            return fluid >= 0
                ? (fluids.Fluids[fluid].ThermalProperties ?? settings.Fluid).ThermalConductivity(temperature[i])
                : fluids.ThermalConductivity(pressure[i], temperature[i], pointComposition.AsSpan(i * fluidCount, fluidCount), settings.Fluid);
        }

        /// <summary>Rheology at point i, for the film coefficients: its fluid's, or the drilling fluid's for a mixture.</summary>
        private IRheologyModel PointRheology(int i)
        {
            int fluid = pointFluid == null ? 0 : Math.Max(pointFluid[i], 0);
            return (fluids == null ? rheology : fluids.Rheology(fluid)).At(pressure[i], temperature[i]);
        }

        /// <summary>Film coefficients at the points that exchange heat with a wall.</summary>
        private void RefreshFilms()
        {
            IConvectiveHeatTransferModel convection = heatTransfer!.Convection;
            for (int i = 0; i <= intervalCount; i++)
            {
                bool hasRock = holeDiameter != null && holeDiameter[i] > 0.0;
                bool hasPipe = holeDiameter != null && pipeOuterDiameter![i] > 0.0;
                if (!hasRock && !hasPipe && !isHeatPartner)
                    continue;
                // An annulus point around the string; an open hole (no string) or the bore of a string conduit as a pipe
                double outer = holeDiameter != null && holeDiameter[i] > 0.0 ? holeDiameter[i] : Geometry.OuterDiameter;
                double inner = hasPipe ? Math.Min(pipeOuterDiameter![i], 0.98 * outer) : 0.0;
                var context = new ConvectionContext
                {
                    Geometry = inner > 0.0 ? FlowGeometry.Annulus : FlowGeometry.Pipe,
                    BulkVelocity = velocity[i],
                    Density = density[i],
                    OuterDiameter = outer,
                    InnerDiameter = inner,
                    Rheology = PointRheology(i),
                    SpecificHeatCapacity = SpecificHeatCapacityAt(i),
                    ThermalConductivity = ThermalConductivityAt(i)
                };
                (filmInner![i], filmOuter![i]) = convection.FilmCoefficients(context);
            }
        }

        /// <summary>Film coefficient on the bore at an abscissa of a string conduit [W/(m²·K)].</summary>
        private double BoreFilmAt(double s) => InterpolateAt(filmOuter!, s);

        /// <summary>Gives heat to the two grid points around an abscissa, with the weights of linear interpolation [W].</summary>
        private void AddHeatAt(double s, double heat)
        {
            if (!(s > abscissa[0]))
            {
                heatInput![0] += heat;
                return;
            }
            if (!(s < abscissa[intervalCount]))
            {
                heatInput![intervalCount] += heat;
                return;
            }
            int j = Array.BinarySearch(abscissa, s);
            j = j >= 0 ? Math.Min(j, intervalCount - 1) : Math.Min(~j - 1, intervalCount - 1);
            j = Math.Max(j, 0);
            double fraction = (s - abscissa[j]) / (abscissa[j + 1] - abscissa[j]);
            heatInput![j] += (1.0 - fraction) * heat;
            heatInput[j + 1] += fraction * heat;
        }

        // ------------------------------------------------------------------------------------------------
        // Thermal step, driven by ThermalTransport before the hydraulic step
        // ------------------------------------------------------------------------------------------------

        /// <summary>
        /// First part of the thermal step: c_p at the points, the film coefficients when they are due, and the rock, advanced
        /// implicitly with the fluid at the current temperature, which gives the heat the fluid receives from it.
        /// </summary>
        internal void BeginThermalStep(double timeStep, double time, NetworkHeatBalance balance)
        {
            HeatTransferSettings settings = heatTransfer!;
            temperatureIsState = true;
            for (int i = 0; i <= intervalCount; i++)
            {
                heatCapacity![i] = SpecificHeatCapacityAt(i);
                heatInput![i] = 0.0;
            }
            if ((holeDiameter != null || isHeatPartner) && (double.IsNaN(filmTime) || time - filmTime >= settings.FilmCoefficientInterval * (1.0 - 1e-12)))
            {
                RefreshFilms();
                filmTime = time;
            }
            if (formation == null)
                return;
            bool fixedWall = settings.Formation.Exchange == FormationHeatExchange.FixedWallTemperature;
            for (int i = 0; i <= intervalCount; i++)
            {
                if (formation[i] is not FormationColumn column)
                    continue;
                double length = DualLength(i);
                if (fixedWall)
                {
                    double flux = column.FixedWallFlux(temperature[i], filmOuter![i]);
                    heatInput![i] += flux * length;
                    balance.RockOuterHeat += flux * length * timeStep;
                }
                else
                {
                    heatInput![i] += column.Step(temperature[i], filmOuter![i], timeStep) * length;
                    balance.RockOuterHeat += column.LastOuterHeat * length;
                }
            }
        }

        /// <summary>Second part: the heat between this annulus and the string conduits inside it.</summary>
        internal void ExchangeWithPartners()
        {
            if (partner == null)
                return;
            double wallTerm = 1.0 / (2.0 * Math.PI * heatTransfer!.PipeWallConductivity);
            for (int i = 0; i <= intervalCount; i++)
            {
                if (partner[i] is not ConduitBranch pipe)
                    continue;
                double bore = pipeInnerDiameter![i], outer = pipeOuterDiameter![i];
                double s = partnerAbscissa![i];
                // R' per unit length: the film on the bore, the steel, the film on the outer surface
                double resistance = 1.0 / (pipe.BoreFilmAt(s) * Math.PI * bore) + Math.Log(outer / bore) * wallTerm + 1.0 / (filmInner![i] * Math.PI * outer);
                double heat = (pipe.TemperatureAt(s) - temperature[i]) / resistance * DualLength(i);
                heatInput![i] += heat;
                pipe.AddHeatAt(s, -heat);
            }
        }

        /// <summary>
        /// Third part: the new temperature at every point, from the fluxes through the faces of its dual cell and the rate of
        /// the sources, and the thermal term of the compatibility relations of the hydraulic step that follows.
        /// </summary>
        /// <param name="timeStep">Δt [s].</param>
        /// <param name="inletTemperature">Temperature of what enters through the inlet [K]: that of the inlet node.</param>
        /// <param name="outletTemperature">Temperature of what enters through the outlet [K].</param>
        /// <param name="balance">Counters of the heat balance.</param>
        internal void AdvanceTemperature(double timeStep, double inletTemperature, double outletTemperature, NetworkHeatBalance balance)
        {
            HeatTransferSettings settings = heatTransfer!;
            bool dissipation = settings.ViscousDissipation;
            bool work = settings.PressureWork;
            int n = intervalCount;
            if (!(inletTemperature > 0.0))
                inletTemperature = temperature[0];
            if (!(outletTemperature > 0.0))
                outletTemperature = temperature[n];

            // Mass rates through the faces, towards increasing s: face k is the left face of the dual cell of point k, face
            // n + 1 the outlet end
            double[] flux = faceMassRate!;
            double[] face = faceTemperature!;
            flux[0] = InletMassRate;
            for (int j = 0; j < n; j++)
                flux[j + 1] = 0.5 * (density[j] * velocityRight[j] + density[j + 1] * velocityLeft[j + 1]) * intervalArea[j];
            flux[n + 1] = OutletMassRate;
            // Temperatures they carry: the node's fluid entering at an end, the end point's leaving, the upwind
            // reconstruction inside
            face[0] = flux[0] > 0.0 ? inletTemperature : temperature[0];
            face[n + 1] = flux[n + 1] < 0.0 ? outletTemperature : temperature[n];
            for (int k = 1; k <= n; k++)
            {
                if (flux[k] > 0.0)
                {
                    double farUpwind = k >= 2 ? temperature[k - 2] : face[0];
                    face[k] = FaceTemperature(farUpwind, temperature[k - 1], temperature[k], flux[k] * timeStep / (density[k - 1] * DualVolume(k - 1)));
                }
                else if (flux[k] < 0.0)
                {
                    double farUpwind = k + 1 <= n ? temperature[k + 1] : face[n + 1];
                    face[k] = FaceTemperature(farUpwind, temperature[k], temperature[k - 1], -flux[k] * timeStep / (density[k] * DualVolume(k)));
                }
                else
                {
                    face[k] = 0.5 * (temperature[k - 1] + temperature[k]);
                }
            }

            double dissipated = 0.0, compression = 0.0;
            for (int i = 0; i <= n; i++)
            {
                double rho = density[i];
                double volume = DualVolume(i);
                double mass = rho * volume;
                // Sources per unit volume: the heat of friction, F_w·u on each side, and the pressure work βT·Dp/Dt
                double friction = dissipation ? 0.5 * (frictionLeft[i] * velocityLeft[i] + frictionRight[i] * velocityRight[i]) : 0.0;
                // The yield force of the interval on each side, which those leave out
                if (dissipation && hasYield)
                    friction += 0.5 * (CurrentYieldReaction(Math.Max(i - 1, 0)) * velocityLeft[i] + CurrentYieldReaction(Math.Min(i, n - 1)) * velocityRight[i]);
                double compressionRate = work ? -densityTemperatureDerivative[i] * temperature[i] / rho * pressureRate![i] : 0.0;
                dissipated += friction * volume;
                compression += compressionRate * volume;
                double rate = (heatInput![i] / mass + (friction + compressionRate) / rho) / heatCapacity![i];
                // What the faces bring, written with the mass balance of the cell: Σ ṁ·(T_f − T_i) into the cell
                double advection = (flux[i] * (face[i] - temperature[i]) - flux[i + 1] * (face[i + 1] - temperature[i])) / mass;
                nextTemperature![i] = temperature[i] + timeStep * (advection + rate);
                footPressure![i] = FootPressure(i, timeStep);
            }
            balance.DissipatedHeat += dissipated * timeStep;
            balance.CompressionHeat += compression * timeStep;
            // DT/Dt for the hydraulic step: the change at the point plus the advection with the centred gradient at mid-step
            for (int i = 0; i <= n; i++)
                materialRate![i] = (nextTemperature![i] - temperature[i]) / timeStep + velocity[i] * 0.5 * (Gradient(temperature, i) + Gradient(nextTemperature, i));
            // The new temperature becomes current: the hydraulic step evaluates the end densities with it, and its
            // compatibility relations carry DT/Dt through s₁*
            Array.Copy(nextTemperature!, temperature, temperature.Length);
            RefreshMidTemperature();
            for (int i = 0; i <= n; i++)
                thermalSource[i] = -densityTemperatureDerivative[i] * materialRate![i];
        }

        /// <summary>
        /// Temperature a face carries, reconstructed from its upwind side: T_U + ½·φ(r)·(1 − C)·(T_D − T_U) with Koren's
        /// limiter φ(r) = max(0, min(2r, (1 + 2r)/3, 2)) and r = (T_U − T_UU)/(T_D − T_U).
        /// </summary>
        /// <param name="farUpwind">T_UU, beyond the upwind point.</param>
        /// <param name="upwind">T_U.</param>
        /// <param name="downwind">T_D.</param>
        /// <param name="courant">Mass through the face over the step over the mass of the upwind cell.</param>
        private static double FaceTemperature(double farUpwind, double upwind, double downwind, double courant)
        {
            double jump = downwind - upwind;
            if (jump == 0.0)
                return upwind;
            double r = (upwind - farUpwind) / jump;
            double limiter = Math.Max(0.0, Math.Min(Math.Min(2.0 * r, (1.0 + 2.0 * r) / 3.0), 2.0));
            return upwind + 0.5 * limiter * (1.0 - Math.Min(courant, 1.0)) * jump;
        }

        /// <summary>Gradient of a field at point i along the branch: centred inside, one-sided at an end [1/m].</summary>
        private double Gradient(double[] values, int i)
        {
            int lower = Math.Max(i - 1, 0), upper = Math.Min(i + 1, intervalCount);
            return (values[upper] - values[lower]) / (abscissa[upper] - abscissa[lower]);
        }

        /// <summary>Pressure at the current level at the foot of the path line of point i, s_i − u_i·Δt in the frame of the grid [Pa].</summary>
        private double FootPressure(int i, double timeStep)
        {
            double target = abscissa[i] - velocity[i] * timeStep;
            int n = intervalCount;
            int j = i;
            while (j > 0 && target < abscissa[j])
                j--;
            while (j < n - 1 && target > abscissa[j + 1])
                j++;
            j = Math.Min(j, n - 1);
            // Linear in the interval, extended linearly beyond an end
            double theta = (target - abscissa[j]) / (abscissa[j + 1] - abscissa[j]);
            return pressure[j] + theta * (pressure[j + 1] - pressure[j]);
        }

        /// <summary>After the hydraulic step: Dp/Dt along the path lines, for the pressure work of the next step.</summary>
        internal void EndThermalStep(double timeStep)
        {
            for (int i = 0; i <= intervalCount; i++)
                pressureRate![i] = (pressure[i] - footPressure![i]) / timeStep;
        }
    }
}
