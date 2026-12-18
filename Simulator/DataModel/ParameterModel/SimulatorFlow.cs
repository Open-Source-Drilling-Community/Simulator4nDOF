using MathNet.Numerics.LinearAlgebra;
using NORCE.Drilling.Simulator4nDOF.Simulator.NumericalIntegrationMethods;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using static NORCE.Drilling.Simulator4nDOF.Simulator.Utilities;
using NORCE.Drilling.Simulator4nDOF.ModelShared;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel
{
    /// <summary>
    /// Manages drilling-fluid flow state along the drill string and annulus, including
    /// PVT-based pressure/density/temperature profiles and buoyancy forces.
    /// Several calculations are documented in: ../AuxiliarDevFiles/PVT_Pressure_Equation.wxmx
    /// Temperatures are in kelvin, pressures are absolute.
    /// </summary>
    public class SimulatorFlow
    {
        // -------------------------------------------------------------------------
        // Public state vectors — one value per lumped cell node
        // -------------------------------------------------------------------------

        /// <summary>Pressure profile inside the drill string at each lumped-cell node [Pa].</summary>
        public Vector<double> StringPressure;

        /// <summary>Fluid mass density inside the drill string at each lumped-cell node [kg/m³].</summary>
        public Vector<double> StringDensity;

        /// <summary>Fluid temperature inside the drill string at each lumped-cell node [K].</summary>
        public Vector<double> StringTemperature;

        /// <summary>Hydrostatic (static) pressure contribution of the drill-string fluid at each node [Pa].</summary>
        public Vector<double> HydrostaticStringPressure;

        /// <summary>Hydrostatic (static) pressure contribution of the annulus fluid at each node [Pa].</summary>
        public Vector<double> HydrostaticAnnulusPressure;

        /// <summary>Buoyant weight of the drill string per unit length at each node [N/m].</summary>
        public Vector<double> BuoyantWeightPerLength;

        /// <summary>
        /// Axial gradient of the effective tension (dσ/dx = w·cos θ) of each element [N/m]. The buoyant weight
        /// already holds the pressure forces of a fluid at rest, at the ends and at every change of diameter, so
        /// the static tension built from it is the effective tension and takes no separate pressure-area force.
        /// </summary>
        public Vector<double> dSigmaDx;

        /// <summary>Fluid mass density in the annulus at each lumped-cell node [kg/m³].</summary>
        public Vector<double> AnnulusDensity;

        /// <summary>Pressure in the annulus at each lumped-cell node [Pa].</summary>
        public Vector<double> AnnulusPressure;

        /// <summary>Fluid temperature in the annulus at each lumped-cell node [K].</summary>
        public Vector<double> AnnulusTemperature;

        /// <summary>Fluid damping coefficient used in the lateral dynamics model [N·s/m].</summary>
        public double FluidDampingCoefficient = 3000.0;

        /// <summary>Reference fluid mass density, taken from the drilling-fluid data sheet [kg/m³].</summary>
        public double FluidDensity;

        // -------------------------------------------------------------------------
        // PVT model
        // The fluid density is modelled by the polynomial of eq. (16), shared with the hydraulic model:
        //   ρ = A + B·T + (C + D·T)·P + (E + F·T)·P²
        // where T is temperature [K] and P is absolute pressure [Pa].
        // Calibrated from: Cayeux (2021), SPE/IADC 204084-MS.
        // -------------------------------------------------------------------------

        /// <summary>Polynomial PVT law of the drilling fluid.</summary>
        private PolynomialPvt pvt;

        // -------------------------------------------------------------------------
        // ODE solver state vectors
        // -------------------------------------------------------------------------

        /// <summary>
        /// State vector for the annulus ODE integrator: [density (kg/m³), pressure (Pa), temperature (K)].
        /// </summary>
        private Vector<double> XVectorAnnulusVariables;

        /// <summary>
        /// State vector for the drill-string ODE integrator: [density (kg/m³), pressure (Pa), temperature (K)].
        /// </summary>
        private Vector<double> XVectorStringVariables;

        // -------------------------------------------------------------------------
        // Configuration-derived private fields
        // -------------------------------------------------------------------------

        /// <summary>Geothermal profile data sorted by increasing vertical depth; null when not available.</summary>
        private List<GeothermalData>? geothermalDataList;

        /// <summary>Temperature gradient at the current integration depth [K/m], updated each integration step.</summary>
        private double currentTemparetureGratient;

        /// <summary>MD [m] and TVD [m] at the start of the current step of the pressure march.</summary>
        private double stepStartMeasuredDepth;
        private double stepStartVerticalDepth;

        /// <summary>TVD change per metre of MD [-] over the current step of the pressure march.</summary>
        private double verticalSlope;

        /// <summary>Reference temperature of the fluid data sheet [K]: the string and annulus temperature at the datum without geothermal data.</summary>
        private readonly double? referenceTemperature;

        /// <summary>Fluid densities at the surface datum [kg/m³], where the pressure march starts.</summary>
        private double surfaceAnnulusDensity;
        private double surfaceStringDensity;

        /// <summary>Drilling-fluid description (composition, PVT parameters, reference conditions).</summary>
        private DrillingFluidDescription drillingFluidDescription;

        /// <summary>Wellhead (surface) pressure used as the annulus boundary condition [Pa].</summary>
        private readonly double wellheadPressure;

        /// <summary>
        /// When <c>true</c>, buoyancy is computed via the buoyancy-factor approach;
        /// otherwise the explicit fluid-volume approach is used.
        /// </summary>
        private readonly bool useBuoyancyFactor;

        /// <summary>Pump pressure used as the drill-string boundary condition at surface [Pa].</summary>
        private readonly double pumpPressure;

        /// <summary>
        /// True in hydraulic coupling mode TwoWay (stage 8, note D3 section 4.1): the profiles are those of the
        /// reference state, the fluid at rest with both columns at the wellhead pressure at the datum, without the
        /// pump pressure. The transient hydraulic model then gives the departures from this state to the mechanics as
        /// loads, and the static tension built on these profiles takes no Poisson term.
        /// </summary>
        public bool HydraulicReference { get; }

        /// <summary>Geothermal properties (depth–temperature profile); null when not configured.</summary>
        private readonly GeothermalProperties? geothermalProperties;

        // -------------------------------------------------------------------------
        // Constructor
        // -------------------------------------------------------------------------

        /// <summary>
        /// Initialises the <see cref="SimulatorFlow"/> instance, allocates all state vectors,
        /// resolves PVT coefficients (from composition or from defaults), and integrates
        /// the initial pressure/density/temperature profile along the well.
        /// </summary>
        /// <param name="configuration">Simulator configuration (fluid, wellhead pressure, buoyancy flag, …).</param>
        /// <param name="lumpedCells">Lumped-cell discretisation (number of elements, cumulative lengths).</param>
        /// <param name="trajectory">Well trajectory (inclination, vertical-depth profile).</param>
        /// <param name="drillString">Drill-string geometry and material properties.</param>
        public SimulatorFlow(
            in Configuration configuration,            
            in SimulatorTrajectory trajectory,
            in SimulatorDrillString drillString)
        {
            int numberOfElements = drillString.ElementLength.Count;
            // --- Extract scalar configuration values ---
            drillingFluidDescription = configuration.DrillingFluidDescription;
            wellheadPressure = configuration.WellheadPressure;
            useBuoyancyFactor = configuration.UseBuoyancyFactor;
            // Mode TwoWay ignores the configured pump pressure (ContextualData.SurfacePipePressure): the SPP is an
            // output of the hydraulic model, and the static profiles are those of the reference state (stage 8 step 5)
            HydraulicReference = configuration.HydraulicCouplingMode == NORCE.Drilling.Simulator4nDOF.Model.HydraulicCouplingMode.TwoWay;
            pumpPressure = HydraulicReference ? configuration.WellheadPressure : configuration.PumpPressure;
            geothermalProperties = configuration.GeothermalProperties;
            referenceTemperature = drillingFluidDescription.ReferenceTemperature.GaussianValue.Mean;

            // Default temperature gradient [K/m] used when no geothermal data is available
            currentTemparetureGratient = 0.03;

            // Sort geothermal data by increasing vertical depth so binary-search-style lookups work correctly
            geothermalDataList = geothermalProperties == null
                ? null
                : geothermalProperties.GeothermalDataList
                    .Where(d => d.VerticalDepth != null)
                    .OrderBy(d => d.VerticalDepth)
                    .ToList();

            // --- Reference fluid density ---
            // If no density value is available, fall back to the default calibrated from Fig. 1.b) of:
            // Cayeux, Eric "Automatic Measurement of the Dependence on Pressure and Temperature of the
            // Mass Density of Drilling Fluids." SPE/IADC 204084-MS, Virtual, March 2021.
            FluidDensity = drillingFluidDescription.FluidMassDensity.GaussianValue.Mean ?? 1750;

            // --- Allocate state vectors (one entry per lumped-cell node) ---
            AnnulusDensity    = Vector<double>.Build.Dense(numberOfElements + 1);
            AnnulusPressure   = Vector<double>.Build.Dense(numberOfElements + 1);
            AnnulusTemperature = Vector<double>.Build.Dense(numberOfElements + 1);
            StringDensity     = Vector<double>.Build.Dense(numberOfElements + 1);
            StringPressure    = Vector<double>.Build.Dense(numberOfElements + 1);
            StringTemperature = Vector<double>.Build.Dense(numberOfElements + 1);

            HydrostaticStringPressure  = Vector<double>.Build.Dense(numberOfElements + 1);
            HydrostaticAnnulusPressure = Vector<double>.Build.Dense(numberOfElements + 1);

            // ODE state vectors: [density, pressure, temperature]
            XVectorAnnulusVariables = Vector<double>.Build.Dense(3);
            XVectorStringVariables  = Vector<double>.Build.Dense(3);

            BuoyantWeightPerLength = Vector<double>.Build.Dense(numberOfElements + 1);
            dSigmaDx = Vector<double>.Build.Dense(numberOfElements + 1);

            // --- Resolve PVT coefficients ---
            PolynomialPvtCoefficients? pvtCoefficients;
            if (drillingFluidDescription.FluidPVTParameters == null)
            {
                // Attempt to derive combined PVT coefficients from the fluid composition (brine + base oil).
                // If that also fails, fall back to standard values calibrated from Fig. 1.b) of
                // Cayeux (2021), SPE/IADC 204084-MS
                pvtCoefficients = DrillingFluidPvt.MixBrineAndBaseOil(
                        drillingFluidDescription.DrillingFluidComposition?.BrineProperies,
                        drillingFluidDescription.DrillingFluidComposition?.BaseOilProperies)
                    ?? PolynomialPvtCoefficients.Default;
            }
            else
            {
                // Use the PVT parameters already supplied in the fluid description; null when incomplete
                pvtCoefficients = DrillingFluidPvt.FromFluidPvtParameters(drillingFluidDescription.FluidPVTParameters);
            }
            pvt = new PolynomialPvt(pvtCoefficients ?? throw new ArgumentException("Required fluid PVT parameters or density/temperature values are null."));

            // --- Pressure, density and temperature profiles, and the initial buoyancy distribution ---
            UpdateBuoyancy(trajectory, drillString, useBuoyancyFactor);
        }

        // -------------------------------------------------------------------------
        // Private methods
        // -------------------------------------------------------------------------

        /// <summary>
        /// Integrates the PVT ordinary differential equation (ODE) down the well to populate the annulus and
        /// drill-string pressure, density, and temperature vectors at the nodes.
        /// <para>
        /// The march starts at the surface datum (MD 0, TVD 0), with the wellhead pressure in the annulus and the
        /// pump pressure in the string, and goes from node to node along MD. Over a step the TVD changes linearly
        /// with MD, and the hydrostatic and geothermal gradients act per metre of TVD: d/ds = (dz/ds)·d/dz. Nodes at
        /// or above the datum take the surface values. The TVD-based reference is
        /// <see cref="Hydraulics.Network.SteadyStateMarch.AtRest"/>.
        /// </para>
        /// </summary>
        /// <param name="densityNullable">Reference fluid density at surface conditions [kg/m³].</param>
        /// <param name="temperatureNullable">Reference fluid temperature at surface conditions [K].</param>
        /// <param name="wellheadPressure">Annulus boundary condition at surface [Pa].</param>
        /// <param name="pumpPressure">Drill-string boundary condition at surface (pump pressure) [Pa].</param>
        /// <param name="measuredDepth">MD of each lumped-cell node, increasing from the top of the string [m].</param>
        /// <param name="verticalDepth">TVD of each lumped-cell node [m].</param>
        private void IntegratePressureProfile(
            double? densityNullable,
            double? temperatureNullable,
            double wellheadPressure,
            double pumpPressure,
            List<double> measuredDepth,
            Vector<double> verticalDepth)
        {
            // Guard: all PVT coefficients and reference conditions must be provided
            if (
                densityNullable == null ||
                temperatureNullable == null
            )
            {
                throw new ArgumentException("Required fluid PVT parameters or density/temperature values are null.");
            }
            else
            {
                // Runge-Kutta-Fehlberg 4(5) solver for the pressure/density/temperature ODE
                RKF45 odeSolver = new RKF45(ΔxRef: 10);


                // --- Compute surface (datum) reference conditions ---
                double referenceTemperature = (double) temperatureNullable;
                double referencePressure    = wellheadPressure;

                // Evaluate density at surface using the PVT polynomial:  ρ = A + B·T + (C + D·T)·P + (E + F·T)·P²
                double referenceDensity = pvt.Density(referencePressure, referenceTemperature);

                // --- Set annulus initial conditions at the datum, TVD 0 ---
                double annulusDensity;
                double annulusTemperature;
                double annulusPressure;

                (GeothermalData, GeothermalData)? bounds = GetGeothermalDataBounds(0.0);

                if (bounds != null)
                {
                    // Derive the initial annulus temperature from the geothermal profile via linear interpolation
                    var (lowerGeothermalData, upperGeothermalData) = bounds.Value;
                    double lowerDepth       = lowerGeothermalData.VerticalDepth ?? 0.0;
                    double upperDepth       = upperGeothermalData.VerticalDepth ?? 0.0;
                    double lowerTemperature = lowerGeothermalData.Temperature   ?? referenceTemperature;
                    double upperTemperature = upperGeothermalData.Temperature   ?? referenceTemperature;
                    double localGradient    = (upperDepth != lowerDepth)
                        ? (upperTemperature - lowerTemperature) / (upperDepth - lowerDepth)
                        : (lowerGeothermalData.TemperatureGradient ?? 0.03);
                    double tempAtZero       = lowerTemperature - lowerDepth * localGradient;

                    annulusTemperature = tempAtZero;
                    annulusPressure    = referencePressure;
                    annulusDensity     = pvt.Density(annulusPressure, annulusTemperature);
                }
                else
                {
                    // No geothermal data: use fluid datasheet reference conditions directly
                    annulusDensity     = referenceDensity;
                    annulusPressure    = referencePressure;
                    annulusTemperature = referenceTemperature;
                }

                // --- Infer the drill-string initial temperature from the pump pressure and annulus density ---
                // Solving the PVT polynomial for T given ρ (annulusDensity) and P (pumpPressure):
                //   T = (ρ - E·P² - C·P - A) / (F·P² + D·P + B)
                double drillStringTemperature = pvt.TemperatureAtDensity(annulusDensity, pumpPressure);

                // --- Pack initial conditions into ODE state vectors ---
                XVectorAnnulusVariables[0] = annulusDensity;
                XVectorAnnulusVariables[1] = annulusPressure;
                XVectorAnnulusVariables[2] = annulusTemperature;

                XVectorStringVariables[0] = annulusDensity;     // same density at surface
                XVectorStringVariables[1] = pumpPressure;
                XVectorStringVariables[2] = drillStringTemperature;

                // The densities at the datum start the hydrostatic integral of UpdateBuoyancy
                surfaceAnnulusDensity = annulusDensity;
                surfaceStringDensity  = annulusDensity;

                // --- March from the datum to each node using the RKF45 solver ---
                double previousMeasuredDepth = 0.0;
                double previousVerticalDepth = 0.0;
                for (int i = 0; i < measuredDepth.Count; i++)
                {
                    // Step from the previous node, or from the datum for the first node below it
                    double step = measuredDepth[i] - previousMeasuredDepth;
                    if (step > 0)
                    {
                        stepStartMeasuredDepth = previousMeasuredDepth;
                        stepStartVerticalDepth = previousVerticalDepth;
                        verticalSlope = (verticalDepth[i] - previousVerticalDepth) / step;

                        // Advance the annulus and the drill-string states one step
                        XVectorAnnulusVariables = odeSolver.Solve(XVectorAnnulusVariables, PVTOrdinaryDifferentialEquation, previousMeasuredDepth, step);
                        XVectorStringVariables = odeSolver.Solve(XVectorStringVariables, PVTOrdinaryDifferentialEquation, previousMeasuredDepth, step);

                        previousMeasuredDepth = measuredDepth[i];
                        previousVerticalDepth = verticalDepth[i];
                    }
                    AnnulusDensity[i]     = XVectorAnnulusVariables[0];
                    AnnulusPressure[i]    = XVectorAnnulusVariables[1];
                    AnnulusTemperature[i] = XVectorAnnulusVariables[2];

                    StringDensity[i]     = XVectorStringVariables[0];
                    StringPressure[i]    = XVectorStringVariables[1];
                    StringTemperature[i] = XVectorStringVariables[2];
                }
            }
        }

        /// <summary>
        /// Estimates the local temperature gradient [K/m] at a given vertical depth by
        /// linearly interpolating between the two nearest geothermal data points.
        /// Returns the default gradient of 0.03 K/m when no geothermal data is available.
        /// </summary>
        /// <param name="currentDepth">Vertical depth at which the gradient is evaluated [m].</param>
        /// <returns>Temperature gradient [K/m].</returns>
        private double EstimateTemperatureGradient(double currentDepth)
        {
            if (geothermalDataList != null)
            {
                (GeothermalData, GeothermalData)? bounds = GetGeothermalDataBounds(currentDepth);
                if (bounds.HasValue)
                {
                    // Linearly interpolate the gradient between the bracketing geothermal points
                    var (lower, upper) = bounds.Value;
                    double lowerDepth    = lower.VerticalDepth    ?? currentDepth;
                    double upperDepth    = upper.VerticalDepth    ?? currentDepth;
                    double lowerGradient = lower.TemperatureGradient ?? currentTemparetureGratient;
                    double upperGradient = upper.TemperatureGradient ?? currentTemparetureGratient;
                    return (upperDepth != lowerDepth)
                        ? lowerGradient + (upperGradient - lowerGradient) * (currentDepth - lowerDepth) / (upperDepth - lowerDepth)
                        : lowerGradient;
                }
                else
                {
                    // Depth is outside the range of available geothermal data
                    return 0.03;
                }
            }
            else
            {
                // No geothermal data configured; use global default
                return 0.03;
            }
        }

        /// <summary>
        /// Finds the two geothermal data points that bracket <paramref name="depth"/>,
        /// returning them as (lower, upper). If <paramref name="depth"/> is outside the
        /// available range, both elements of the pair are set to the nearest boundary point.
        /// Returns <c>null</c> when no geothermal data is available.
        /// </summary>
        /// <param name="depth">Vertical depth to look up [m].</param>
        /// <returns>
        /// A tuple (Lower, Upper) of the bracketing <see cref="GeothermalData"/> records,
        /// or <c>null</c> if the geothermal list is empty or null.
        /// </returns>
        private (GeothermalData Lower, GeothermalData Upper)? GetGeothermalDataBounds(double depth)
        {
            if (geothermalDataList == null || geothermalDataList.Count == 0)
            {
                return null;
            }

            // Depth is shallower than the shallowest available point — clamp to the first entry
            if (depth <= geothermalDataList[0].VerticalDepth)
            {
                return (geothermalDataList[0], geothermalDataList[0]);
            }

            var lastIndex = geothermalDataList.Count - 1;

            // Depth is deeper than the deepest available point — clamp to the last entry
            if (depth >= geothermalDataList[lastIndex].VerticalDepth)
            {
                return (geothermalDataList[lastIndex], geothermalDataList[lastIndex]);
            }

            // Find the two consecutive points that bracket the desired depth
            for (int i = 1; i < geothermalDataList.Count; i++)
            {
                var upper = geothermalDataList[i];
                var lower = geothermalDataList[i - 1];
                if (upper.VerticalDepth >= depth)
                {
                    return (lower, upper);
                }
            }

            // Fallback: should not be reached given the checks above
            return (geothermalDataList[lastIndex], geothermalDataList[lastIndex]);
        }

        /// <summary>
        /// Defines the right-hand side of the PVT ODE system used to propagate
        /// density, pressure, and temperature along MD over one step of the march.
        /// <para>
        /// The state vector is <c>X = [ρ, P, T]</c>. The system is derived from:
        /// <list type="bullet">
        ///   <item>The hydrostatic pressure equation: dP/dz = ρ·g</item>
        ///   <item>The geothermal temperature gradient: dT/dz = γ(z)</item>
        ///   <item>The PVT polynomial: ρ = A + B·T + (C + D·T)·P + (E + F·T)·P²</item>
        /// </list>
        /// Differentiating the PVT law along the depth gives dρ/dz = (∂ρ/∂P)·dP/dz + (∂ρ/∂T)·dT/dz. Along MD, each
        /// derivative is multiplied by the slope dz/ds of the step.
        /// </para>
        /// </summary>
        /// <param name="measuredDepth">MD passed by the ODE solver [m], within the current step.</param>
        /// <param name="Xinputs">State vector [ρ (kg/m³), P (Pa), T (K)].</param>
        /// <returns>Derivatives vector [dρ/ds, dP/ds, dT/ds].</returns>
        private Vector<double> PVTOrdinaryDifferentialEquation(double measuredDepth, Vector<double> Xinputs)
        {
            // State:  Xinputs = [density, pressure, temperature]
            // ∂ρ/∂P = (C + D·T) + 2·(E + F·T)·P  and  ∂ρ/∂T = B + D·P + F·P²
            LiquidPvtState pvtState = pvt.Evaluate(Xinputs[1], Xinputs[2]);

            // Geothermal gradient at the vertical depth of this point of the step
            double verticalDepth = stepStartVerticalDepth + verticalSlope * (measuredDepth - stepStartMeasuredDepth);
            currentTemparetureGratient = EstimateTemperatureGradient(verticalDepth);

            // d(P)/ds = ρ·g·dz/ds
            double pressureGradient = Constants.GravitationalAcceleration * Xinputs[0] * verticalSlope;
            // d(T)/ds = γ·dz/ds
            double temperatureGradient = currentTemparetureGratient * verticalSlope;

            Vector<double> derivatives = Vector<double>.Build.Dense(3);
            derivatives[0] = pvtState.DensityPressureDerivative * pressureGradient + pvtState.DensityTemperatureDerivative * temperatureGradient;
            derivatives[1] = pressureGradient;
            derivatives[2] = temperatureGradient;
            return derivatives;
        }

        // -------------------------------------------------------------------------
        // Public methods
        // -------------------------------------------------------------------------

        /// <summary>
        /// Prepends <paramref name="count"/> nodes at the top of the string, repeating the values of the
        /// current top node. Hydrostatic and buoyancy terms are recomputed by <see cref="UpdateBuoyancy"/>.
        /// </summary>
        public void AddNewNodes(int count)
        {
            StringPressure    = ExtendVectorStart(StringPressure[0], StringPressure, count);
            StringDensity     = ExtendVectorStart(StringDensity[0], StringDensity, count);
            StringTemperature = ExtendVectorStart(StringTemperature[0], StringTemperature, count);
            AnnulusPressure    = ExtendVectorStart(AnnulusPressure[0], AnnulusPressure, count);
            AnnulusDensity     = ExtendVectorStart(AnnulusDensity[0], AnnulusDensity, count);
            AnnulusTemperature = ExtendVectorStart(AnnulusTemperature[0], AnnulusTemperature, count);
            HydrostaticStringPressure  = ExtendVectorStart(HydrostaticStringPressure[0], HydrostaticStringPressure, count);
            HydrostaticAnnulusPressure = ExtendVectorStart(HydrostaticAnnulusPressure[0], HydrostaticAnnulusPressure, count);
            BuoyantWeightPerLength = ExtendVectorStart(BuoyantWeightPerLength[0], BuoyantWeightPerLength, count);
            dSigmaDx = ExtendVectorStart(dSigmaDx[0], dSigmaDx, count);
        }

        /// <summary>
        /// Recomputes the static fluid quantities at the current node positions: the pressure, density and
        /// temperature profiles, their hydrostatic parts, the buoyant weight per length
        /// (<see cref="BuoyantWeightPerLength"/>) and the axial gradient of the effective tension
        /// (<see cref="dSigmaDx"/>).
        /// <para>
        /// The pressures are integrated again at every call, so that they follow the nodes as their hydrostatic
        /// parts do: after a new element shifts the reference depths, a pressure minus its hydrostatic part is
        /// still the surface pressure.
        /// </para>
        /// </summary>
        /// <param name="trajectory">Well trajectory (inclination angles, vertical depths) at the current nodes.</param>
        /// <param name="drillString">Drill-string geometry and density properties.</param>
        /// <param name="useBuoyancyFactor">
        /// When <c>true</c>, uses the buoyancy-factor method; otherwise uses the explicit
        /// fluid-volume method that accounts for tool-joint geometry.
        /// </param>
        public void UpdateBuoyancy(in SimulatorTrajectory trajectory, in SimulatorDrillString drillString, bool useBuoyancyFactor)
        {
            double tempStringPressure  = 0;
            double tempAnnulusPressure = 0;
            double buoyancyFactor;
            double toolJointElementOuterArea;
            double toolJointElementInnerArea;
            double MassPerLength;
            double interpolatedTheta;

            int numberOfElements = drillString.ElementLength.Count;

            // --- Pass 0: pressure, density and temperature at the current node depths ---
            IntegratePressureProfile(
                FluidDensity,
                referenceTemperature,
                wellheadPressure,
                pumpPressure,
                drillString.RelativeNodeDepth,
                trajectory.InterpolatedVerticalDepthAtNode);
            // --- Pass 1: integrate hydrostatic pressures using the trapezoidal rule on TVD ---
            //  The integral starts at the surface datum (TVD 0) as the pressure march does, so that the pressures
            // minus their hydrostatic parts are the surface pressures. Nodes at or above the datum have no column
            // above them, as in the march
            double previousVerticalDepth = 0.0;
            double previousStringDensity  = surfaceStringDensity;
            double previousAnnulusDensity = surfaceAnnulusDensity;
            for (int i = 0; i <= numberOfElements; i++)
            {
                double verticalDepth = drillString.RelativeNodeDepth[i] > 0 ? trajectory.InterpolatedVerticalDepthAtNode[i] : 0.0;

                // Trapezoidal increment: ΔP = 0.5 · g · (ρ_i + ρ_{i-1}) · Δz
                tempStringPressure  += 0.5 * Constants.GravitationalAcceleration * (StringDensity[i]  + previousStringDensity)  * (verticalDepth - previousVerticalDepth);
                tempAnnulusPressure += 0.5 * Constants.GravitationalAcceleration * (AnnulusDensity[i] + previousAnnulusDensity) * (verticalDepth - previousVerticalDepth);

                HydrostaticStringPressure[i]  = tempStringPressure;
                HydrostaticAnnulusPressure[i] = tempAnnulusPressure;
                previousVerticalDepth  = verticalDepth;
                previousStringDensity  = StringDensity[i];
                previousAnnulusDensity = AnnulusDensity[i];
            }

            // --- Pass 2: buoyant weight and effective-tension gradient of each element ---
            for (int i = 0; i < numberOfElements; i++)
            {
                //  For the first node, replicate the properties of the first element, otherwise, use the average to estimate the node properties.
                // This is a different approach from the node area, which would use the biggest value. 
                toolJointElementInnerArea = drillString.ElementToolJointInnerArea[i];
                toolJointElementOuterArea = drillString.ElementToolJointOuterArea[i];

                // Inclination angle at the center of current element. Note that InterpolatedTheta is a node-
                //related variable
                interpolatedTheta = 0.5 * (trajectory.InterpolatedThetaAtNode[i] + trajectory.InterpolatedThetaAtNode[i + 1]);

                // Fraction of the element below the surface datum (MD 0). Above it the string stands in air: with the
                // fluid at rest, the mud level inside the string is that of the annulus, so the part above the datum
                // is not buoyed and carries no mud
                double elementTop = drillString.RelativeNodeDepth[i], elementBottom = drillString.RelativeNodeDepth[i + 1];
                double submergedFraction = elementBottom <= 0.0 ? 0.0
                                         : elementTop >= 0.0 ? 1.0
                                         : elementBottom / (elementBottom - elementTop);
                double annulusDensity = submergedFraction * AnnulusDensity[i];
                double stringDensity  = submergedFraction * StringDensity[i];

                if (useBuoyancyFactor)
                {
                    // --- Buoyancy-factor method ---
                    // The buoyancy factor accounts for differential annulus/string pressures
                    // acting on the pipe cross-section, normalised to the pipe area. ρ_s·A·BF = ρ_s·A − ρ_a·A_o + ρ_i·A_i:
                    // the weight of the steel minus that of the annulus fluid it displaces, plus that of the fluid inside
                    // (Archimedes). It holds the pressure forces at the ends and at the changes of diameter, so these are
                    // not added again to the static tension.
                    buoyancyFactor = (drillString.ElementOuterArea[i] * (1 - annulusDensity / drillString.SteelDensity) -
                                      drillString.ElementInnerArea[i] * (1 - stringDensity  / drillString.SteelDensity)) /
                                     (drillString.ElementOuterArea[i] - drillString.ElementInnerArea[i]);

                    BuoyantWeightPerLength[i] = Constants.GravitationalAcceleration
                                                * buoyancyFactor
                                                * drillString.SteelDensity
                                                * drillString.ElementArea[i]
                                                * drillString.ElementWeightCorrectionFactor[i];
                }
                else
                {
                    // --- Explicit fluid-volume method ---
                    // Buoyant weight accounts for the displaced annulus fluid and the interior string fluid
                    // over the element length, split between tool-joint and plain-pipe sections.
                    MassPerLength = drillString.SteelDensity * drillString.ElementArea[i] * drillString.ElementWeightCorrectionFactor[i];

                    BuoyantWeightPerLength[i] = (MassPerLength +
                        (  toolJointElementInnerArea * drillString.ToolJointLength                                    * stringDensity
                         + drillString.ElementInnerArea[i]           * (drillString.ElementLength[i] - drillString.ToolJointLength) * stringDensity
                         - toolJointElementOuterArea  * drillString.ToolJointLength                                    * annulusDensity
                         - drillString.ElementOuterArea[i]            * (drillString.ElementLength[i] - drillString.ToolJointLength) * annulusDensity)
                        / drillString.ElementLength[i]) * Constants.GravitationalAcceleration;
                }

                // Effective-tension gradient: dσ/dx = w_b · cos(θ), from the buoyant weight of this element just computed
                dSigmaDx[i] = BuoyantWeightPerLength[i] * Math.Cos(interpolatedTheta);
            }
        }
    }
}
