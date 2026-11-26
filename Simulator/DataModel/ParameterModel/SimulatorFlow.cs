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

        /// <summary>Axial tension gradient (dσ/dx) along the drill string at each node [N/m].</summary>
        public Vector<double> dSigmaDx;

        /// <summary>
        /// Axial component of the buoyancy force arising from cross-sectional area changes
        /// (e.g., at tool joints) at each lumped-cell node [N].
        /// </summary>
        public Vector<double> AxialBuoyancyForceChangeOfDiameters;

        /// <summary>
        /// Normal (lateral) component of the buoyancy force arising from cross-sectional area changes
        /// at each lumped-cell node [N].
        /// </summary>
        public Vector<double> NormalBuoyancyForceChangeOfDiameters;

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
            pumpPressure = configuration.PumpPressure;
            geothermalProperties = configuration.GeothermalProperties;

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

            BuoyantWeightPerLength                = Vector<double>.Build.Dense(numberOfElements + 1);
            AxialBuoyancyForceChangeOfDiameters   = Vector<double>.Build.Dense(numberOfElements + 1);
            NormalBuoyancyForceChangeOfDiameters  = Vector<double>.Build.Dense(numberOfElements + 1);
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

            // --- Integrate pressure/density/temperature profiles along the well ---
            IntegratePressureProfile(
                FluidDensity,
                drillingFluidDescription.ReferenceTemperature.GaussianValue.Mean,
                wellheadPressure,
                pumpPressure,
                drillString.RelativeNodeDepth);

            // --- Compute initial buoyancy distribution ---
            UpdateBuoyancy(trajectory, drillString, useBuoyancyFactor);
        }

        // -------------------------------------------------------------------------
        // Private methods
        // -------------------------------------------------------------------------

        /// <summary>
        /// Integrates the PVT ordinary differential equation (ODE) along the cumulative
        /// depth profile to populate the annulus and drill-string pressure, density, and
        /// temperature vectors.
        /// <para>
        /// Known issues, kept so that the mechanical results do not change until the static model is
        /// corrected and validated: the integration runs along MD rather than TVD, and each step length lags
        /// by one element. The TVD-based reference is <see cref="Hydraulics.Network.SteadyStateMarch.AtRest"/>.
        /// </para>
        /// </summary>
        /// <param name="densityNullable">Reference fluid density at surface conditions [kg/m³].</param>
        /// <param name="temperatureNullable">Reference fluid temperature at surface conditions [K].</param>
        /// <param name="wellheadPressure">Annulus boundary condition at surface [Pa].</param>
        /// <param name="pumpPressure">Drill-string boundary condition at surface (pump pressure) [Pa].</param>
        /// <param name="depthIntegrationProfile">Cumulative along-hole depth at each lumped-cell node [m].</param>
        private void IntegratePressureProfile(
            double? densityNullable,
            double? temperatureNullable,
            double wellheadPressure,
            double pumpPressure,
            List<double> depthIntegrationProfile)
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
                double currentDepth = 0;

                // Runge-Kutta-Fehlberg 4(5) solver for the pressure/density/temperature ODE
                RKF45 odeSolver = new RKF45(ΔxRef: 10);


                // --- Compute surface (node 0) reference conditions ---
                double referenceTemperature = (double) temperatureNullable;
                double referencePressure    = wellheadPressure;

                // Evaluate density at surface using the PVT polynomial:  ρ = A + B·T + (C + D·T)·P + (E + F·T)·P²
                double referenceDensity = pvt.Density(referencePressure, referenceTemperature);

                // --- Set annulus initial conditions at node 0 ---
                double annulusDensity;
                double annulusTemperature;
                double annulusPressure;

                (GeothermalData, GeothermalData)? bounds = GetGeothermalDataBounds(depthIntegrationProfile[0]);

                if (bounds != null)
                {
                    // Derive the initial annulus temperature from the geothermal profile via linear interpolation
                    var (lowerGeothermalData, upperGeothermalData) = bounds.Value;
                    double lowerDepth       = lowerGeothermalData.VerticalDepth ?? currentDepth;
                    double upperDepth       = upperGeothermalData.VerticalDepth ?? currentDepth;
                    double lowerTemperature = lowerGeothermalData.Temperature   ?? referenceTemperature;
                    double upperTemperature = upperGeothermalData.Temperature   ?? referenceTemperature;
                    double localGradient    = (upperDepth != lowerDepth)
                        ? (upperTemperature - lowerTemperature) / (upperDepth - lowerDepth)
                        : (lowerGeothermalData.TemperatureGradient ?? 0.03);
                    double tempAtZero       = lowerTemperature - lowerDepth * localGradient;

                    annulusTemperature = localGradient * currentDepth + tempAtZero;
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

                // Store node-0 values in the public state vectors
                AnnulusDensity[0]     = annulusDensity;
                AnnulusTemperature[0] = annulusTemperature;
                AnnulusPressure[0]    = annulusPressure;

                StringDensity[0]     = annulusDensity;
                StringTemperature[0] = drillStringTemperature;
                StringPressure[0]    = pumpPressure;

                // --- Integrate from node 1 to the last node using the RKF45 solver ---
                double dX;
                for (int i = 1; i < depthIntegrationProfile.Count; i++)
                {
                    // Step size equals the length of the previous element
                    dX = i > 1
                        ? depthIntegrationProfile[i - 1] - depthIntegrationProfile[i - 2]
                        : depthIntegrationProfile[0];
                    currentDepth = depthIntegrationProfile[i - 1];

                    // Update the temperature gradient from the geothermal profile at the current depth
                    currentTemparetureGratient = EstimateTemperatureGradient(currentDepth);

                    // Advance the annulus state one step
                    XVectorAnnulusVariables = odeSolver.Solve(XVectorAnnulusVariables, PVTOrdinaryDifferentialEquation, currentDepth, dX);
                    AnnulusDensity[i]     = XVectorAnnulusVariables[0];
                    AnnulusPressure[i]    = XVectorAnnulusVariables[1];
                    AnnulusTemperature[i] = XVectorAnnulusVariables[2];

                    // Advance the drill-string state one step
                    XVectorStringVariables = odeSolver.Solve(XVectorStringVariables, PVTOrdinaryDifferentialEquation, currentDepth, dX);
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
        /// density, pressure, and temperature with depth.
        /// <para>
        /// The state vector is <c>X = [ρ, P, T]</c>. The system is derived from:
        /// <list type="bullet">
        ///   <item>The hydrostatic pressure equation: dP/dz = ρ·g</item>
        ///   <item>The geothermal temperature gradient: dT/dz = γ</item>
        ///   <item>The PVT polynomial: ρ = A + B·T + (C + D·T)·P + (E + F·T)·P²</item>
        /// </list>
        /// Differentiating the PVT law along the depth gives dρ/dz = (∂ρ/∂P)·dP/dz + (∂ρ/∂T)·dT/dz.
        /// </para>
        /// </summary>
        /// <param name="xStep">Current depth coordinate passed by the ODE solver [m] (not used explicitly here).</param>
        /// <param name="Xinputs">State vector [ρ (kg/m³), P (Pa), T (K)].</param>
        /// <returns>Derivatives vector [dρ/dz, dP/dz, dT/dz].</returns>
        private Vector<double> PVTOrdinaryDifferentialEquation(double xStep, Vector<double> Xinputs)
        {
            // State:  Xinputs = [density, pressure, temperature]
            // ∂ρ/∂P = (C + D·T) + 2·(E + F·T)·P  and  ∂ρ/∂T = B + D·P + F·P²
            LiquidPvtState pvtState = pvt.Evaluate(Xinputs[1], Xinputs[2]);

            // d(P)/dz = ρ·g
            double pressureGradient = Constants.GravitationalAcceleration * Xinputs[0];
            // d(T)/dz = γ  (current geothermal gradient)
            double temperatureGradient = currentTemparetureGratient;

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
        /// Recomputes the buoyancy-related quantities for all lumped-cell nodes:
        /// hydrostatic pressures, buoyant weight per length (<see cref="BuoyantWeightPerLength"/>),
        /// axial tension gradient (<see cref="dSigmaDx"/>), and buoyancy forces due to
        /// cross-sectional area changes (<see cref="AxialBuoyancyForceChangeOfDiameters"/>,
        /// <see cref="NormalBuoyancyForceChangeOfDiameters"/>).
        /// </summary>
        /// <param name="lumpedCell">Lumped-cell discretisation data.</param>
        /// <param name="trajectory">Well trajectory (inclination angles, vertical depths).</param>
        /// <param name="drillString">Drill-string geometry and density properties.</param>
        /// <param name="useBuoyancyFactor">
        /// When <c>true</c>, uses the buoyancy-factor method; otherwise uses the explicit
        /// fluid-volume method that accounts for tool-joint geometry.
        /// </param>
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
            AxialBuoyancyForceChangeOfDiameters  = ExtendVectorStart(AxialBuoyancyForceChangeOfDiameters[0], AxialBuoyancyForceChangeOfDiameters, count);
            NormalBuoyancyForceChangeOfDiameters = ExtendVectorStart(NormalBuoyancyForceChangeOfDiameters[0], NormalBuoyancyForceChangeOfDiameters, count);
        }

        public void UpdateBuoyancy(in SimulatorTrajectory trajectory, in SimulatorDrillString drillString, bool useBuoyancyFactor)
        {
            double tempStringPressure  = 0;
            double tempAnnulusPressure = 0;
            double buoyancyFactor;
            double toolJointElementOuterArea;
            double toolJointElementInnerArea;
            double depth;
            double MassPerLength;
            double interpolatedTheta;

            // Prepend a zero depth so that the trapezoidal integral starts from the surface
            Vector<double> extendedDepth = ExtendVectorStart(0, trajectory.InterpolatedVerticalDepthAtNode);
            int numberOfElements = drillString.ElementLength.Count;
            // --- Pass 1: integrate hydrostatic pressures using the trapezoidal rule ---
            for (int i = 1; i < numberOfElements; i++)
            {
                depth = i == 0 ? 0 : trajectory.InterpolatedVerticalDepthAtNode[i - 1];

                // Trapezoidal increment: ΔP = 0.5 · g · (ρ_i + ρ_{i-1}) · Δz
                tempStringPressure  += 0.5 * Constants.GravitationalAcceleration * (StringDensity[i]  + StringDensity[i - 1])  * (extendedDepth[i] - extendedDepth[i - 1]);
                tempAnnulusPressure += 0.5 * Constants.GravitationalAcceleration * (AnnulusDensity[i] + AnnulusDensity[i - 1]) * (extendedDepth[i] - extendedDepth[i - 1]);

                HydrostaticStringPressure[i]  = tempStringPressure;
                HydrostaticAnnulusPressure[i] = tempAnnulusPressure;
            }

            // --- Pass 2: compute buoyant weight and area-change buoyancy forces ---
            for (int i = 0; i < numberOfElements; i++)
            {
                //  For the first node, replicate the properties of the first element, otherwise, use the average to estimate the node properties.
                // This is a different approach from the node area, which would use the biggest value. 
                toolJointElementInnerArea = drillString.ElementToolJointInnerArea[i];
                toolJointElementOuterArea = drillString.ElementToolJointOuterArea[i];

                // Inclination angle at the center of current element. Note that InterpolatedTheta is a node-
                //related variable
                interpolatedTheta = 0.5 * (trajectory.InterpolatedThetaAtNode[i] + trajectory.InterpolatedThetaAtNode[i + 1]);

                // Axial tension gradient: dσ/dx = w_b · cos(θ)
                dSigmaDx[i] = BuoyantWeightPerLength[i] * Math.Cos(interpolatedTheta);

                if (useBuoyancyFactor)
                {
                    // --- Buoyancy-factor method ---
                    // The buoyancy factor accounts for differential annulus/string pressures
                    // acting on the pipe cross-section, normalised to the pipe area.
                    buoyancyFactor = (drillString.ElementOuterArea[i] * (1 - AnnulusDensity[i] / drillString.SteelDensity) -
                                      drillString.ElementInnerArea[i] * (1 - StringDensity[i]  / drillString.SteelDensity)) /
                                     (drillString.ElementOuterArea[i] - drillString.ElementInnerArea[i]);

                    BuoyantWeightPerLength[i] = Constants.GravitationalAcceleration
                                                * buoyancyFactor
                                                * drillString.SteelDensity
                                                * drillString.ElementArea[i]
                                                * drillString.ElementWeightCorrectionFactor[i];

                    // Hydrostatic pressures at the current and previous nodes
                    double hydrostaticAnnularCurrent = HydrostaticAnnulusPressure[i];
                    double hydrostaticStringCurrent  = HydrostaticStringPressure[i];
                    double hydrostaticAnnularPrev    = i == 0 ? 0 : HydrostaticAnnulusPressure[i - 1];
                    double hydrostaticStringPrev     = i == 0 ? 0 : HydrostaticStringPressure[i - 1];

                    // Tool-joint areas at the previous node (out-of-phase with the current element)
                    double AtjoPrev = i == 0 ? 0 : drillString.ElementToolJointOuterArea[i - 1];
                    double AtjiPrev = i == 0 ? 0 : drillString.ElementToolJointInnerArea[i - 1];

                    // Axial buoyancy force from area change:
                    // ΔF_axial = A_o·P_ann - A_o_prev·P_ann_prev - A_i·P_str + A_i_prev·P_str_prev
                    AxialBuoyancyForceChangeOfDiameters[i] = drillString.ElementOuterArea[i]          * hydrostaticAnnularCurrent
                                                           - AtjoPrev                  * hydrostaticAnnularPrev
                                                           - drillString.ElementInnerArea[i]           * hydrostaticStringCurrent
                                                           + AtjiPrev                  * hydrostaticStringPrev;

                    // Normal (lateral) buoyancy force from area change at the tool-joint shoulder
                    NormalBuoyancyForceChangeOfDiameters[i] = AtjoPrev * hydrostaticAnnularPrev - AtjiPrev * hydrostaticStringPrev;
                }
                else
                {
                    // --- Explicit fluid-volume method ---
                    // Buoyant weight accounts for the displaced annulus fluid and the interior string fluid
                    // over the element length, split between tool-joint and plain-pipe sections.
                    MassPerLength = drillString.SteelDensity * drillString.ElementArea[i] * drillString.ElementWeightCorrectionFactor[i];

                    BuoyantWeightPerLength[i] = (MassPerLength +
                        (  toolJointElementInnerArea * drillString.ToolJointLength                                    * StringDensity[i]
                         + drillString.ElementInnerArea[i]           * (drillString.ElementLength[i] - drillString.ToolJointLength) * StringDensity[i]
                         - toolJointElementOuterArea  * drillString.ToolJointLength                                    * AnnulusDensity[i]
                         - drillString.ElementOuterArea[i]            * (drillString.ElementLength[i] - drillString.ToolJointLength) * AnnulusDensity[i])
                        / drillString.ElementLength[i]) * Constants.GravitationalAcceleration;

                    // No area-change buoyancy forces in this method
                    AxialBuoyancyForceChangeOfDiameters[i]  = 0;
                    NormalBuoyancyForceChangeOfDiameters[i] = 0;
                }
            }
        }
    }
}
