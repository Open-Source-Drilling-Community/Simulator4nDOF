namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>How the rock around the well exchanges heat with the fluid (stage 12, derivation note D5 section 4).</summary>
    public enum FormationHeatExchange
    {
        /// <summary>
        /// Transient radial conduction in the rock, from the borehole wall to an outer radius held at the undisturbed
        /// temperature, at every grid point of the annulus and of the open hole.
        /// </summary>
        RadialConduction,
        /// <summary>
        /// The borehole wall stays at the undisturbed temperature: only the film coefficient of the fluid limits the flux,
        /// the assumption of the analytical solution of Holmes and Swift (1970).
        /// </summary>
        FixedWallTemperature
    }

    /// <summary>Thermal properties of the rock around the well and of its radial grid.</summary>
    public sealed class FormationThermalProperties
    {
        /// <summary>Thermal conductivity of a sedimentary rock [W/(m·K)].</summary>
        public const double DefaultConductivity = 2.0;

        /// <summary>Volumetric heat capacity ρc of a sedimentary rock [J/(m³·K)].</summary>
        public const double DefaultVolumetricHeatCapacity = 2.2e6;

        /// <summary>Outer radius of the radial grid, held at the undisturbed temperature [m].</summary>
        public const double DefaultOuterRadius = 10.0;

        /// <summary>Number of cells of the radial grid.</summary>
        public const int DefaultCellCount = 20;

        /// <summary>Thermal conductivity k_f [W/(m·K)].</summary>
        public double Conductivity { get; init; } = DefaultConductivity;

        /// <summary>Volumetric heat capacity ρc_f [J/(m³·K)].</summary>
        public double VolumetricHeatCapacity { get; init; } = DefaultVolumetricHeatCapacity;

        /// <summary>Outer radius of the radial grid [m]: the undisturbed temperature holds there.</summary>
        public double OuterRadius { get; init; } = DefaultOuterRadius;

        /// <summary>Number of cells, spaced geometrically from the borehole wall to the outer radius.</summary>
        public int CellCount { get; init; } = DefaultCellCount;

        /// <summary>How the rock exchanges heat with the fluid.</summary>
        public FormationHeatExchange Exchange { get; init; } = FormationHeatExchange.RadialConduction;

        /// <summary>Checks the values.</summary>
        internal void Validate()
        {
            if (!(Conductivity > 0.0) || double.IsInfinity(Conductivity) || !(VolumetricHeatCapacity > 0.0) || double.IsInfinity(VolumetricHeatCapacity))
                throw new ArgumentException("The formation needs a positive, finite conductivity and heat capacity.");
            if (!(OuterRadius > 0.0) || double.IsInfinity(OuterRadius) || CellCount < 2)
                throw new ArgumentException("The radial grid of the formation needs a positive outer radius and two cells at least.");
        }
    }

    /// <summary>
    /// The transient temperature of stage 12 (derivation note D5): when <see cref="HydraulicSubModels.HeatTransfer"/> holds
    /// these settings, the temperature is a state of the conduits, carried with the flow and exchanging heat with the pipe
    /// wall, the annulus and the formation; the thermal model of <see cref="HydraulicSubModels.Thermal"/> then gives the
    /// undisturbed formation temperature, the initial temperature of the fluid and the far-field temperature of the rock.
    /// </summary>
    public sealed class HeatTransferSettings
    {
        /// <summary>Thermal conductivity of a steel drill pipe [W/(m·K)].</summary>
        public const double DefaultPipeWallConductivity = 45.0;

        /// <summary>Film coefficients of forced convection.</summary>
        public IConvectiveHeatTransferModel Convection { get; init; } = new GnielinskiConvection();

        /// <summary>c_p and k of the drilling fluid (fluid 0).</summary>
        public FluidThermalProperties Fluid { get; init; } = FluidThermalProperties.Default;

        /// <summary>Thermal conductivity of the pipe wall [W/(m·K)]; the wall stores no heat (D5 section 3.2).</summary>
        public double PipeWallConductivity { get; init; } = DefaultPipeWallConductivity;

        /// <summary>The rock around the well.</summary>
        public FormationThermalProperties Formation { get; init; } = new();

        /// <summary>
        /// The heat of friction: F_w·u per unit volume in the conduits, Δp_f/ρ per unit mass in the lumped elements less the
        /// work a mud motor gives its shaft (D5 section 2.2). On by default.
        /// </summary>
        public bool ViscousDissipation { get; init; } = true;

        /// <summary>
        /// The heating of the fluid by compression, βT·Dp/Dt in the conduits and βT·(g·Δz − Δp_f/ρ) per unit mass in the
        /// lumped elements (D5 section 2.2). On by default.
        /// </summary>
        public bool PressureWork { get; init; } = true;

        /// <summary>
        /// Simulated time between two evaluations of the film coefficients [s]: they follow the flow on the time scale of the
        /// heat exchange, tens of seconds, and their correlations cost as much as the friction.
        /// </summary>
        public double FilmCoefficientInterval { get; init; } = 1.0;

        /// <summary>Checks the values.</summary>
        internal void Validate()
        {
            if (Convection == null || Fluid == null || Formation == null)
                throw new ArgumentException("The heat-transfer settings need a convection law, fluid properties and formation properties.");
            if (!(PipeWallConductivity > 0.0) || double.IsInfinity(PipeWallConductivity))
                throw new ArgumentException("The pipe wall needs a positive, finite thermal conductivity.");
            if (!(FilmCoefficientInterval >= 0.0) || double.IsInfinity(FilmCoefficientInterval))
                throw new ArgumentException("The interval between evaluations of the film coefficients must be non-negative and finite.");
            Formation.Validate();
        }
    }
}
