namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>
    /// Transient radial conduction in the rock around one point of the borehole (stage 12, derivation note D5 section 4):
    /// cells spaced geometrically from the borehole wall r_w to an outer radius R held at the undisturbed temperature, the
    /// wall coupled to the fluid through its film coefficient (a Robin condition), implicit Euler in time.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Grid.</b> Cell k lies between r_k = r_w·(R/r_w)^(k/K) and r_k+1; its temperature sits at the geometric mean of the
    /// two radii, its heat capacity per unit length is C_k = ρc·π·(r_k+1² − r_k²). Two neighbours exchange
    /// G·ΔT with the conductance of the cylindrical shell between their centres, G = 2πk/ln(r_b/r_a), which is exact for
    /// steady conduction: the series of the conductances from the wall to R is 2πk/ln(R/r_w), the steady line of a
    /// cylinder, whatever the number of cells.
    /// </para>
    /// <para>
    /// <b>Step.</b> The fluid temperature T_f is held over the step. The conductance from the fluid to the first cell is the
    /// film conductance h·2πr_w in series with the rock between the wall and the first centre. The tridiagonal system is
    /// eliminated from the outer radius inwards, so that the coefficients that do not depend on the film (all but the first
    /// row) are kept from step to step as long as Δt does not change. The heat the fluid receives, G_w·(T_0 − T_f) per unit
    /// length, is exactly what the rock loses beyond what its outer boundary gives it: the column conserves energy to
    /// round-off.
    /// </para>
    /// </remarks>
    public sealed class FormationColumn
    {
        private readonly int cellCount;
        private readonly double[] temperature;
        private readonly double[] capacity;
        // conductance[0]: from the wall to the centre of cell 0 (rock only); conductance[k], 0 < k < K: between cells k − 1
        // and k; conductance[K]: from the centre of the last cell to the outer radius
        private readonly double[] conductance;
        // Elimination from the outer radius inwards, T_k = α_k + β_k·T_k−1, for the cached time step
        private readonly double[] beta;
        private readonly double[] inverseDenominator;
        private readonly double[] alpha;
        private double cachedTimeStep = double.NaN;

        /// <param name="wallRadius">Radius of the borehole wall r_w [m].</param>
        /// <param name="properties">Rock properties and grid; the outer radius is raised to 4·r_w at least.</param>
        /// <param name="undisturbedTemperature">Temperature of the rock at the start and at the outer radius [K].</param>
        public FormationColumn(double wallRadius, FormationThermalProperties properties, double undisturbedTemperature)
        {
            ArgumentNullException.ThrowIfNull(properties);
            properties.Validate();
            if (!(wallRadius > 0.0) || double.IsInfinity(wallRadius))
                throw new ArgumentOutOfRangeException(nameof(wallRadius), "The wall radius must be positive and finite.");
            if (!(undisturbedTemperature > 0.0) || double.IsInfinity(undisturbedTemperature))
                throw new ArgumentOutOfRangeException(nameof(undisturbedTemperature), "The temperature must be a positive absolute temperature.");
            cellCount = properties.CellCount;
            WallRadius = wallRadius;
            OuterRadius = Math.Max(properties.OuterRadius, 4.0 * wallRadius);
            Conductivity = properties.Conductivity;
            UndisturbedTemperature = undisturbedTemperature;
            temperature = new double[cellCount];
            capacity = new double[cellCount];
            conductance = new double[cellCount + 1];
            beta = new double[cellCount];
            inverseDenominator = new double[cellCount];
            alpha = new double[cellCount];

            // Radii of the cell boundaries, geometric from the wall to the outer radius, and the centres between them
            double ratio = Math.Pow(OuterRadius / wallRadius, 1.0 / cellCount);
            double inner = wallRadius;
            double previousCentre = wallRadius;
            double twoPiK = 2.0 * Math.PI * properties.Conductivity;
            for (int k = 0; k < cellCount; k++)
            {
                double outer = k == cellCount - 1 ? OuterRadius : inner * ratio;
                double centre = Math.Sqrt(inner * outer);
                capacity[k] = properties.VolumetricHeatCapacity * Math.PI * (outer * outer - inner * inner);
                conductance[k] = twoPiK / Math.Log(centre / previousCentre);
                previousCentre = centre;
                inner = outer;
            }
            conductance[cellCount] = twoPiK / Math.Log(OuterRadius / previousCentre);
            Array.Fill(temperature, undisturbedTemperature);
        }

        /// <summary>Radius of the borehole wall [m].</summary>
        public double WallRadius { get; }

        /// <summary>Outer radius of the grid, held at the undisturbed temperature [m].</summary>
        public double OuterRadius { get; }

        /// <summary>Thermal conductivity of the rock [W/(m·K)].</summary>
        public double Conductivity { get; }

        /// <summary>Temperature at the outer radius [K].</summary>
        public double UndisturbedTemperature { get; }

        /// <summary>Number of cells.</summary>
        public int CellCount => cellCount;

        /// <summary>Temperature of cell k [K].</summary>
        public double CellTemperature(int cell) => temperature[cell];

        /// <summary>Heat the rock received at its outer radius over the last step, per unit length [J/m].</summary>
        public double LastOuterHeat { get; private set; }

        /// <summary>Heat content of the rock per unit length relative to 0 K, Σ C_k·T_k [J/m].</summary>
        public double HeatContent
        {
            get
            {
                double sum = 0.0;
                for (int k = 0; k < cellCount; k++)
                    sum += capacity[k] * temperature[k];
                return sum;
            }
        }

        /// <summary>
        /// Conductance between the fluid and the centre of the first cell per unit length [W/(m·K)]: the film h·2πr_w in
        /// series with the rock between the wall and that centre.
        /// </summary>
        public double WallConductance(double filmCoefficient) =>
            1.0 / (1.0 / (filmCoefficient * 2.0 * Math.PI * WallRadius) + 1.0 / conductance[0]);

        /// <summary>
        /// Advances the rock by one step with the fluid at <paramref name="fluidTemperature"/>, and returns the heat flux into
        /// the fluid per unit length of hole [W/m].
        /// </summary>
        /// <param name="fluidTemperature">Temperature of the fluid at the wall, held over the step [K].</param>
        /// <param name="filmCoefficient">h of the fluid on the borehole wall [W/(m²·K)].</param>
        /// <param name="timeStep">Δt [s].</param>
        public double Step(double fluidTemperature, double filmCoefficient, double timeStep)
        {
            if (!(timeStep > 0.0))
                throw new ArgumentOutOfRangeException(nameof(timeStep), "The time step must be positive.");
            if (timeStep != cachedTimeStep)
                Factorize(timeStep);
            int last = cellCount - 1;
            double wall = WallConductance(filmCoefficient);
            // Outer rows: right-hand sides C_k·T_k/Δt, the outer radius feeding the last cell
            alpha[last] = (capacity[last] * temperature[last] / timeStep + conductance[cellCount] * UndisturbedTemperature) * inverseDenominator[last];
            for (int k = last - 1; k >= 1; k--)
                alpha[k] = (capacity[k] * temperature[k] / timeStep + conductance[k + 1] * alpha[k + 1]) * inverseDenominator[k];
            // First cell, with the fluid through the wall conductance
            double first;
            if (cellCount == 1)
            {
                first = (capacity[0] * temperature[0] / timeStep + wall * fluidTemperature + conductance[1] * UndisturbedTemperature)
                    / (capacity[0] / timeStep + wall + conductance[1]);
            }
            else
            {
                first = (capacity[0] * temperature[0] / timeStep + wall * fluidTemperature + conductance[1] * alpha[1])
                    / (capacity[0] / timeStep + wall + conductance[1] - conductance[1] * beta[1]);
            }
            temperature[0] = first;
            for (int k = 1; k < cellCount; k++)
                temperature[k] = alpha[k] + beta[k] * temperature[k - 1];
            LastOuterHeat = conductance[cellCount] * (UndisturbedTemperature - temperature[last]) * timeStep;
            return wall * (temperature[0] - fluidTemperature);
        }

        /// <summary>
        /// Heat flux into the fluid per unit length of hole with the wall held at the undisturbed temperature [W/m] (the
        /// fixed-wall exchange of Holmes and Swift): only the film limits it.
        /// </summary>
        public double FixedWallFlux(double fluidTemperature, double filmCoefficient) =>
            filmCoefficient * 2.0 * Math.PI * WallRadius * (UndisturbedTemperature - fluidTemperature);

        /// <summary>Sets the temperature of every cell, for example to carry a column from one grid to another [K].</summary>
        public void CopyFrom(FormationColumn other)
        {
            ArgumentNullException.ThrowIfNull(other);
            if (other.cellCount != cellCount)
                throw new ArgumentException("The columns have different numbers of cells.", nameof(other));
            Array.Copy(other.temperature, temperature, cellCount);
        }

        /// <summary>Elimination coefficients of the rows that do not depend on the film, for a time step.</summary>
        private void Factorize(double timeStep)
        {
            int last = cellCount - 1;
            if (cellCount > 1)
            {
                double denominator = capacity[last] / timeStep + conductance[last] + conductance[cellCount];
                inverseDenominator[last] = 1.0 / denominator;
                beta[last] = conductance[last] * inverseDenominator[last];
                for (int k = last - 1; k >= 1; k--)
                {
                    denominator = capacity[k] / timeStep + conductance[k] + conductance[k + 1] - conductance[k + 1] * beta[k + 1];
                    inverseDenominator[k] = 1.0 / denominator;
                    beta[k] = conductance[k] * inverseDenominator[k];
                }
            }
            cachedTimeStep = timeStep;
        }
    }
}
