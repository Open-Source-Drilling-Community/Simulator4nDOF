namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology
{
    /// <summary>
    /// Placeholders of the non-Newtonian rheology models of stage 4 of the hydraulic integration plan. They
    /// fix the constructor parameters and the documentation so that stage 4 only fills in the laws, their
    /// contract tests (<c>RheologyModelContract</c>) and the friction models that use them
    /// (<see cref="WallFriction.GeneralizedNewtonianWallFriction"/>). The constructors and the parameter
    /// properties work; every rheological law throws until then.
    /// </summary>
    /// <remarks>
    /// <see cref="HydraulicSubModelFactory"/> rejects a non-Newtonian selection before any of these classes is
    /// built, so a simulation never reaches them; only direct construction does (NonNewtonianFrictionTests
    /// checks that the laws throw).
    /// </remarks>
    internal static class Stage4
    {
        /// <summary>Message of the <see cref="NotImplementedException"/> thrown by the placeholder rheological laws.</summary>
        public const string Message = "Non-Newtonian rheology is stage 4 of the hydraulic integration plan and is not implemented yet; use the Newtonian model.";
    }

    /// <summary>Bingham plastic: τ = τ_y + μ_p·γ̇ (placeholder, stage 4).</summary>
    public sealed class BinghamRheology : IRheologyModel
    {
        /// <param name="yieldStress">τ_y [Pa].</param>
        /// <param name="plasticViscosity">μ_p [Pa·s].</param>
        public BinghamRheology(double yieldStress, double plasticViscosity)
        {
            // The parameters are stored as given; their validation comes with the law in stage 4
            YieldStress = yieldStress;
            PlasticViscosity = plasticViscosity;
        }

        /// <inheritdoc/>
        public double YieldStress { get; }

        /// <summary>μ_p [Pa·s].</summary>
        public double PlasticViscosity { get; }

        // Stage 4: τ = τ_y + μ_p·γ̇ and η = τ/γ̇ = τ_y/γ̇ + μ_p; both throw until then
        /// <inheritdoc/>
        public double ShearStress(double shearRate) => throw new NotImplementedException(Stage4.Message);

        /// <inheritdoc/>
        public double ApparentViscosity(double shearRate) => throw new NotImplementedException(Stage4.Message);
    }

    /// <summary>Power law: τ = K·γ̇ⁿ (placeholder, stage 4).</summary>
    public sealed class PowerLawRheology : IRheologyModel
    {
        /// <param name="consistency">K [Pa·sⁿ].</param>
        /// <param name="flowIndex">n [–].</param>
        public PowerLawRheology(double consistency, double flowIndex)
        {
            // The parameters are stored as given; their validation comes with the law in stage 4
            Consistency = consistency;
            FlowIndex = flowIndex;
        }

        /// <summary>K [Pa·sⁿ].</summary>
        public double Consistency { get; }

        /// <summary>n [–].</summary>
        public double FlowIndex { get; }

        // A power-law fluid has no yield stress, so this member already holds its final value
        /// <inheritdoc/>
        public double YieldStress => 0.0;

        // Stage 4: τ = K·γ̇ⁿ and η = K·γ̇ⁿ⁻¹; both throw until then
        /// <inheritdoc/>
        public double ShearStress(double shearRate) => throw new NotImplementedException(Stage4.Message);

        /// <inheritdoc/>
        public double ApparentViscosity(double shearRate) => throw new NotImplementedException(Stage4.Message);
    }

    /// <summary>Herschel–Bulkley: τ = τ_y + K·γ̇ⁿ (placeholder, stage 4).</summary>
    public sealed class HerschelBulkleyRheology : IRheologyModel
    {
        /// <param name="yieldStress">τ_y [Pa].</param>
        /// <param name="consistency">K [Pa·sⁿ].</param>
        /// <param name="flowIndex">n [–].</param>
        public HerschelBulkleyRheology(double yieldStress, double consistency, double flowIndex)
        {
            // The parameters are stored as given; their validation comes with the law in stage 4
            YieldStress = yieldStress;
            Consistency = consistency;
            FlowIndex = flowIndex;
        }

        /// <inheritdoc/>
        public double YieldStress { get; }

        /// <summary>K [Pa·sⁿ].</summary>
        public double Consistency { get; }

        /// <summary>n [–].</summary>
        public double FlowIndex { get; }

        // Stage 4: τ = τ_y + K·γ̇ⁿ and η = τ/γ̇; both throw until then
        /// <inheritdoc/>
        public double ShearStress(double shearRate) => throw new NotImplementedException(Stage4.Message);

        /// <inheritdoc/>
        public double ApparentViscosity(double shearRate) => throw new NotImplementedException(Stage4.Message);
    }

    /// <summary>
    /// Quemada, eq. (98) of Cayeux, OMAE2026-176602, with χ = √(η∞/η₀) (section 8 of the plan)
    /// (placeholder, stage 4).
    /// </summary>
    public sealed class QuemadaRheology : IRheologyModel
    {
        /// <param name="zeroShearViscosity">η₀ [Pa·s].</param>
        /// <param name="infiniteShearViscosity">η∞ [Pa·s].</param>
        /// <param name="criticalShearRate">γ̇_c [1/s].</param>
        public QuemadaRheology(double zeroShearViscosity, double infiniteShearViscosity, double criticalShearRate)
        {
            // The parameters are stored as given; their validation comes with the law in stage 4
            ZeroShearViscosity = zeroShearViscosity;
            InfiniteShearViscosity = infiniteShearViscosity;
            CriticalShearRate = criticalShearRate;
        }

        /// <summary>η₀ [Pa·s].</summary>
        public double ZeroShearViscosity { get; }

        /// <summary>η∞ [Pa·s].</summary>
        public double InfiniteShearViscosity { get; }

        /// <summary>γ̇_c [1/s].</summary>
        public double CriticalShearRate { get; }

        // The Quemada law has a finite zero-shear viscosity η₀, hence no yield stress; this member already holds
        // its final value
        /// <inheritdoc/>
        public double YieldStress => 0.0;

        // Stage 4: eq. (98), moving from η₀ at low shear rates to η∞ at high ones around γ̇_c; both throw until then
        /// <inheritdoc/>
        public double ShearStress(double shearRate) => throw new NotImplementedException(Stage4.Message);

        /// <inheritdoc/>
        public double ApparentViscosity(double shearRate) => throw new NotImplementedException(Stage4.Message);
    }

    /// <summary>Robertson–Stiff: τ = A·(γ̇ + C)ᴮ (placeholder, stage 4).</summary>
    public sealed class RobertsonStiffRheology : IRheologyModel
    {
        /// <param name="a">A [Pa·sᴮ].</param>
        /// <param name="b">B [–].</param>
        /// <param name="c">C [1/s].</param>
        public RobertsonStiffRheology(double a, double b, double c)
        {
            // The parameters are stored as given; their validation comes with the law in stage 4
            A = a;
            B = b;
            C = c;
        }

        /// <summary>A [Pa·sᴮ].</summary>
        public double A { get; }

        /// <summary>B [–].</summary>
        public double B { get; }

        /// <summary>C [1/s].</summary>
        public double C { get; }

        // Stage 4: the yield stress is the stress at zero shear rate, τ(0) = A·Cᴮ, and the laws are
        // τ = A·(γ̇ + C)ᴮ and η = τ/γ̇; all three throw until then
        /// <inheritdoc/>
        public double YieldStress => throw new NotImplementedException(Stage4.Message);

        /// <inheritdoc/>
        public double ShearStress(double shearRate) => throw new NotImplementedException(Stage4.Message);

        /// <inheritdoc/>
        public double ApparentViscosity(double shearRate) => throw new NotImplementedException(Stage4.Message);
    }

    /// <summary>
    /// Rheology interpolated between the fits of the DrillingFluid microservice at several (T, p)
    /// (<c>CompletedDrillingFluid.RheologicalModelProperties</c>) (placeholder, stage 4).
    /// </summary>
    public sealed class RheologyProviderFromFits : IRheologyProvider
    {
        // Stage 4: the rheology at (p, T), interpolated between the fitted models measured at the neighbouring
        // (T, p) points; throws until then
        /// <inheritdoc/>
        public IRheologyModel At(double pressure, double temperature) => throw new NotImplementedException(Stage4.Message);
    }
}
