namespace NORCE.Drilling.Simulator4nDOF.Model
{
    // Read once by HydraulicSubModelFactory.Create (Simulator/Hydraulics/SubModels), which builds the Newtonian
    // law and throws NotImplementedException for the others; the placeholders of their laws are in
    // SubModels/Rheology/PendingRheologyModels.cs. The service serialises the values by name.
    /// <summary>
    /// Rheological model of the drilling fluid in the transient hydraulic model. Only <see cref="Newtonian"/>
    /// is implemented; the others are placeholders for stage 4 of the hydraulic integration plan
    /// (non-Newtonian wall friction) and are rejected when a simulation starts.
    /// </summary>
    public enum HydraulicRheologyModel : int
    {
        /// <summary>Constant viscosity, <c>Config.HydraulicViscosity</c>.</summary>
        Newtonian = 0,
        /// <summary>Bingham plastic, τ = τ_y + μ_p·γ̇ (stage 4).</summary>
        Bingham = 1,
        /// <summary>Power law, τ = K·γ̇ⁿ (stage 4).</summary>
        PowerLaw = 2,
        /// <summary>Herschel–Bulkley, τ = τ_y + K·γ̇ⁿ (stage 4).</summary>
        HerschelBulkley = 3,
        /// <summary>Quemada, eq. (98) of the paper (stage 4).</summary>
        Quemada = 4,
        /// <summary>Robertson–Stiff, τ = A·(γ̇ + C)ᴮ (stage 4).</summary>
        RobertsonStiff = 5
    }
}
