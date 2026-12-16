namespace NORCE.Drilling.Simulator4nDOF.Model
{
    // Read once by HydraulicSubModelFactory.Create (Simulator/Hydraulics/SubModels). The laws and the wall friction come
    // from the OSDC.DotnetLibraries.Drilling.Rheology package (SubModels/Rheology/LawRheologyModels.cs and
    // SubModels/WallFriction/GeneralizedNewtonianWallFriction.cs). The service serialises the values by name.
    /// <summary>
    /// Rheological model of the drilling fluid in the transient hydraulic model. <see cref="Newtonian"/> uses
    /// <c>Config.HydraulicViscosity</c>. The other laws are fitted by least squares to each rheometer flow curve of <c>DrillingFluidDescription.FlowCurve.TableValues</c>, and
    /// the wall friction is interpolated between the fits at the local pressure and temperature; a simulation without
    /// flow curves is rejected. <see cref="Quemada"/> needs at least four shear rates per flow curve, and
    /// <see cref="HerschelBulkley"/> and <see cref="RobertsonStiff"/> three.
    /// </summary>
    public enum HydraulicRheologyModel : int
    {
        /// <summary>Constant viscosity, <c>Config.HydraulicViscosity</c>.</summary>
        Newtonian = 0,
        /// <summary>Bingham plastic, τ = τ_y + μ_p·γ̇, fitted to the flow curves.</summary>
        Bingham = 1,
        /// <summary>Power law, τ = K·γ̇ⁿ, fitted to the flow curves.</summary>
        PowerLaw = 2,
        /// <summary>Herschel–Bulkley, τ = τ_y + K·γ̇ⁿ, fitted to the flow curves.</summary>
        HerschelBulkley = 3,
        /// <summary>Quemada, τ = η∞·γ̇·((1 + x)/(χ + x))² with x = (γ̇/γ̇_c)^p, fitted to the flow curves.</summary>
        Quemada = 4,
        /// <summary>Robertson–Stiff, τ = A·(γ̇ + C)ᴮ, fitted to the flow curves.</summary>
        RobertsonStiff = 5
    }
}
