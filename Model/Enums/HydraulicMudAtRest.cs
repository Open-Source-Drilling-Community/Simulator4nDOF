namespace NORCE.Drilling.Simulator4nDOF.Model
{
    // Read once by HydraulicSubModelFactory.Create (Simulator/Hydraulics/SubModels). Sticking is Network/ConduitBranch.Yield.cs,
    // the gel Network/ConduitBranch.Gel.cs. The service serialises the values by name.
    /// <summary>
    /// What a mud with a yield stress does at rest in the transient hydraulic model. Gelling depends on sticking: the gel adds to
    /// the yield stress that holds the mud, so it cannot be chosen without it, and this is one setting instead of two. A mud
    /// without a yield stress (Newtonian and power-law fits, most Quemada fits) neither sticks nor gels.
    /// </summary>
    public enum HydraulicMudAtRest : int
    {
        /// <summary>
        /// Neither: the stress falls linearly to zero below 1 cm/s, so the mud creeps and a trapped pressure bleeds off. The default,
        /// also for clients that leave the setting out.
        /// </summary>
        Creeps = 0,
        /// <summary>Sticking without gelling: the mud stands still up to its yield stress, however long it has rested.</summary>
        Sticks = 1,
        /// <summary>
        /// Sticking with gelling: the stress that holds the mud also grows with the time at rest and breaks down in flow. Needs gel
        /// strengths in <c>DrillingFluidDescription.GellingProperties</c> and a Bingham, Herschel–Bulkley or Robertson–Stiff fit.
        /// </summary>
        SticksAndGels = 2
    }
}
