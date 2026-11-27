namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction
{
    /// <summary>
    /// Wall friction of a generalised Newtonian fluid in pipes and annuli (placeholder, stage 4 of the hydraulic
    /// integration plan): laminar wall stress from the Rabinowitsch–Mooney relation in a pipe and its narrow-slot
    /// analogue in an annulus, tabulated against the nominal wall shear rate; the equivalent power law of
    /// Founargiotakis et al. with the Dodge–Metzner friction factor in transitional and turbulent flow; and the
    /// static-friction treatment of a yield stress at zero velocity.
    /// </summary>
    public sealed class GeneralizedNewtonianWallFriction : IWallFrictionModel
    {
        // Stage 4: the inner- and outer-wall shear stresses of the cross-section from the laws listed above.
        // Until then a direct call throws. A simulation never gets here: HydraulicSubModelFactory throws for a
        // non-Newtonian selection, and the Newtonian one uses NewtonianWallFriction
        /// <inheritdoc/>
        public WallShearStresses Evaluate(in WallFrictionContext context) =>
            throw new NotImplementedException("Non-Newtonian wall friction is stage 4 of the hydraulic integration plan and is not implemented yet; use NewtonianWallFriction.");
    }
}
