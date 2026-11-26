namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction
{
    /// <summary>No wall friction. Neutral implementation, used for frictionless wave tests.</summary>
    public sealed class FrictionlessWall : IWallFrictionModel
    {
        /// <inheritdoc/>
        public WallShearStresses Evaluate(in WallFrictionContext context) => new(0.0, 0.0, FlowRegime.Laminar);
    }
}
