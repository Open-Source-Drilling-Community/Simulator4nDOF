namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>
    /// The same film coefficients everywhere, whatever the flow: the assumption of the analytical solution of Holmes and
    /// Swift (1970), used by the tests.
    /// </summary>
    public sealed class ConstantFilmCoefficients : IConvectiveHeatTransferModel
    {
        /// <param name="innerWall">h on the inner wall of an annulus [W/(m²·K)].</param>
        /// <param name="outerWall">h on the bore of a pipe and on the outer wall of an annulus [W/(m²·K)].</param>
        public ConstantFilmCoefficients(double innerWall, double outerWall)
        {
            if (!(innerWall > 0.0) || !(outerWall > 0.0) || double.IsInfinity(innerWall) || double.IsInfinity(outerWall))
                throw new ArgumentOutOfRangeException(nameof(innerWall), "The film coefficients must be positive and finite.");
            InnerWall = innerWall;
            OuterWall = outerWall;
        }

        /// <summary>h on the inner wall of an annulus [W/(m²·K)].</summary>
        public double InnerWall { get; }

        /// <summary>h on the bore of a pipe and on the outer wall of an annulus [W/(m²·K)].</summary>
        public double OuterWall { get; }

        /// <inheritdoc/>
        public (double InnerWall, double OuterWall) FilmCoefficients(in ConvectionContext context) => (InnerWall, OuterWall);
    }
}
