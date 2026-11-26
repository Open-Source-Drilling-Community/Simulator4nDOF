namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction
{
    /// <summary>
    /// Darcy friction factor of the Colebrook–White equation,
    /// 1/√f = −2·log₁₀(ε/(3.7·D) + 2.51/(Re·√f)).
    /// </summary>
    public static class ColebrookWhite
    {
        private const int MaximumIterations = 50;
        private const double RelativeTolerance = 1e-14;

        /// <summary>Darcy friction factor f [–].</summary>
        /// <param name="reynoldsNumber">Re &gt; 0 [–].</param>
        /// <param name="relativeRoughness">ε/D ≥ 0 [–].</param>
        public static double FrictionFactor(double reynoldsNumber, double relativeRoughness)
        {
            if (!(reynoldsNumber > 0.0) || double.IsInfinity(reynoldsNumber))
                throw new ArgumentOutOfRangeException(nameof(reynoldsNumber), "The Reynolds number must be positive and finite.");
            if (!(relativeRoughness >= 0.0) || !(relativeRoughness < 1.0))
                throw new ArgumentOutOfRangeException(nameof(relativeRoughness), "The relative roughness must lie in [0, 1).");

            double a = relativeRoughness / 3.7;
            double b = 2.51 / reynoldsNumber;
            // Swamee–Jain as the starting point, then Newton on g(x) = x + 2·log₁₀(a + b·x), x = 1/√f.
            double x = -2.0 * Math.Log10(a + 5.74 / Math.Pow(reynoldsNumber, 0.9));
            if (!(x > 0.0))
                x = 1.0;
            for (int k = 0; k < MaximumIterations; k++)
            {
                double argument = a + b * x;
                double g = x + 2.0 * Math.Log10(argument);
                double dg = 1.0 + 2.0 * b / (argument * Math.Log(10.0));
                double step = g / dg;
                x -= step;
                if (Math.Abs(step) <= RelativeTolerance * Math.Abs(x))
                    break;
            }
            return 1.0 / (x * x);
        }
    }
}
