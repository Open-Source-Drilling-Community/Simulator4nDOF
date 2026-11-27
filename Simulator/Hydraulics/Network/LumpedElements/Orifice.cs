namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// Orifice, for example the bit nozzles (eq. 96 of Cayeux, OMAE2026-176602): Δp = K·ρ·v²/2 with
    /// v = Q/A the nozzle velocity and K = 1/C_d², so ṁ = C_d·A·√(2ρ·Δp).
    /// </summary>
    /// <remarks>
    /// The square-root law has an infinite derivative at Δp = 0, which a Newton solve of the node cluster
    /// cannot use. The law is therefore regularised: R(ṁ) = ṁ·√(ṁ² + ṁ_ε²)/(2ρ·C_d²·A²) with ṁ_ε = ρ·A·v_ε.
    /// It is the orifice law for |ṁ| ≫ ṁ_ε, odd, smooth, and linear near zero flow, with the closed-form
    /// inverse ṁ² = 2(Δp/a)²/(ṁ_ε² + √(ṁ_ε⁴ + 4(Δp/a)²)), a = 1/(2ρ·C_d²·A²). The default
    /// v_ε = 0.05 m/s is about a thousandth of a nozzle velocity.
    /// </remarks>
    public sealed class Orifice : ResistanceElement
    {
        /// <summary>Default discharge coefficient of bit nozzles.</summary>
        public const double DefaultDischargeCoefficient = 0.95;

        /// <summary>Default regularisation velocity v_ε [m/s].</summary>
        public const double DefaultRegularizationVelocity = 0.05;

        /// <param name="area">Total flow area A [m²], for example the bit TFA.</param>
        /// <param name="dischargeCoefficient">C_d in (0, 1].</param>
        /// <param name="regularizationVelocity">v_ε &gt; 0 [m/s].</param>
        public Orifice(double area, double dischargeCoefficient = DefaultDischargeCoefficient, double regularizationVelocity = DefaultRegularizationVelocity)
        {
            if (!(area > 0.0) || double.IsInfinity(area))
                throw new ArgumentOutOfRangeException(nameof(area), "The flow area must be positive and finite.");
            if (!(dischargeCoefficient > 0.0) || !(dischargeCoefficient <= 1.0))
                throw new ArgumentOutOfRangeException(nameof(dischargeCoefficient), "The discharge coefficient must lie in (0, 1].");
            if (!(regularizationVelocity > 0.0) || double.IsInfinity(regularizationVelocity))
                throw new ArgumentOutOfRangeException(nameof(regularizationVelocity), "The regularisation velocity must be positive and finite.");
            Area = area;
            DischargeCoefficient = dischargeCoefficient;
            RegularizationVelocity = regularizationVelocity;
        }

        /// <summary>Total flow area A [m²].</summary>
        public double Area { get; }

        /// <summary>Discharge coefficient C_d.</summary>
        public double DischargeCoefficient { get; }

        /// <summary>Regularisation velocity v_ε [m/s].</summary>
        public double RegularizationVelocity { get; }

        /// <summary>a = 1/(2ρ·C_d²·A²) [Pa·s²/kg²].</summary>
        private double Coefficient(double density) => 1.0 / (2.0 * density * DischargeCoefficient * DischargeCoefficient * Area * Area);

        /// <inheritdoc/>
        public override ResistanceLoss PressureLoss(double massRate, in LumpedElementContext context)
        {
            double a = Coefficient(context.Density);
            double epsilon = context.Density * Area * RegularizationVelocity;
            double root = Math.Sqrt(massRate * massRate + epsilon * epsilon);
            return new ResistanceLoss(a * massRate * root, a * (root + massRate * massRate / root));
        }

        /// <inheritdoc/>
        public override LumpedElementFlow Evaluate(in LumpedElementContext context)
        {
            if (!(context.Density > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "The density must be positive.");
            double a = Coefficient(context.Density);
            double epsilon = context.Density * Area * RegularizationVelocity;
            double ratio = (context.Pressure1 - context.Pressure2) / a;
            double epsilon2 = epsilon * epsilon;
            double squared = 2.0 * ratio * ratio / (epsilon2 + Math.Sqrt(epsilon2 * epsilon2 + 4.0 * ratio * ratio));
            double magnitude = Math.Sqrt(squared);
            double massRate = ratio >= 0.0 ? magnitude : -magnitude;
            double root = Math.Sqrt(squared + epsilon2);
            double derivative = root / (a * (2.0 * squared + epsilon2));
            return new LumpedElementFlow(massRate, derivative, -derivative);
        }
    }
}
