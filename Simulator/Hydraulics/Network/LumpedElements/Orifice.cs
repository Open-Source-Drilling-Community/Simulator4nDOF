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
            // Reject a non-positive or infinite area, a discharge coefficient outside (0, 1] and a non-positive
            // or infinite regularisation velocity (the negated comparisons also catch NaN)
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
            // Regularised law R(ṁ) = a·ṁ·√(ṁ² + ṁ_ε²) [Pa], with ṁ_ε = ρ·A·v_ε the mass rate at the regularisation
            // velocity [kg/s]: R ≈ a·ṁ·|ṁ| (the orifice law) for |ṁ| ≫ ṁ_ε, and R ≈ a·ṁ_ε·ṁ (linear) near zero flow
            double a = Coefficient(context.Density);
            double epsilon = context.Density * Area * RegularizationVelocity;
            double root = Math.Sqrt(massRate * massRate + epsilon * epsilon);
            // dR/dṁ = a·(√(ṁ² + ṁ_ε²) + ṁ²/√(ṁ² + ṁ_ε²)) [Pa·s/kg], positive everywhere and a·ṁ_ε at zero flow
            return new ResistanceLoss(a * massRate * root, a * (root + massRate * massRate / root));
        }

        /// <inheritdoc/>
        public override LumpedElementFlow Evaluate(in LumpedElementContext context)
        {
            if (!(context.Density > 0.0))
                throw new ArgumentOutOfRangeException(nameof(context), "The density must be positive.");
            // Closed-form inverse of the regularised law, in place of the iterative inverse of the base class
            double a = Coefficient(context.Density);
            double epsilon = context.Density * Area * RegularizationVelocity;
            // r = Δp/a [kg²/s²], so that the law reads ṁ·√(ṁ² + ṁ_ε²) = r
            double ratio = (context.Pressure1 - context.Pressure2) / a;
            double epsilon2 = epsilon * epsilon;
            // Squaring gives x² + ṁ_ε²·x − r² = 0 for x = ṁ². Its positive root (√(ṁ_ε⁴ + 4r²) − ṁ_ε²)/2 is written
            // as 2r²/(ṁ_ε² + √(ṁ_ε⁴ + 4r²)), which avoids the cancellation of the first form when |r| ≪ ṁ_ε²
            double squared = 2.0 * ratio * ratio / (epsilon2 + Math.Sqrt(epsilon2 * epsilon2 + 4.0 * ratio * ratio));
            // ṁ = ±√x with the sign of Δp, since the law is odd
            double magnitude = Math.Sqrt(squared);
            double massRate = ratio >= 0.0 ? magnitude : -magnitude;
            // dṁ/dΔp = 1/R'(ṁ) = √(ṁ² + ṁ_ε²)/(a·(2ṁ² + ṁ_ε²)) [kg/(s·Pa)], the inverse of the slope of PressureLoss;
            // finite at Δp = 0, where it equals 1/(a·ṁ_ε)
            double root = Math.Sqrt(squared + epsilon2);
            double derivative = root / (a * (2.0 * squared + epsilon2));
            // ∂ṁ/∂p₁ = dṁ/dΔp and ∂ṁ/∂p₂ = −dṁ/dΔp
            return new LumpedElementFlow(massRate, derivative, -derivative);
        }
    }
}
