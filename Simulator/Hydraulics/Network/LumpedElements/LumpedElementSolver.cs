namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>Inverse problems on lumped elements, used by the steady-state initialisation.</summary>
    public static class LumpedElementSolver
    {
        // Newton iterations allowed for an element known only through its mass rate ṁ(p₁, p₂)
        private const int MaximumIterations = 100;

        /// <summary>
        /// Upstream pressure p₁ at which the element carries <paramref name="massRate"/> from node 1 to node 2
        /// for a downstream pressure p₂, without hydrostatic head: ṁ(p₁, p₂) = ṁ.
        /// </summary>
        /// <param name="element">The lumped element.</param>
        /// <param name="massRate">ṁ from node 1 to node 2 [kg/s].</param>
        /// <param name="downstreamPressure">p₂, absolute [Pa].</param>
        /// <param name="density">Density of the fluid in the element [kg/m³].</param>
        /// <param name="temperature">Temperature of the fluid in the element [K].</param>
        public static double UpstreamPressure(ILumpedHydraulicElement element, double massRate, double downstreamPressure, double density, double temperature)
        {
            ArgumentNullException.ThrowIfNull(element);
            // Both pressures start at p₂; the iteration below moves p₁ from there
            var context = new LumpedElementContext { Pressure1 = downstreamPressure, Pressure2 = downstreamPressure, Density = density, Temperature = temperature };
            // A resistance gives the answer directly from its law, p₁ = p₂ + R(ṁ), without iteration (its
            // rheology is then taken at p₂, the only pressure of the context)
            if (element is ResistanceElement resistance)
                return downstreamPressure + resistance.PressureLoss(massRate, context).PressureLoss;
            // A mud motor: the drop of its power section at this mass rate, Q_L⁻¹(ṁ/ρ − V·ω), on top of the upstream
            // pressure of what lies below it
            if (element is PositiveDisplacementMotor motor)
                return UpstreamPressure(motor.Below, massRate, downstreamPressure, density, temperature) + motor.PressureDrop(massRate, density);

            // Any other element: Newton on p₁ for ṁ(p₁, p₂) = ṁ, starting from p₁ = p₂ (no flow)
            double p1 = downstreamPressure;
            for (int iteration = 0; iteration < MaximumIterations; iteration++)
            {
                // Mass-rate residual [kg/s]; converged when |residual| ≤ 10⁻¹²·max(|ṁ|, 10⁻⁹ kg/s)
                LumpedElementFlow flow = element.Evaluate(context with { Pressure1 = p1 });
                double residual = flow.MassRate - massRate;
                if (Math.Abs(residual) <= 1e-12 * Math.Max(Math.Abs(massRate), 1e-9))
                    return p1;
                // A passive element has ∂ṁ/∂p₁ > 0; without it the Newton step is undefined
                if (!(flow.MassRateDerivativePressure1 > 0.0))
                    throw new InvalidOperationException($"{element.GetType().Name}: ∂ṁ/∂p₁ must be positive to find the upstream pressure.");
                // Newton update of p₁ [Pa]
                p1 -= residual / flow.MassRateDerivativePressure1;
            }
            throw new InvalidOperationException($"{element.GetType().Name}: the upstream pressure did not converge.");
        }
    }
}
