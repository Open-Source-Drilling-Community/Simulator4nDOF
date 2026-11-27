namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>Inverse problems on lumped elements, used by the steady-state initialisation.</summary>
    public static class LumpedElementSolver
    {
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
            var context = new LumpedElementContext { Pressure1 = downstreamPressure, Pressure2 = downstreamPressure, Density = density, Temperature = temperature };
            if (element is ResistanceElement resistance)
                return downstreamPressure + resistance.PressureLoss(massRate, context).PressureLoss;

            double p1 = downstreamPressure;
            for (int iteration = 0; iteration < MaximumIterations; iteration++)
            {
                LumpedElementFlow flow = element.Evaluate(context with { Pressure1 = p1 });
                double residual = flow.MassRate - massRate;
                if (Math.Abs(residual) <= 1e-12 * Math.Max(Math.Abs(massRate), 1e-9))
                    return p1;
                if (!(flow.MassRateDerivativePressure1 > 0.0))
                    throw new InvalidOperationException($"{element.GetType().Name}: ∂ṁ/∂p₁ must be positive to find the upstream pressure.");
                p1 -= residual / flow.MassRateDerivativePressure1;
            }
            throw new InvalidOperationException($"{element.GetType().Name}: the upstream pressure did not converge.");
        }
    }
}
