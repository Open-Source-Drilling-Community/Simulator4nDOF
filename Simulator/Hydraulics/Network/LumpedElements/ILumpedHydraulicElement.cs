namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>Local inputs of a lumped element between node 1 and node 2.</summary>
    public readonly struct LumpedElementContext
    {
        /// <summary>Absolute pressure at node 1 [Pa].</summary>
        public double Pressure1 { get; init; }

        /// <summary>Absolute pressure at node 2 [Pa].</summary>
        public double Pressure2 { get; init; }

        /// <summary>Density of the fluid in the element [kg/m³].</summary>
        public double Density { get; init; }

        /// <summary>Temperature of the fluid in the element [K].</summary>
        public double Temperature { get; init; }
    }

    /// <summary>Mass rate through a lumped element and its derivatives.</summary>
    /// <param name="MassRate">ṁ from node 1 to node 2 [kg/s].</param>
    /// <param name="MassRateDerivativePressure1">∂ṁ/∂p₁ [kg/(s·Pa)].</param>
    /// <param name="MassRateDerivativePressure2">∂ṁ/∂p₂ [kg/(s·Pa)].</param>
    public readonly record struct LumpedElementFlow(double MassRate, double MassRateDerivativePressure1, double MassRateDerivativePressure2);

    /// <summary>
    /// A branch without length (orifice, valve, motor, choke, tool) described by its mass rate
    /// ṁ(p₁, p₂), as in eq. (96) of Cayeux, OMAE2026-176602. Nodes linked by lumped elements are solved
    /// together by Newton (eq. 97, with +ṁ_b(p₁, p₂) in the equation of the second node).
    /// </summary>
    /// <remarks>
    /// <para>
    /// A compact passage is described by up to three terms: the resistance ṁ(p₁, p₂) returned by <see cref="Evaluate"/>, the inertance
    /// Δp = (∫ds/A)·dṁ/dt, and the storage (V/c²)·dp/dt = ṁ_in − ṁ_out.
    /// </para>
    /// <para>
    /// Contract: ṁ and its derivatives are continuous, including at Δp = 0; the derivatives agree with
    /// finite differences; a passive element gives ṁ = 0 at Δp = 0, ∂ṁ/∂p₁ ≥ 0 and ∂ṁ/∂p₂ ≤ 0; a
    /// symmetric element is odd in Δp.
    /// </para>
    /// </remarks>
    public interface ILumpedHydraulicElement
    {
        LumpedElementFlow Evaluate(in LumpedElementContext context);

        /// <summary>Inertance ∫ds/A [1/m]; zero when negligible.</summary>
        double Inertance { get; }

        /// <summary>Storage volume V [m³]; zero when negligible.</summary>
        double StorageVolume { get; }
    }
}
