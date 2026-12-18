namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements
{
    /// <summary>
    /// A positive-displacement mud motor as a hydraulic machine (stage 9 of the integration plan, derivation note D4):
    /// the flow through it is the displaced volume plus a leakage that grows with its pressure drop,
    /// Q = V·ω_rel + Q_L(Δp_m), and the torque on the rotor is T = η·V·Δp_m.
    /// </summary>
    /// <remarks>
    /// <para>
    /// V [m³/rad] is the volume displaced per radian of the rotor relative to the stator, ω_rel the relative speed of the
    /// rotor [rad/s], Δp_m the pressure drop across the power section [Pa] and η the mechanical efficiency, which takes
    /// the friction losses of the power section out of the hydraulic torque V·Δp_m.
    /// </para>
    /// <para>
    /// The leakage is odd in Δp_m: Q_L = C₀·Δp_m + Q_r·sgn(Δp_m)·|Δp_m/Δp_r|^α. Its power term is the leakage past the
    /// elastomer seal lines, which deform more as the pressure drop rises; its linear term C₀ keeps the law invertible at
    /// Δp_m = 0 and gives the rotor of a stalled motor a finite pressure drop. Both directions of flow and of rotation are
    /// allowed: with ω_rel &gt; Q/V the rotor drives the fluid (back-driving) and Δp_m is negative.
    /// </para>
    /// <para>
    /// <see cref="FromTorqueCurve"/> calibrates the law on the speed-torque curve of the mechanics,
    /// ω = ω₀·(1 − (T/T_max)^α) at the nominal flow V·ω₀: with Q_r = V·ω₀ and Δp_r = T_max/(η·V) the two agree exactly
    /// when C₀ = 0, for 0 ≤ T ≤ T_max.
    /// </para>
    /// </remarks>
    public sealed class MotorCharacteristics
    {
        // Newton iterations allowed for the inverse of the leakage law
        private const int MaximumIterations = 100;

        /// <param name="displacement">V &gt; 0, volume displaced per radian of relative rotation [m³/rad].</param>
        /// <param name="efficiency">η in (0, 1], mechanical efficiency.</param>
        /// <param name="linearLeakage">C₀ &gt; 0 [m³/(s·Pa)].</param>
        /// <param name="referenceLeakage">Q_r ≥ 0 [m³/s].</param>
        /// <param name="referencePressureDrop">Δp_r &gt; 0 [Pa].</param>
        /// <param name="exponent">α ≥ 1.</param>
        public MotorCharacteristics(double displacement, double efficiency, double linearLeakage, double referenceLeakage, double referencePressureDrop, double exponent)
        {
            if (!(displacement > 0.0) || double.IsInfinity(displacement))
                throw new ArgumentOutOfRangeException(nameof(displacement), "The displacement must be positive and finite.");
            if (!(efficiency > 0.0) || !(efficiency <= 1.0))
                throw new ArgumentOutOfRangeException(nameof(efficiency), "The mechanical efficiency must lie in (0, 1].");
            if (!(linearLeakage > 0.0) || double.IsInfinity(linearLeakage))
                throw new ArgumentOutOfRangeException(nameof(linearLeakage), "The linear leakage coefficient must be positive and finite, so that the law is invertible at zero pressure drop.");
            if (!(referenceLeakage >= 0.0) || double.IsInfinity(referenceLeakage))
                throw new ArgumentOutOfRangeException(nameof(referenceLeakage), "The reference leakage must be non-negative and finite.");
            if (!(referencePressureDrop > 0.0) || double.IsInfinity(referencePressureDrop))
                throw new ArgumentOutOfRangeException(nameof(referencePressureDrop), "The reference pressure drop must be positive and finite.");
            if (!(exponent >= 1.0) || double.IsInfinity(exponent))
                throw new ArgumentOutOfRangeException(nameof(exponent), "The leakage exponent must be at least 1, so that the law is convex.");
            Displacement = displacement;
            Efficiency = efficiency;
            LinearLeakage = linearLeakage;
            ReferenceLeakage = referenceLeakage;
            ReferencePressureDrop = referencePressureDrop;
            Exponent = exponent;
        }

        /// <summary>Default linear leakage at Δp_r, as a fraction of Q_r: C₀ = 0.05·Q_r/Δp_r.</summary>
        /// <remarks>
        /// At the nominal flow it lowers the stall torque to 98.9 % of T_max for α = 4.538. It also bounds the stiffness
        /// η·V²/Q_L' with which the motor holds its speed, which the explicit reaction on the string must withstand.
        /// </remarks>
        public const double DefaultLinearLeakageFraction = 0.05;

        /// <summary>
        /// The law that reproduces the speed-torque curve ω = ω₀·(1 − (T/T_max)^α) of the mechanics at the nominal flow
        /// V·ω₀ (exactly when the linear leakage is zero).
        /// </summary>
        /// <param name="displacement">V [m³/rad].</param>
        /// <param name="noLoadSpeed">ω₀ [rad/s], the speed at zero torque at the nominal flow.</param>
        /// <param name="stallTorque">T_max [N·m], the torque at zero speed at the nominal flow.</param>
        /// <param name="exponent">α of the curve.</param>
        /// <param name="efficiency">η.</param>
        /// <param name="linearLeakageFraction">C₀ as a fraction of Q_r/Δp_r.</param>
        public static MotorCharacteristics FromTorqueCurve(double displacement, double noLoadSpeed, double stallTorque, double exponent, double efficiency = 1.0,
            double linearLeakageFraction = DefaultLinearLeakageFraction)
        {
            if (!(noLoadSpeed > 0.0) || !(stallTorque > 0.0) || !(linearLeakageFraction > 0.0))
                throw new ArgumentOutOfRangeException(nameof(noLoadSpeed), "The no-load speed, the stall torque and the linear leakage fraction must be positive.");
            if (!(displacement > 0.0) || !(efficiency > 0.0))
                throw new ArgumentOutOfRangeException(nameof(displacement), "The displacement and the efficiency must be positive.");
            // At the nominal flow every bit of flow that the rotor does not displace leaks: V·(ω₀ − ω) = Q_L(Δp_m), with
            // Δp_m = T/(η·V). The curve gives V·ω₀·(T/T_max)^α for it, hence Q_r = V·ω₀ and Δp_r = T_max/(η·V)
            double referenceLeakage = displacement * noLoadSpeed;
            double referencePressureDrop = stallTorque / (efficiency * displacement);
            return new MotorCharacteristics(displacement, efficiency, linearLeakageFraction * referenceLeakage / referencePressureDrop,
                referenceLeakage, referencePressureDrop, exponent);
        }

        /// <summary>V, volume displaced per radian of relative rotation [m³/rad].</summary>
        public double Displacement { get; }

        /// <summary>η, mechanical efficiency.</summary>
        public double Efficiency { get; }

        /// <summary>C₀ [m³/(s·Pa)].</summary>
        public double LinearLeakage { get; }

        /// <summary>Q_r [m³/s].</summary>
        public double ReferenceLeakage { get; }

        /// <summary>Δp_r [Pa].</summary>
        public double ReferencePressureDrop { get; }

        /// <summary>α.</summary>
        public double Exponent { get; }

        /// <summary>Leakage Q_L(Δp_m) [m³/s] and its slope dQ_L/dΔp_m [m³/(s·Pa)], which is at least C₀.</summary>
        public (double Flow, double Slope) Leakage(double pressureDrop)
        {
            double ratio = Math.Abs(pressureDrop) / ReferencePressureDrop;
            // Q_r·|x|^α with x = Δp/Δp_r, and its slope α·Q_r/Δp_r·|x|^(α−1); Math.Pow(0, α − 1) is 1 for α = 1
            double power = ReferenceLeakage * Math.Pow(ratio, Exponent);
            double slope = LinearLeakage + Exponent * ReferenceLeakage / ReferencePressureDrop * Math.Pow(ratio, Exponent - 1.0);
            return (LinearLeakage * pressureDrop + Math.Sign(pressureDrop) * power, slope);
        }

        /// <summary>Δp_m such that Q_L(Δp_m) equals <paramref name="leakage"/> [Pa], and the slope dQ_L/dΔp_m there.</summary>
        /// <remarks>
        /// Q_L is odd, increasing and convex for Δp_m ≥ 0, and Q_L ≥ C₀·Δp_m there: Newton from |Q|/C₀, an upper bound of
        /// the root, converges monotonically from above.
        /// </remarks>
        public (double PressureDrop, double Slope) PressureDropForLeakage(double leakage)
        {
            if (!double.IsFinite(leakage))
                throw new ArgumentOutOfRangeException(nameof(leakage), "The leakage must be finite.");
            double target = Math.Abs(leakage);
            if (target == 0.0)
                return (0.0, LinearLeakage);
            double x = target / LinearLeakage;
            (double flow, double slope) = Leakage(x);
            for (int iteration = 0; iteration < MaximumIterations; iteration++)
            {
                double residual = flow - target;
                if (residual <= 1e-14 * target)
                    break;
                double next = x - residual / slope;
                if (!(next > 0.0) || !(next < x))
                    next = 0.5 * x;
                x = next;
                (flow, slope) = Leakage(x);
            }
            return (Math.Sign(leakage) * x, slope);
        }

        /// <summary>
        /// Pressure drop of the power section [Pa] for a volumetric flow through it and a relative rotor speed, and the
        /// slope dQ_L/dΔp_m there: Δp_m = Q_L⁻¹(Q − V·ω_rel).
        /// </summary>
        public (double PressureDrop, double LeakageSlope) PressureDrop(double flowRate, double relativeSpeed) =>
            PressureDropForLeakage(flowRate - Displacement * relativeSpeed);

        /// <summary>Torque on the rotor for a pressure drop of the power section [N·m]: η·V·Δp_m.</summary>
        public double Torque(double pressureDrop) => Efficiency * Displacement * pressureDrop;
    }
}
