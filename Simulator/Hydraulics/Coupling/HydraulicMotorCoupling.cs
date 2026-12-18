using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.LumpedElements;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling
{
    /// <summary>
    /// The mud motor between the hydraulics and the mechanics in coupling mode TwoWay (stage 9 of the integration plan,
    /// derivation note D4): the hydraulics gives the flow through the motor, the mechanics computes the pressure drop and
    /// the torque from it and from its own rotor speed, and gives back its law of the motor over the step.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The flow Q through the motor comes from the hydraulic state at the start of the outer step, extrapolated linearly
    /// over the step from the two last states: it changes with the compressibility and the inertia of the mud columns,
    /// slowly compared with the rotor. A flow held constant over the step and jumping between steps would jerk a motor
    /// that leaks little, whose rotor follows Q/V within a fraction of a millisecond. The pressure drop
    /// Δp_m = Q_L⁻¹(Q − V·ω_rel) and the torque T = η·V·Δp_m then follow the rotor at every inner step, without lag. Their
    /// slope dT/dω_rel = −η·V²/Q_L'(Δp_m) can be large (a motor with little leakage holds its speed stiffly), so the rotor
    /// is advanced implicitly in its own torque (<see cref="Solver"/>).
    /// </para>
    /// <para>
    /// The hydraulics then advances over the same outer step with the law of the motor as the mechanics saw it over the
    /// step (<see cref="Interface"/>): Δp_m = Δp̄ + Z·(Q − Q̄), with Δp̄ = T̄/(η·V) the mean pressure drop of the torque, Q̄
    /// the mean flow the mechanics took, and Z the rise of Δp̄ with Q̄ in the mechanics. A flow Q̄ + δQ would have gone
    /// either into the leakage or into accelerating the rotor, which, starting at the speed it had, would have turned on
    /// average by η·V·δΔp·Δt/(2I) faster: δQ = (Q_L' + η·V²·Δt/(2I))·δΔp, so Z = 1/(Q_L'(Δp̄) + η·V²·Δt/(2I)).
    /// </para>
    /// <para>
    /// Two simpler interfaces fail (note D4). Solving Δp_m from the mean rotor speed in the hydraulics magnifies the
    /// disagreement of the two sides about the flow by 1/Q_L': several bar for 0.05 L/s in the test well, and the coupled
    /// solution then depends on the step. Imposing Δp̄ alone (Z = 0) leaves out the inertia of the rotor, which the
    /// hydraulics feels as an inertance I/(η·V²) of the mud: lagged by a step, it makes the classic added-mass
    /// instability of partitioned coupling, which grows as the step shrinks.
    /// </para>
    /// </remarks>
    public sealed class HydraulicMotorCoupling
    {
        // Integrals of the relative rotor speed [rad], of the motor torque [N·m·s] and of the flow the mechanics took [m³]
        // over the current outer step, and the time they cover [s]
        private double angle;
        private double impulse;
        private double volume;
        private double lastTorque;
        private double duration;
        private double lastSpeed;
        // Flow at the start of the step and its rate of change, from the two last hydraulic states [m³/s, m³/s²]
        private double startFlowRate;
        private double flowRateSlope;
        private double previousFlowRate = double.NaN;
        private double previousTime = double.NaN;

        /// <param name="characteristics">The motor law, the same as that of the hydraulic motor element.</param>
        /// <param name="rotorInertia">Moment of inertia of the rotor about its axis of the rotor equation [kg·m²].</param>
        public HydraulicMotorCoupling(MotorCharacteristics characteristics, double rotorInertia)
        {
            Characteristics = characteristics ?? throw new ArgumentNullException(nameof(characteristics));
            if (!(rotorInertia > 0.0) || !double.IsFinite(rotorInertia))
                throw new ArgumentOutOfRangeException(nameof(rotorInertia), "The rotor inertia must be positive and finite.");
            RotorInertia = rotorInertia;
        }

        /// <summary>The motor law.</summary>
        public MotorCharacteristics Characteristics { get; }

        /// <summary>Moment of inertia of the rotor [kg·m²].</summary>
        public double RotorInertia { get; }

        /// <summary>Volumetric flow through the motor at the current time of the outer step [m³/s].</summary>
        public double FlowRate => startFlowRate + flowRateSlope * duration;

        /// <summary>Pressure drop of the power section at the last torque evaluation [Pa].</summary>
        public double PressureDrop { get; private set; }

        /// <summary>Starts an outer step: takes the flow through the motor from the hydraulic state.</summary>
        public void Update(HydraulicModel model)
        {
            ArgumentNullException.ThrowIfNull(model);
            if (!model.HasFailed)
            {
                // At the density the motor element uses, so that both sides convert the same mass rate into the same flow
                double flowRate = model.MotorMassRate / model.MotorDensity;
                double time = model.Time;
                // The slope of the two last states; none at the start, after a failure or without time between them
                flowRateSlope = double.IsFinite(previousFlowRate) && time > previousTime ? (flowRate - previousFlowRate) / (time - previousTime) : 0.0;
                startFlowRate = flowRate;
                previousFlowRate = flowRate;
                previousTime = time;
            }
            else
            {
                flowRateSlope = 0.0;
            }
            angle = 0.0;
            impulse = 0.0;
            volume = 0.0;
            duration = 0.0;
        }

        /// <summary>Sets the flow through the motor directly [m³/s], for tests and for a start before the hydraulics.</summary>
        public void SetFlowRate(double flowRate)
        {
            if (!double.IsFinite(flowRate))
                throw new ArgumentOutOfRangeException(nameof(flowRate), "The flow rate must be finite.");
            startFlowRate = flowRate;
            flowRateSlope = 0.0;
        }

        /// <summary>Torque on the rotor at a relative rotor speed [N·m], and its slope dT/dω_rel ≤ 0 [N·m·s].</summary>
        public (double Torque, double Slope) Torque(double relativeSpeed)
        {
            (double pressureDrop, double leakageSlope) = Characteristics.PressureDrop(FlowRate, relativeSpeed);
            PressureDrop = pressureDrop;
            double v = Characteristics.Displacement;
            return (Characteristics.Torque(pressureDrop), -Characteristics.Efficiency * v * v / leakageSlope);
        }

        /// <summary>Adds an inner step of the rotor, at the mean relative speed over it and the motor torque of the step.</summary>
        public void Accumulate(double relativeSpeed, double timeStep, double torque = 0.0)
        {
            // The flow at the middle of the step, exact for the linear extrapolation
            volume += (startFlowRate + flowRateSlope * (duration + 0.5 * timeStep)) * timeStep;
            angle += relativeSpeed * timeStep;
            impulse += torque * timeStep;
            duration += timeStep;
            lastSpeed = relativeSpeed;
            lastTorque = torque;
        }

        /// <summary>Mean pressure drop of the power section over the outer step so far [Pa]: T̄/(η·V).</summary>
        public double MeanPressureDrop => (duration > 0.0 ? impulse / duration : lastTorque) / (Characteristics.Efficiency * Characteristics.Displacement);

        /// <summary>Mean flow through the motor that the mechanics took over the outer step so far [m³/s].</summary>
        public double MeanFlowRate => duration > 0.0 ? volume / duration : FlowRate;

        /// <summary>
        /// The motor as the mechanics saw it over the outer step so far, for the hydraulics over the same step:
        /// Δp_m = Δp̄ + Z·(Q − Q̄), with Z = 1/(Q_L'(Δp̄) + η·V²·Δt/(2I)).
        /// </summary>
        public MotorInterfaceLaw Interface
        {
            get
            {
                double meanPressureDrop = MeanPressureDrop;
                double v = Characteristics.Displacement;
                double rotor = Characteristics.Efficiency * v * v * duration / (2.0 * RotorInertia);
                return new MotorInterfaceLaw(meanPressureDrop, MeanFlowRate, 1.0 / (Characteristics.Leakage(meanPressureDrop).Slope + rotor));
            }
        }

        /// <summary>Mean relative rotor speed over the outer step so far [rad/s]; the last speed when no step was taken.</summary>
        public double MeanRelativeSpeed => duration > 0.0 ? angle / duration : lastSpeed;
    }
}
