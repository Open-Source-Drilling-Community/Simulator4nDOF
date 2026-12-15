namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling
{
    /// <summary>
    /// Motion of the string between two states of the mechanics, G^n and G^n+1, at the hydraulic sub-steps
    /// (note D2 section 6): a cubic Hermite interpolation in time of the position and velocity of each lateral
    /// node, so that positions, velocities and accelerations are consistent at every sub-step and the end
    /// positions are exactly those of the mechanics. Between lateral nodes the motion is linear in the reference
    /// position, as in the mechanics. The angular velocity and the lateral displacements, which only enter the
    /// friction corrections of stage 7, are linear in time between the two states.
    /// </summary>
    /// <remarks>
    /// Lateral elements are located by their reference positions. Those shift when the mechanics adds an element
    /// at the top (<c>Solver.AddNewLumpedElement</c>), so a material point is given by its reference position in
    /// the current numbering; <see cref="MaterialDepth"/> converts the reference positions of the hydraulics,
    /// fixed when it was built, with the shift accumulated over the added elements.
    /// </remarks>
    public sealed class StringKinematics
    {
        // Positions, velocities and accelerations of the lateral nodes at the evaluated time
        private double[] position = Array.Empty<double>();
        private double[] velocity = Array.Empty<double>();
        private double[] acceleration = Array.Empty<double>();
        // Angular velocity and lateral displacements from the hole axis of the lateral nodes at the evaluated time
        private double[] angularVelocity = Array.Empty<double>();
        private double[] lateralX = Array.Empty<double>();
        private double[] lateralY = Array.Empty<double>();

        /// <param name="start">State at the start of the outer step.</param>
        public StringKinematics(MechanicalToHydraulic start)
        {
            Start = start ?? throw new ArgumentNullException(nameof(start));
            End = start;
            Evaluate(start.Time);
        }

        /// <summary>State at the start of the interval, G^n.</summary>
        public MechanicalToHydraulic Start { get; private set; }

        /// <summary>State at the end of the interval, G^n+1.</summary>
        public MechanicalToHydraulic End { get; private set; }

        /// <summary>
        /// Reference MD of the mechanics minus the reference MD of the hydraulics: the length the mechanics has added
        /// at the top of the string since the hydraulics was built [m].
        /// </summary>
        public double ReferenceShift { get; private set; }

        /// <summary>Time of the last evaluation [s].</summary>
        public double Time { get; private set; }

        /// <summary>Number of lateral nodes.</summary>
        public int NodeCount => Start.NodeCount;

        /// <summary>The interval [G^n, G^n+1] of the next outer step. G^n is the end of the previous one.</summary>
        public void Advance(MechanicalToHydraulic end)
        {
            ArgumentNullException.ThrowIfNull(end);
            if (end.NodeCount != End.NodeCount)
                throw new InvalidOperationException("The string gained lateral nodes without an event: call Restart after an element is added.");
            if (!(end.Time >= End.Time))
                throw new ArgumentException("The new state of the mechanics is older than the last one.", nameof(end));
            Start = End;
            End = end;
        }

        /// <summary>
        /// Restarts from a state of the mechanics taken right after it added <paramref name="addedLength"/> at the
        /// top of the string, which shifted every reference position by that length.
        /// </summary>
        public void Restart(MechanicalToHydraulic state, double addedLength)
        {
            ArgumentNullException.ThrowIfNull(state);
            if (!(addedLength >= 0.0))
                throw new ArgumentOutOfRangeException(nameof(addedLength));
            Start = state;
            End = state;
            ReferenceShift += addedLength;
            Evaluate(state.Time);
        }

        /// <summary>Reference MD in the numbering of the mechanics of a point whose hydraulic reference is <paramref name="hydraulicReference"/> [m].</summary>
        public double MaterialDepth(double hydraulicReference) => hydraulicReference + ReferenceShift;

        /// <summary>Evaluates the lateral nodes at a time inside the interval (clamped to it).</summary>
        public void Evaluate(double time)
        {
            int count = Start.NodeCount;
            if (position.Length != count)
            {
                position = new double[count];
                velocity = new double[count];
                acceleration = new double[count];
                angularVelocity = new double[count];
                lateralX = new double[count];
                lateralY = new double[count];
            }
            Time = time;
            double duration = End.Time - Start.Time;
            if (!(duration > 0.0))
            {
                // A single state: its values
                Array.Copy(End.MeasuredDepth, position, count);
                Array.Copy(End.Velocity, velocity, count);
                Array.Copy(End.Acceleration, acceleration, count);
                Array.Copy(End.AngularVelocity, angularVelocity, count);
                Array.Copy(End.LateralDisplacementX, lateralX, count);
                Array.Copy(End.LateralDisplacementY, lateralY, count);
                return;
            }
            // Cubic Hermite basis in σ = (t − t_n)/Δt and its first and second derivatives
            double s = Math.Clamp((time - Start.Time) / duration, 0.0, 1.0);
            // Rotation and lateral position, linear in σ
            for (int k = 0; k < count; k++)
            {
                angularVelocity[k] = Start.AngularVelocity[k] + s * (End.AngularVelocity[k] - Start.AngularVelocity[k]);
                lateralX[k] = Start.LateralDisplacementX[k] + s * (End.LateralDisplacementX[k] - Start.LateralDisplacementX[k]);
                lateralY[k] = Start.LateralDisplacementY[k] + s * (End.LateralDisplacementY[k] - Start.LateralDisplacementY[k]);
            }
            double s2 = s * s, s3 = s2 * s;
            double h00 = 2.0 * s3 - 3.0 * s2 + 1.0, h10 = s3 - 2.0 * s2 + s, h01 = -2.0 * s3 + 3.0 * s2, h11 = s3 - s2;
            double d00 = 6.0 * s2 - 6.0 * s, d10 = 3.0 * s2 - 4.0 * s + 1.0, d01 = -6.0 * s2 + 6.0 * s, d11 = 3.0 * s2 - 2.0 * s;
            double a00 = 12.0 * s - 6.0, a10 = 6.0 * s - 4.0, a01 = -12.0 * s + 6.0, a11 = 6.0 * s - 2.0;
            for (int k = 0; k < count; k++)
            {
                double x0 = Start.MeasuredDepth[k], x1 = End.MeasuredDepth[k];
                double v0 = Start.Velocity[k] * duration, v1 = End.Velocity[k] * duration;
                position[k] = h00 * x0 + h10 * v0 + h01 * x1 + h11 * v1;
                velocity[k] = (d00 * x0 + d10 * v0 + d01 * x1 + d11 * v1) / duration;
                acceleration[k] = (a00 * x0 + a10 * v0 + a01 * x1 + a11 * v1) / (duration * duration);
            }
        }

        /// <summary>MD of lateral node k at the evaluated time [m].</summary>
        public double NodeDepth(int k) => position[k];

        /// <summary>Velocity of lateral node k at the evaluated time, positive downwards [m/s].</summary>
        public double NodeVelocity(int k) => velocity[k];

        /// <summary>Acceleration of lateral node k at the evaluated time, positive downwards [m/s²].</summary>
        public double NodeAcceleration(int k) => acceleration[k];

        /// <summary>MD of the bit at the evaluated time [m].</summary>
        public double BitDepth => position[^1];

        /// <summary>MD of the bottom of the hole at the evaluated time, linear in time and never above the bit [m].</summary>
        public double HoleDepth
        {
            get
            {
                double duration = End.Time - Start.Time;
                double s = duration > 0.0 ? Math.Clamp((Time - Start.Time) / duration, 0.0, 1.0) : 1.0;
                return Math.Max(Start.HoleDepth + s * (End.HoleDepth - Start.HoleDepth), BitDepth);
            }
        }

        /// <summary>Poisson's ratio of the pipe.</summary>
        public double PoissonRatio => End.PoissonRatio;

        /// <summary>
        /// Lateral element e and fraction f ∈ [0, 1] of a material point given by its reference MD in the numbering
        /// of the mechanics; outside the string, the end element with f outside [0, 1].
        /// </summary>
        public (int Element, double Fraction) Locate(double materialDepth)
        {
            double[] reference = End.ReferenceDepth;
            int last = reference.Length - 2;
            int e = Array.BinarySearch(reference, materialDepth);
            e = e >= 0 ? Math.Min(e, last) : Math.Clamp(~e - 1, 0, last);
            return (e, (materialDepth - reference[e]) / (reference[e + 1] - reference[e]));
        }

        /// <summary>Fraction of a material point (reference MD in the numbering of the mechanics) inside lateral element e.</summary>
        public double Fraction(int element, double materialDepth)
        {
            double[] reference = End.ReferenceDepth;
            return (materialDepth - reference[element]) / (reference[element + 1] - reference[element]);
        }

        /// <summary>Reference MD of lateral node k in the numbering of the mechanics [m].</summary>
        public double NodeReference(int k) => End.ReferenceDepth[k];

        /// <summary>Axial strain of lateral element e at the evaluated time.</summary>
        public double Strain(int element)
        {
            double[] reference = End.ReferenceDepth;
            return (position[element + 1] - position[element]) / (reference[element + 1] - reference[element]) - 1.0;
        }

        /// <summary>MD of a material point at the evaluated time [m].</summary>
        public double DepthAt(int element, double fraction) => position[element] + fraction * (position[element + 1] - position[element]);

        /// <summary>Velocity of a material point at the evaluated time, positive downwards [m/s].</summary>
        public double VelocityAt(int element, double fraction) => velocity[element] + fraction * (velocity[element + 1] - velocity[element]);

        /// <summary>Acceleration of a material point at the evaluated time, positive downwards [m/s²].</summary>
        public double AccelerationAt(int element, double fraction) => acceleration[element] + fraction * (acceleration[element + 1] - acceleration[element]);

        /// <summary>Angular velocity of the wetted surface at a material point at the evaluated time [rad/s].</summary>
        public double AngularVelocityAt(int element, double fraction) => angularVelocity[element] + fraction * (angularVelocity[element + 1] - angularVelocity[element]);

        /// <summary>
        /// Distance of the pipe axis from the hole axis at a material point at the evaluated time [m]: the norm of the
        /// lateral displacement, which is linear along the lateral element.
        /// </summary>
        public double LateralOffsetAt(int element, double fraction)
        {
            double x = lateralX[element] + fraction * (lateralX[element + 1] - lateralX[element]);
            double y = lateralY[element] + fraction * (lateralY[element + 1] - lateralY[element]);
            return Math.Sqrt(x * x + y * y);
        }
    }
}
