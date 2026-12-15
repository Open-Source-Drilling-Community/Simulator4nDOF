using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Coupling
{
    /// <summary>
    /// What the hydraulics takes from the mechanics at one time level in coupling mode OneWay (stage 6 of the
    /// integration plan, derivation note D2 section 7): the position and motion of the lateral nodes of the
    /// string, their reference positions, Poisson's ratio, and the bit and hole depths.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Lateral node k is a material point of the pipe. Its reference MD is <see cref="ReferenceDepth"/>[k] (the
    /// mechanics' <c>RelativeNodeDepth</c>) and its current MD is the reference plus the axial displacement.
    /// Nodes are listed from the top of the string to the bit. Velocities and accelerations are positive
    /// downwards, along increasing MD. Between two nodes the mechanics interpolates linearly, so the strain is
    /// constant along each lateral element.
    /// </para>
    /// <para>
    /// The values are interpolated here from the axial-torsional nodes with the shape functions of the
    /// mechanics, so that they are those of the state at the moment of the capture (the copies the mechanics
    /// keeps at the lateral nodes are refreshed during its inner steps and can lag the last one).
    /// </para>
    /// </remarks>
    public sealed class MechanicalToHydraulic
    {
        /// <param name="time">Time of the state [s].</param>
        /// <param name="referenceDepth">Reference MD of each lateral node, increasing from the top [m].</param>
        /// <param name="measuredDepth">Current MD of each lateral node [m].</param>
        /// <param name="velocity">Axial velocity of each lateral node, positive downwards [m/s].</param>
        /// <param name="acceleration">Axial acceleration of each lateral node, positive downwards [m/s²].</param>
        /// <param name="poissonRatio">Poisson's ratio of the pipe.</param>
        /// <param name="holeDepth">MD of the bottom of the hole [m].</param>
        /// <param name="bitOnBottom">True while the bit drills.</param>
        public MechanicalToHydraulic(double time, double[] referenceDepth, double[] measuredDepth, double[] velocity, double[] acceleration,
            double poissonRatio, double holeDepth, bool bitOnBottom)
        {
            ArgumentNullException.ThrowIfNull(referenceDepth);
            ArgumentNullException.ThrowIfNull(measuredDepth);
            ArgumentNullException.ThrowIfNull(velocity);
            ArgumentNullException.ThrowIfNull(acceleration);
            int count = referenceDepth.Length;
            if (count < 2 || measuredDepth.Length != count || velocity.Length != count || acceleration.Length != count)
                throw new ArgumentException("The string needs at least two lateral nodes, with one value of each kind per node.");
            for (int k = 1; k < count; k++)
            {
                if (!(referenceDepth[k] > referenceDepth[k - 1]))
                    throw new ArgumentException("The reference depths of the lateral nodes must increase from the top.", nameof(referenceDepth));
                if (!(measuredDepth[k] > measuredDepth[k - 1]))
                    throw new ArgumentException($"The string is folded between lateral nodes {k - 1} and {k}: their MDs do not increase.", nameof(measuredDepth));
            }
            if (!double.IsFinite(time) || !(poissonRatio >= 0.0 && poissonRatio < 0.5) || !double.IsFinite(holeDepth))
                throw new ArgumentException("The time, Poisson's ratio and the hole depth must be valid.");
            Time = time;
            ReferenceDepth = referenceDepth;
            MeasuredDepth = measuredDepth;
            Velocity = velocity;
            Acceleration = acceleration;
            PoissonRatio = poissonRatio;
            // The hole is never shallower than the bit
            HoleDepth = Math.Max(holeDepth, measuredDepth[^1]);
            BitOnBottom = bitOnBottom;
        }

        /// <summary>Time of the state [s].</summary>
        public double Time { get; }

        /// <summary>Reference MD of each lateral node, from the top [m].</summary>
        public double[] ReferenceDepth { get; }

        /// <summary>Current MD of each lateral node [m].</summary>
        public double[] MeasuredDepth { get; }

        /// <summary>Axial velocity of each lateral node, positive downwards [m/s].</summary>
        public double[] Velocity { get; }

        /// <summary>Axial acceleration of each lateral node, positive downwards [m/s²].</summary>
        public double[] Acceleration { get; }

        /// <summary>Poisson's ratio of the pipe, for the radial contraction −ν·ε of a stretched pipe (D2 section 1).</summary>
        public double PoissonRatio { get; }

        /// <summary>MD of the bit, the last lateral node [m].</summary>
        public double BitDepth => MeasuredDepth[^1];

        /// <summary>MD of the bottom of the hole [m].</summary>
        public double HoleDepth { get; }

        /// <summary>True while the bit drills.</summary>
        public bool BitOnBottom { get; }

        /// <summary>Number of lateral nodes.</summary>
        public int NodeCount => ReferenceDepth.Length;

        /// <summary>Captures the state of the mechanics.</summary>
        /// <param name="state">State of the mechanics.</param>
        /// <param name="parameters">Parameters of the mechanics, with the drill-string discretisation.</param>
        /// <param name="time">Time of the state [s].</param>
        public static MechanicalToHydraulic Capture(State state, SimulationParameters parameters, double time)
        {
            ArgumentNullException.ThrowIfNull(state);
            ArgumentNullException.ThrowIfNull(parameters);
            SimulatorDrillString drillString = parameters.Drillstring;
            int count = drillString.RelativeNodeDepth.Count;
            var reference = new double[count];
            var depth = new double[count];
            var velocity = new double[count];
            var acceleration = new double[count];
            // Reference positions from the bit upwards with the element lengths: the same as RelativeNodeDepth for
            // the string as built, and still consistent with the displacements after the mechanics adds elements
            // at the top (ActivateElements gives the new nodes the configured top of string as reference, while
            // State.AddNewLumpedElement gives them the displacement of the old top node less the added length)
            reference[count - 1] = drillString.RelativeNodeDepth[count - 1];
            for (int k = count - 2; k >= 0; k--)
                reference[k] = reference[k + 1] - drillString.ElementLength[k];
            for (int k = 0; k < count; k++)
            {
                // Linear shape functions of the axial-torsional element that holds lateral node k
                depth[k] = reference[k] + drillString.InterpolateToLateral(state.ZDisplacement, k);
                velocity[k] = drillString.InterpolateToLateral(state.ZVelocity, k);
                acceleration[k] = drillString.InterpolateToLateral(state.ZAcceleration, k);
            }
            return new MechanicalToHydraulic(time, reference, depth, velocity, acceleration, drillString.PoissonRatio, state.HoleDepth, state.BitOnBotton);
        }

        /// <summary>
        /// A rigid string: every lateral node moves with the same displacement, velocity and acceleration, for
        /// tests and for a hydraulic model run without the mechanics.
        /// </summary>
        /// <param name="time">Time [s].</param>
        /// <param name="referenceDepth">Reference MD of each lateral node, increasing from the top [m].</param>
        /// <param name="displacement">Axial displacement of the whole string [m].</param>
        /// <param name="velocity">Axial velocity [m/s].</param>
        /// <param name="acceleration">Axial acceleration [m/s²].</param>
        /// <param name="holeDepth">MD of the bottom of the hole [m].</param>
        /// <param name="poissonRatio">Poisson's ratio of the pipe.</param>
        public static MechanicalToHydraulic Rigid(double time, double[] referenceDepth, double displacement, double velocity, double acceleration, double holeDepth, double poissonRatio = 0.28)
        {
            ArgumentNullException.ThrowIfNull(referenceDepth);
            int count = referenceDepth.Length;
            return new MechanicalToHydraulic(time, referenceDepth,
                referenceDepth.Select(r => r + displacement).ToArray(),
                Enumerable.Repeat(velocity, count).ToArray(),
                Enumerable.Repeat(acceleration, count).ToArray(),
                poissonRatio, holeDepth, referenceDepth[^1] + displacement >= holeDepth);
        }
    }
}
