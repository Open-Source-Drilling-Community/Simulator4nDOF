namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Sticking of a fluid with a yield stress in the conduits (decision D18 of the rheology plans).
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Split.</b> The friction force is F_w(u) = F_v(u) + Σ_k J_k·sgn(u − u_k). F_v is continuous and enters the
    /// characteristics as before. J_k is the yield force of a piece, 4τ_y/D_h, and u_k the velocity at which its fluid
    /// sticks: 0 between walls at rest, the clinging velocity where the string moves. At u = u_k the sign becomes any share
    /// σ_k in [−1, 1], the one that keeps the fluid there.
    /// </para>
    /// <para>
    /// <b>Reaction.</b> Each interval gets one yield force R_j = Σ_k J_k·σ_k per step, from its momentum balance with that
    /// force at the new level:
    /// ρ̄·(u′ − ū_j)/Δt = H_j/Δs_j + (p_j − p_j+1)/Δs_j + F_frame − F̄_v − Σ_k J_k·sgn(u′ − u_k).
    /// The equation has one solution, since its left-hand side minus its right-hand side increases with u′. The fluid sticks
    /// when u′ is one of the u_k. Both characteristics whose feet lie in the interval carry R_j.
    /// </para>
    /// <para>
    /// <b>Why per interval.</b> At rest, R_j then equals the pressure gradient that is not balanced by gravity, in both
    /// characteristics of the interval, so that any pressure profile within the yield gradient stays as it is, to round-off.
    /// A reaction per grid point can only hold a uniform gradient: the pressures of its neighbours average out without flow.
    /// The nodes need no change, since the reaction is known before they are solved.
    /// </para>
    /// </remarks>
    public sealed partial class ConduitBranch
    {
        // The jumps of the intervals: interval j owns yieldSlot[j] … yieldSlot[j+1] − 1, one per piece of the interval, or one
        // for its nominal cross-section. The force is that at the start (point j) and the end (point j + 1) of the interval
        private readonly int[] yieldSlot;
        private double[] yieldAtStart;
        private double[] yieldAtEnd;
        private double[] yieldVelocity;
        private double[] yieldShare;
        // R_j [N/m³], and whether it and the shares belong to a step of the current state
        private readonly double[] yieldReaction;
        private bool yieldReactionCurrent;
        // True when a law reported a yield stress at the current level; without one, nothing here runs
        private bool hasYield;

        /// <summary>
        /// Share of the yield stress that acts on the fluid at an abscissa, in [−1, 1]: ±1 where it slips, in between where it
        /// sticks. It is that of the last time step. Null when the fluid has no yield stress or no step has been taken.
        /// </summary>
        public double? YieldShareAt(double s)
        {
            if (!hasYield || !yieldReactionCurrent)
                return null;
            int j = Array.BinarySearch(abscissa, s);
            j = Math.Clamp(j >= 0 ? j : ~j - 1, 0, intervalCount - 1);
            // The piece that holds s, from the lengths of the pieces in the interval
            int slot = yieldSlot[j], last = yieldSlot[j + 1] - 1;
            if (last > slot && segmentStart != null && segmentStart[j + 1] - segmentStart[j] == last - slot + 1)
            {
                double end = abscissa[j];
                for (int k = segmentStart[j]; slot < last; k++, slot++)
                {
                    end += segmentBuffer[k].Length;
                    if (s <= end)
                        break;
                }
            }
            return yieldShare[slot];
        }

        /// <summary>True when the fluid of an interval stuck to its walls in the last time step.</summary>
        public bool IsStuck(int interval)
        {
            if (!hasYield || !yieldReactionCurrent)
                return false;
            for (int k = yieldSlot[interval]; k < yieldSlot[interval + 1]; k++)
            {
                if (YieldForceOf(interval, k) > 0.0 && Math.Abs(yieldShare[k]) < 1.0)
                    return true;
            }
            return false;
        }

        /// <summary>Gives every interval its slots, as many as it has pieces; true when their layout changed.</summary>
        private bool LayoutYieldSlots()
        {
            bool changed = false;
            int next = 0;
            for (int j = 0; j < intervalCount; j++)
            {
                next += segmentStart == null ? 1 : Math.Max(segmentStart[j + 1] - segmentStart[j], 1);
                changed |= yieldSlot[j + 1] != next;
                yieldSlot[j + 1] = next;
            }
            if (next > yieldAtStart.Length)
            {
                int length = Math.Max(next, 2 * yieldAtStart.Length);
                Array.Resize(ref yieldAtStart, length);
                Array.Resize(ref yieldAtEnd, length);
                Array.Resize(ref yieldVelocity, length);
                Array.Resize(ref yieldShare, length);
                if (gel != null)
                {
                    Array.Resize(ref gelForceAtStart, length);
                    Array.Resize(ref gelForceAtEnd, length);
                }
            }
            return changed;
        }

        /// <summary>Clears the yield forces that grid point i contributes to the intervals on its two sides.</summary>
        private void ClearPointYield(int i)
        {
            if (i > 0)
                Array.Clear(yieldAtEnd, yieldSlot[i - 1], yieldSlot[i] - yieldSlot[i - 1]);
            if (i < intervalCount)
                Array.Clear(yieldAtStart, yieldSlot[i], yieldSlot[i + 1] - yieldSlot[i]);
            if (gel == null)
                return;
            if (i > 0)
                Array.Clear(gelForceAtEnd!, yieldSlot[i - 1], yieldSlot[i] - yieldSlot[i - 1]);
            if (i < intervalCount)
                Array.Clear(gelForceAtStart!, yieldSlot[i], yieldSlot[i + 1] - yieldSlot[i]);
        }

        /// <summary>Divides the yield forces that a mixture summed at grid point i by the volume of its fluids.</summary>
        private void NormalizePointYield(int i, double volume)
        {
            if (!hasYield)
                return;
            for (int k = i > 0 ? yieldSlot[i - 1] : 0; i > 0 && k < yieldSlot[i]; k++)
                yieldAtEnd[k] /= volume;
            for (int k = yieldSlot[i]; i < intervalCount && k < yieldSlot[i + 1]; k++)
                yieldAtStart[k] /= volume;
            if (gel == null)
                return;
            for (int k = i > 0 ? yieldSlot[i - 1] : 0; i > 0 && k < yieldSlot[i]; k++)
                gelForceAtEnd![k] /= volume;
            for (int k = yieldSlot[i]; i < intervalCount && k < yieldSlot[i + 1]; k++)
                gelForceAtStart![k] /= volume;
        }

        /// <summary>
        /// Books a jump of the friction of interval <paramref name="interval"/>, evaluated at grid point i, and returns the
        /// friction force without it.
        /// </summary>
        /// <param name="i">Grid point: the start or the end of the interval.</param>
        /// <param name="interval">Interval.</param>
        /// <param name="piece">Index of the piece within the interval.</param>
        /// <param name="jump">The jump, at the velocities of the piece.</param>
        /// <param name="weight">Weight of the piece and the fluid in the force of the interval.</param>
        /// <param name="velocityScale">Velocity of the interval over that of the piece.</param>
        private void AddPointYield(int i, int interval, int piece, in YieldForce jump, double weight, double velocityScale)
        {
            if (!(jump.Magnitude > 0.0))
                return;
            hasYield = true;
            int slot = yieldSlot[interval] + piece;
            (i == interval ? yieldAtStart : yieldAtEnd)[slot] += weight * jump.Magnitude;
            if (gel != null && gellingFluid)
                (i == interval ? gelForceAtStart! : gelForceAtEnd!)[slot] += weight * jump.PerStress;
            yieldVelocity[slot] = jump.Velocity * velocityScale;
        }

        /// <summary>The yield forces of a step, R_j, from the momentum balance of every interval.</summary>
        private void ComputeYieldReactions(double timeStep)
        {
            for (int j = 0; j < intervalCount; j++)
            {
                double meanDensity = 0.5 * (density[j] + density[j + 1]);
                double mobility = timeStep / meanDensity;
                // Everything but the yield force, on the fluid of the interval at the current level
                double drive = hydrostaticGradient[j] + (pressure[j] - pressure[j + 1]) / intervalLength[j]
                    - 0.5 * (frictionRight[j] + frictionLeft[j + 1]);
                if (frameForce != null)
                    drive += 0.5 * (frameForce[j] + frameForce[j + 1]);
                // The velocity it would give without the yield force
                double free = 0.5 * (velocityRight[j] + velocityLeft[j + 1]) + mobility * drive;
                yieldReaction[j] = SolveYield(j, free, mobility);
            }
            yieldReactionCurrent = true;
        }

        /// <summary>
        /// Solves u′ + m·Σ_k J_k·sgn(u′ − u_k) = u_free over the slots of an interval, sets their shares and returns
        /// Σ_k J_k·σ_k [N/m³].
        /// </summary>
        private double SolveYield(int interval, double free, double mobility)
        {
            int first = yieldSlot[interval], end = yieldSlot[interval + 1];
            // Is u′ = u_k for one of the jumps? Then the others act with their full force, and those at u_k together with the
            // share that is missing. Otherwise each jump lies wholly on one side of the solution
            for (int k = first; k < end; k++)
            {
                double at = yieldVelocity[k];
                double here = 0.0, others = 0.0;
                for (int i = first; i < end; i++)
                {
                    double force = YieldForceOf(interval, i);
                    if (yieldVelocity[i] == at)
                        here += force;
                    else
                        others += at > yieldVelocity[i] ? force : -force;
                }
                double needed = (free - at) / mobility - others;
                if (Math.Abs(needed) <= here)
                {
                    double share = here > 0.0 ? needed / here : 0.0;
                    for (int i = first; i < end; i++)
                        yieldShare[i] = yieldVelocity[i] == at ? share : Math.Sign(at - yieldVelocity[i]);
                    return needed + others;
                }
                yieldShare[k] = Math.Sign(needed);
            }
            double sum = 0.0;
            for (int k = first; k < end; k++)
                sum += YieldForceOf(interval, k) * yieldShare[k];
            return sum;
        }

        /// <summary>
        /// The yield force of interval j that goes with the current velocities [N/m³]: that of the last step, or the full force
        /// against the flow in a state that no step has reached yet.
        /// </summary>
        private double CurrentYieldReaction(int interval)
        {
            if (!hasYield)
                return 0.0;
            if (yieldReactionCurrent)
                return yieldReaction[interval];
            double mean = 0.5 * (velocityRight[interval] + velocityLeft[interval + 1]);
            double sum = 0.0;
            for (int k = yieldSlot[interval]; k < yieldSlot[interval + 1]; k++)
                sum += YieldForceOf(interval, k) * Math.Sign(mean - yieldVelocity[k]);
            return sum;
        }
    }
}
