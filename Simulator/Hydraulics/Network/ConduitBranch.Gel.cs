using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;
using OSDC.DotnetLibraries.Drilling.Rheology;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// Gel strength of the drilling fluid in the conduits, on top of the sticking of <c>ConduitBranch.Yield.cs</c>.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Force.</b> Each interval holds a gel state, whose strength τ_g adds to the yield stress in its yield force,
    /// J_k = 4(τ_y + τ_g)/D_h. The rest of the friction does not change. A mud that does not stick (no yield stress, or a
    /// friction law that reports no jump) has no yield force to add to, and does not gel.
    /// </para>
    /// <para>
    /// <b>Rest and flow.</b> The gel builds up in an interval while its shear rate is below <see cref="GelSettings.RestingShearRate"/>,
    /// and breaks down otherwise. Rotation and axial motion of the string shear the mud as flow does. The limit is not zero because
    /// a well bleeds off for minutes after a pump stop, far too slowly to break a gel.
    /// </para>
    /// <para>
    /// <b>Transport.</b> The state moves with the mud, first order upwind. Mud from the pump, the outlet or a lumped passage (bit
    /// nozzles, motor) enters without gel. The short lumped passages have no gel of their own. With several fluids, only the
    /// drilling fluid gels, in proportion to its volume.
    /// </para>
    /// </remarks>
    public sealed partial class ConduitBranch
    {
        private readonly GelSettings? gel;
        // Per interval: the state, that of the next level, and the strength [Pa]
        private readonly GelState[]? gelState;
        private readonly GelState[]? nextGelState;
        private readonly double[]? gelStrength;
        // Per yield slot: the yield force of 1 Pa of gel, at the start and the end of the interval [1/m]
        private double[]? gelForceAtStart;
        private double[]? gelForceAtEnd;
        // False while the friction of a fluid that does not gel is evaluated (stage 11)
        private bool gellingFluid = true;
        // Gel of the mud that enters at the ends
        private GelState inletGel, outletGel;

        /// <summary>True when the drilling fluid gels.</summary>
        internal bool CarriesGel => gel != null;

        /// <summary>Gel state of an interval; none without gelling.</summary>
        public GelState GelStateOf(int interval) => gelState == null ? default : gelState[interval];

        /// <summary>Gel state at an abscissa: that of its interval.</summary>
        internal GelState GelStateAt(double s) => gelState == null ? default : gelState[IntervalAt(s)];

        /// <summary>Gel strength at an abscissa, on top of the yield stress [Pa]; 0 without gelling.</summary>
        public double GelStrengthAt(double s)
        {
            if (gelStrength == null)
                return 0.0;
            int j = IntervalAt(s);
            return gelStrength[j] * (intervalComposition == null ? 1.0 : intervalComposition[j * fluidCount]);
        }

        private int IntervalAt(double s)
        {
            int j = Array.BinarySearch(abscissa, s);
            return Math.Clamp(j >= 0 ? j : ~j - 1, 0, intervalCount - 1);
        }

        /// <summary>Sets the gel state of every interval, for example when an event of stage 6 rebuilds the branch.</summary>
        internal void SetGelStates(Func<int, GelState> stateOf)
        {
            for (int j = 0; gelState != null && j < intervalCount; j++)
            {
                gelState[j] = stateOf(j);
                gelStrength![j] = gel!.Strength(gelState[j], midTemperature[j]);
            }
        }

        /// <summary>A new state starts with a mud without gel.</summary>
        private void ClearGel()
        {
            if (gelState == null)
                return;
            Array.Clear(gelState);
            Array.Clear(gelStrength!);
        }

        /// <summary>Gel of the mud that enters at an end in the coming step.</summary>
        internal void SetInflowGel(FlowPathEnd end, GelState state)
        {
            if (end == FlowPathEnd.Inlet)
                inletGel = state;
            else
                outletGel = state;
        }

        /// <summary>
        /// Moves the gel over a step with the velocities at its start, and lets it build up or break down. Before
        /// <see cref="Commit"/>, while the layout of the slots is that of the step.
        /// </summary>
        internal void AdvanceGel(double timeStep)
        {
            GelModel model = gel!.Model;
            // The same factors for every interval that flows
            GelState kept = model.Flow(new GelState(1.0, 1.0), timeStep);
            for (int j = 0; j < intervalCount; j++)
            {
                GelState state = gelState![j];
                double share = velocityRight[j] * timeStep / intervalLength[j];
                if (share > 0.0)
                    state = Mix(state, j > 0 ? gelState[j - 1] : inletGel, share);
                share = -velocityLeft[j + 1] * timeStep / intervalLength[j];
                if (share > 0.0)
                    state = Mix(state, j < intervalCount - 1 ? gelState[j + 1] : outletGel, share);
                nextGelState![j] = IsResting(j) ? model.Rest(state, timeStep) : new GelState(state.Fast * kept.Fast, state.Slow * kept.Slow);
            }
            Array.Copy(nextGelState!, gelState!, intervalCount);
            for (int j = 0; j < intervalCount; j++)
                gelStrength![j] = gel.Strength(gelState![j], midTemperature[j]);
        }

        private static GelState Mix(GelState state, GelState entering, double share) =>
            new(state.Fast + share * (entering.Fast - state.Fast), state.Slow + share * (entering.Slow - state.Slow));

        /// <summary>
        /// True when the mud of an interval has a yield stress and is sheared by less than <see cref="GelSettings.RestingShearRate"/>
        /// in every piece: 8|u|/D_h from its own velocity plus the surface speed of the string over the gap.
        /// </summary>
        private bool IsResting(int interval)
        {
            if (!hasYield)
                return false;
            double gelling = 0.0;
            for (int k = yieldSlot[interval]; k < yieldSlot[interval + 1]; k++)
                gelling += gelForceAtStart![k] + gelForceAtEnd![k];
            if (!(gelling > 0.0))
                return false;
            double speed = 0.5 * Math.Abs(velocityRight[interval] + velocityLeft[interval + 1]);
            if (segmentStart == null || segmentStart[interval + 1] == segmentStart[interval])
                return 2.0 * speed * (Geometry.InnerPerimeter + Geometry.OuterPerimeter) / Geometry.Area <= GelSettings.RestingShearRate;
            for (int k = segmentStart[interval]; k < segmentStart[interval + 1]; k++)
            {
                ref readonly FrictionSegment segment = ref segmentBuffer[k];
                bool annulus = segment.CrossSection == FlowGeometry.Annulus && segment.InnerDiameter > 0.0;
                double hydraulicDiameter = segment.OuterDiameter - (annulus ? segment.InnerDiameter : 0.0);
                double rate = 8.0 * speed * intervalArea[interval] / segment.FlowArea / hydraulicDiameter;
                if (annulus)
                    rate += (Math.Abs(segment.InnerWallVelocity) + 0.5 * segment.InnerDiameter * Math.Abs(segment.AngularVelocity)) / (0.5 * hydraulicDiameter);
                if (!(rate <= GelSettings.RestingShearRate))
                    return false;
            }
            return true;
        }

        /// <summary>Yield force of a slot of an interval, with the gel [N/m³].</summary>
        private double YieldForceOf(int interval, int slot)
        {
            double force = 0.5 * (yieldAtStart[slot] + yieldAtEnd[slot]);
            return gelStrength == null ? force : force + gelStrength[interval] * 0.5 * (gelForceAtStart![slot] + gelForceAtEnd![slot]);
        }
    }
}
