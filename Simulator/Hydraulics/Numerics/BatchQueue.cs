using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Numerics
{
    /// <summary>
    /// The fluid of a conduit as a sequence of batches from its inlet to its outlet, each a mass of one composition
    /// (Lagrangian batch tracking, stage 11 of the integration plan). Without slip every interface between two batches
    /// is a material surface, so the mass between the inlet and an interface changes only by what crosses the inlet:
    /// mass enters and leaves at the two ends, and the interfaces stay sharp, with no numerical diffusion.
    /// </summary>
    /// <remarks>
    /// <para>
    /// A batch pushed at an end with the composition of the batch already there joins it. Batches are only mixed when a
    /// batch falls below <see cref="NegligibleMassFraction"/> of the content, or when there are more than
    /// <see cref="MaximumCount"/>: the two neighbours whose merge moves the least mass of any fluid are then merged,
    /// mass-weighted, so that slices of nearly one composition join before a front is touched. Every operation
    /// conserves the mass of each fluid exactly, up to round-off.
    /// </para>
    /// <para>
    /// Storage is a ring buffer of batch masses and compositions (K mass fractions each), grown by doubling, so that a
    /// time step allocates nothing once the buffer has its size (design principle 6).
    /// </para>
    /// </remarks>
    public sealed class BatchQueue
    {
        /// <summary>A batch lighter than this fraction of the content is merged into a neighbour.</summary>
        public const double NegligibleMassFraction = 1e-12;

        /// <summary>Largest number of batches kept; beyond it the two most alike neighbours are merged.</summary>
        public const int MaximumCount = 64;

        private readonly int fluidCount;
        private double[] mass;
        private double[] composition;
        private int head;
        private int count;

        /// <param name="fluidCount">Number of fluids K.</param>
        public BatchQueue(int fluidCount)
        {
            if (fluidCount < 1)
                throw new ArgumentOutOfRangeException(nameof(fluidCount));
            this.fluidCount = fluidCount;
            mass = new double[8];
            composition = new double[8 * fluidCount];
        }

        /// <summary>Number of batches.</summary>
        public int Count => count;

        /// <summary>Number of fluids K.</summary>
        public int FluidCount => fluidCount;

        /// <summary>Total mass of the batches [kg].</summary>
        public double TotalMass
        {
            get
            {
                double sum = 0.0;
                for (int b = 0; b < count; b++)
                    sum += mass[Slot(b)];
                return sum;
            }
        }

        /// <summary>Mass of batch <paramref name="batch"/>, counted from the inlet [kg].</summary>
        public double MassAt(int batch) => mass[Slot(batch)];

        /// <summary>Composition of batch <paramref name="batch"/>, counted from the inlet.</summary>
        public ReadOnlySpan<double> CompositionAt(int batch) => composition.AsSpan(Slot(batch) * fluidCount, fluidCount);

        /// <summary>Adds the mass of each fluid held by the batches to <paramref name="sums"/> [kg].</summary>
        public void AddComponentMasses(Span<double> sums)
        {
            for (int b = 0; b < count; b++)
            {
                int slot = Slot(b);
                for (int k = 0; k < fluidCount; k++)
                    sums[k] += mass[slot] * composition[slot * fluidCount + k];
            }
        }

        /// <summary>Removes every batch.</summary>
        public void Clear()
        {
            head = 0;
            count = 0;
        }

        /// <summary>Multiplies the mass of every batch by <paramref name="factor"/> &gt; 0; the compositions stay.</summary>
        public void Scale(double factor)
        {
            if (!(factor > 0.0) || double.IsInfinity(factor))
                throw new ArgumentOutOfRangeException(nameof(factor), "The factor must be positive and finite.");
            for (int b = 0; b < count; b++)
                mass[Slot(b)] *= factor;
        }

        /// <summary>Adds a batch at the inlet or the outlet; it joins the batch there when that has the same composition.</summary>
        public void Push(bool atInlet, double batchMass, ReadOnlySpan<double> batchComposition)
        {
            if (!(batchMass > 0.0))
                return;
            if (count > 0)
            {
                int end = Slot(atInlet ? 0 : count - 1);
                Span<double> endComposition = composition.AsSpan(end * fluidCount, fluidCount);
                if (FluidSet.Same(endComposition, batchComposition))
                {
                    // The same fluid: one batch, mass-weighted, so the mass of each fluid is kept exactly
                    FluidSet.Mix(mass[end], endComposition, batchMass, batchComposition, endComposition);
                    mass[end] += batchMass;
                    return;
                }
            }
            if (count == mass.Length)
                Grow();
            if (atInlet)
                head = (head - 1 + mass.Length) % mass.Length;
            int slot = atInlet ? head : Slot(count);
            count++;
            mass[slot] = batchMass;
            batchComposition.CopyTo(composition.AsSpan(slot * fluidCount, fluidCount));
        }

        /// <summary>
        /// Removes <paramref name="removedMass"/> from the inlet or the outlet, batch after batch, and writes the
        /// mass-weighted composition of what was removed into <paramref name="removedComposition"/>.
        /// </summary>
        /// <returns>The mass removed: less than asked only when the queue holds less.</returns>
        public double Pop(bool atInlet, double removedMass, Span<double> removedComposition)
        {
            removedComposition.Clear();
            double taken = 0.0;
            double remaining = removedMass;
            while (remaining > 0.0 && count > 0)
            {
                int end = Slot(atInlet ? 0 : count - 1);
                double take = Math.Min(remaining, mass[end]);
                for (int k = 0; k < fluidCount; k++)
                    removedComposition[k] += take * composition[end * fluidCount + k];
                taken += take;
                remaining -= take;
                mass[end] -= take;
                if (mass[end] <= 0.0)
                {
                    // The batch is used up
                    if (atInlet)
                        head = (head + 1) % mass.Length;
                    count--;
                }
            }
            if (taken > 0.0)
            {
                for (int k = 0; k < fluidCount; k++)
                    removedComposition[k] /= taken;
            }
            else if (count > 0)
            {
                // Nothing to take: the composition at that end
                CompositionAt(atInlet ? 0 : count - 1).CopyTo(removedComposition);
            }
            return taken;
        }

        /// <summary>
        /// Merges into a neighbour every batch lighter than <see cref="NegligibleMassFraction"/> of the content, and the
        /// neighbours that differ least while there are more than <see cref="MaximumCount"/>.
        /// </summary>
        public void Compact()
        {
            if (count < 2)
                return;
            double threshold = NegligibleMassFraction * TotalMass;
            for (int b = 0; b < count && count > 1;)
            {
                if (mass[Slot(b)] < threshold)
                {
                    MergeIntoNeighbour(b);
                    continue;
                }
                b++;
            }
            while (count > MaximumCount)
            {
                // The two neighbours whose merge mixes the least: the smaller mass times the distance of the compositions,
                // the mass of fluids that changes place, so that batches of nearly one composition join before a front does
                int best = 0;
                double bestCost = double.PositiveInfinity;
                for (int b = 0; b < count - 1; b++)
                {
                    double cost = Math.Min(mass[Slot(b)], mass[Slot(b + 1)]) * Distance(b, b + 1);
                    if (cost < bestCost)
                    {
                        bestCost = cost;
                        best = b;
                    }
                }
                Merge(best + 1, best);
            }
        }

        /// <summary>Sum of the absolute differences of the mass fractions of two batches.</summary>
        private double Distance(int a, int b)
        {
            int slotA = Slot(a) * fluidCount, slotB = Slot(b) * fluidCount;
            double sum = 0.0;
            for (int k = 0; k < fluidCount; k++)
                sum += Math.Abs(composition[slotA + k] - composition[slotB + k]);
            return sum;
        }

        /// <summary>Merges batch <paramref name="batch"/> into its lighter neighbour, mass-weighted, and closes the gap.</summary>
        private void MergeIntoNeighbour(int batch)
        {
            int neighbour = batch == 0 ? 1
                : batch == count - 1 ? count - 2
                : mass[Slot(batch - 1)] <= mass[Slot(batch + 1)] ? batch - 1 : batch + 1;
            Merge(batch, neighbour);
        }

        /// <summary>Merges batch <paramref name="batch"/> into its neighbour <paramref name="neighbour"/>, mass-weighted, and closes the gap.</summary>
        private void Merge(int batch, int neighbour)
        {
            int from = Slot(batch), to = Slot(neighbour);
            Span<double> target = composition.AsSpan(to * fluidCount, fluidCount);
            FluidSet.Mix(mass[to], target, mass[from], composition.AsSpan(from * fluidCount, fluidCount), target);
            mass[to] += mass[from];
            // Close the gap: shift the batches after it one place towards the inlet
            for (int b = batch; b < count - 1; b++)
            {
                int slot = Slot(b), next = Slot(b + 1);
                mass[slot] = mass[next];
                Array.Copy(composition, next * fluidCount, composition, slot * fluidCount, fluidCount);
            }
            count--;
        }

        /// <summary>Physical slot of batch <paramref name="batch"/>, counted from the inlet.</summary>
        private int Slot(int batch) => (head + batch) % mass.Length;

        /// <summary>Doubles the buffer, the batches in order from slot 0.</summary>
        private void Grow()
        {
            var newMass = new double[2 * mass.Length];
            var newComposition = new double[2 * mass.Length * fluidCount];
            for (int b = 0; b < count; b++)
            {
                int slot = Slot(b);
                newMass[b] = mass[slot];
                Array.Copy(composition, slot * fluidCount, newComposition, b * fluidCount, fluidCount);
            }
            mass = newMass;
            composition = newComposition;
            head = 0;
        }
    }
}
