namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network
{
    /// <summary>
    /// The heat balance of a network with a transient temperature (stage 12): the heat it holds and the heat that crossed its
    /// boundaries or was generated in it since the state was set. With a constant c_p,
    /// ΔFluidHeat + ΔRockHeat = ExternalHeat + RockOuterHeat + DissipatedHeat + CompressionHeat, to the error of the
    /// advection, which is not conservative, and of the mass balance of the hydraulic scheme.
    /// </summary>
    public sealed class NetworkHeatBalance
    {
        private readonly Func<double> fluidHeat;
        private readonly Func<double> rockHeat;

        internal NetworkHeatBalance(Func<double> fluidHeat, Func<double> rockHeat)
        {
            this.fluidHeat = fluidHeat;
            this.rockHeat = rockHeat;
        }

        /// <summary>Heat content of the fluid relative to 0 K, Σ m·c_p·T over the conduits and the node storages [J].</summary>
        public double FluidHeat => fluidHeat();

        /// <summary>Heat content of the rock around the well relative to 0 K [J]; 0 with a fixed wall temperature.</summary>
        public double RockHeat => rockHeat();

        /// <summary>Heat carried in by the external flows (the pumps) less the heat carried out (the returns) [J].</summary>
        public double ExternalHeat { get; internal set; }

        /// <summary>Heat that entered the rock through its outer radius, or the fluid from a wall at fixed temperature [J].</summary>
        public double RockOuterHeat { get; internal set; }

        /// <summary>Heat of friction in the conduits and the lumped elements, less the work of motor shafts [J].</summary>
        public double DissipatedHeat { get; internal set; }

        /// <summary>Heat of compression βT·Dp/Dt, negative while the fluid expands [J].</summary>
        public double CompressionHeat { get; internal set; }

        /// <summary>Restarts the counters, for a new state.</summary>
        internal void Reset()
        {
            ExternalHeat = 0.0;
            RockOuterHeat = 0.0;
            DissipatedHeat = 0.0;
            CompressionHeat = 0.0;
        }
    }
}
