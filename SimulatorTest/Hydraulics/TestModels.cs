using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Incompressible liquid, for hydrostatic tests only. It breaks the <see cref="ILiquidPvtModel"/>
    /// contract (∂ρ/∂p = 0), so it cannot define a sound speed.
    /// </summary>
    internal sealed class ConstantDensityPvt : ILiquidPvtModel
    {
        private readonly double density;

        public ConstantDensityPvt(double density) => this.density = density;

        public PvtValidityRange ValidityRange => new(0.0, 2.0e8, 200.0, 800.0);

        public double Density(double pressure, double temperature) => density;

        public LiquidPvtState Evaluate(double pressure, double temperature) => new(density, 0.0, 0.0);
    }

    /// <summary>Frozen geothermal field T = T₀ + γ·z, for tests.</summary>
    internal sealed class LinearGeothermalTemperature : IThermalModel
    {
        private readonly double surfaceTemperature;
        private readonly double gradient;

        /// <param name="surfaceTemperature">T₀ at z = 0 [K].</param>
        /// <param name="gradient">γ [K/m].</param>
        public LinearGeothermalTemperature(double surfaceTemperature, double gradient)
        {
            this.surfaceTemperature = surfaceTemperature;
            this.gradient = gradient;
        }

        public ThermalState Evaluate(in ThermalContext context) =>
            new(surfaceTemperature + gradient * context.VerticalDepth, 0.0, gradient * context.VerticalDepthGradient);
    }
}
