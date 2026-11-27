using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.SoundSpeed;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels
{
    /// <summary>
    /// Builds the closure laws of the hydraulic model from the configuration (section 4.4 of the integration
    /// plan): the selections and the fluid data are read once here, the solver never reads them.
    /// </summary>
    public static class HydraulicSubModelFactory
    {
        /// <summary>Closure laws for a simulation.</summary>
        /// <exception cref="NotImplementedException">A non-Newtonian rheology is selected (stage 4).</exception>
        public static HydraulicSubModels Create(Configuration configuration)
        {
            ArgumentNullException.ThrowIfNull(configuration);
            PolynomialPvtCoefficients coefficients = DrillingFluidPvt.ResolveCoefficients(configuration.DrillingFluidDescription) ?? PolynomialPvtCoefficients.Default;
            (IRheologyProvider rheology, IWallFrictionModel friction) = configuration.HydraulicRheologyModel switch
            {
                HydraulicRheologyModel.Newtonian => (
                    (IRheologyProvider)new ConstantRheologyProvider(new NewtonianRheology(configuration.HydraulicViscosity)),
                    (IWallFrictionModel)new NewtonianWallFriction()),
                _ => throw new NotImplementedException(
                    $"The {configuration.HydraulicRheologyModel} rheology belongs to stage 4 of the hydraulic integration plan (non-Newtonian wall friction), which is not implemented yet. Select the Newtonian model.")
            };
            return new HydraulicSubModels
            {
                LiquidPvt = new PolynomialPvt(coefficients),
                SoundSpeed = new PvtSoundSpeed(),
                Rheology = rheology,
                PipeFriction = friction,
                AnnulusFriction = friction,
                Thermal = FrozenGeothermalTemperature.FromGeothermalProperties(configuration.GeothermalProperties, configuration.FluidTemperature)
            };
        }
    }
}
