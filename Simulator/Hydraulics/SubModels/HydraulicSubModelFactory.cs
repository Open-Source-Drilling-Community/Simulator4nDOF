using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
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
        /// <exception cref="NotImplementedException">Quemada or Robertson–Stiff is selected: their fits are not available yet.</exception>
        /// <exception cref="InvalidOperationException">A non-Newtonian rheology is selected and the fluid description has no usable flow curve.</exception>
        public static HydraulicSubModels Create(Configuration configuration)
        {
            ArgumentNullException.ThrowIfNull(configuration);
            // Coefficients of the polynomial PVT law ρ(p, T) (eq. 16): the fluid's own PVT parameters, or the
            // mixture of its brine and base oil; the default coefficients when the description is incomplete
            PolynomialPvtCoefficients coefficients = DrillingFluidPvt.ResolveCoefficients(configuration.DrillingFluidDescription) ?? PolynomialPvtCoefficients.Default;
            // Rheology and wall friction are selected together, since a friction law is written for a rheology.
            (IRheologyProvider rheology, IWallFrictionModel friction) = configuration.HydraulicRheologyModel switch
            {
                // Constant viscosity μ = HydraulicViscosity [Pa·s] at every pressure and temperature, with the
                // Newtonian law (laminar, transition and Colebrook–White turbulent) for pipes and annuli
                HydraulicRheologyModel.Newtonian => (
                    (IRheologyProvider)new ConstantRheologyProvider(new NewtonianRheology(configuration.HydraulicViscosity)),
                    (IWallFrictionModel)new NewtonianWallFriction()),
                // Bingham, power law and Herschel–Bulkley: one least-squares fit per rheometer flow curve of the fluid
                // description, the friction interpolated between the fits at the local (p, T). Quemada and
                // Robertson–Stiff need level B fits (after release 1.0 of the rheology package) and are rejected there
                _ => (
                    (IRheologyProvider)RheologyProviderFromFits.FromFlowCurve(configuration.DrillingFluidDescription?.FlowCurve, configuration.HydraulicRheologyModel),
                    (IWallFrictionModel)new GeneralizedNewtonianWallFriction())
            };
            return new HydraulicSubModels
            {
                // Liquid density from the polynomial law
                LiquidPvt = new PolynomialPvt(coefficients),
                // Sound speed of the liquid from the same law, c = (∂ρ/∂p)_T^−½, with rigid walls
                SoundSpeed = new PvtSoundSpeed(),
                Rheology = rheology,
                // The Newtonian law handles both cross-sections, so it serves the pipes and the annuli
                PipeFriction = friction,
                AnnulusFriction = friction,
                // Formation temperature at the true vertical depth (frozen geothermal field); without geothermal
                // data, a linear field from the fluid temperature at the surface with the default gradient
                Thermal = FrozenGeothermalTemperature.FromGeothermalProperties(configuration.GeothermalProperties, configuration.FluidTemperature),
                // Eccentricity and rotation factors on the annular friction (stage 7). Their inputs, the position and
                // the rotation of the string, come from the mechanics in mode OneWay only: the other modes keep the
                // friction of a centred, non-rotating string, bit for bit
                AnnularCorrection = configuration.HydraulicCouplingMode == HydraulicCouplingMode.OneWay
                    && configuration.HydraulicAnnularCorrection == HydraulicAnnularCorrection.EccentricityAndRotation
                    ? new EccentricityRotationCorrection()
                    : NoAnnularCorrection.Instance
                // VapourPressure keeps its default, HydraulicConventions.DefaultVapourPressure (2.3 kPa)
            };
        }
    }
}
