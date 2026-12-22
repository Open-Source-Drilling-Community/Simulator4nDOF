using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.AnnularCorrections;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Composition;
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
                // Every other law: one least-squares fit per rheometer flow curve of the fluid description, the friction
                // interpolated between the fits at the local (p, T)
                _ => (
                    (IRheologyProvider)RheologyProviderFromFits.FromFlowCurve(configuration.DrillingFluidDescription?.FlowCurve, configuration.HydraulicRheologyModel),
                    (IWallFrictionModel)new GeneralizedNewtonianWallFriction { HoldsYieldStress = configuration.HydraulicMudAtRest != HydraulicMudAtRest.Creeps })
            };
            // Stage 11: the other fluids, each with its own PVT law and its own rheology of the same kind as the drilling fluid's
            var additionalFluids = new List<HydraulicFluid>();
            for (int k = 0; k < (configuration.HydraulicAdditionalFluids?.Count ?? 0); k++)
            {
                ModelShared.DrillingFluidDescription description = configuration.HydraulicAdditionalFluids![k]
                    ?? throw new InvalidOperationException($"Additional fluid {k + 1} has no description.");
                PolynomialPvtCoefficients fluidCoefficients = DrillingFluidPvt.ResolveCoefficients(description)
                    ?? throw new InvalidOperationException($"Additional fluid {k + 1} has no complete PVT parameters.");
                IRheologyProvider fluidRheology = configuration.HydraulicRheologyModel == HydraulicRheologyModel.Newtonian
                    ? new ConstantRheologyProvider(new NewtonianRheology(configuration.HydraulicViscosity))
                    : RheologyProviderFromFits.FromFlowCurve(description.FlowCurve, configuration.HydraulicRheologyModel);
                // Stage 12: with a transient temperature, each fluid takes c_p and k from its own description
                additionalFluids.Add(new HydraulicFluid($"fluid {k + 1}", new PolynomialPvt(fluidCoefficients), fluidRheology,
                    configuration.HydraulicTransientTemperature ? FluidThermalProperties.FromDescription(description) : null));
            }
            return new HydraulicSubModels
            {
                AdditionalFluids = additionalFluids,
                // Liquid density from the polynomial law
                LiquidPvt = new PolynomialPvt(coefficients),
                // Sound speed of the liquid from the same law, c = (∂ρ/∂p)_T^−½, with rigid walls
                SoundSpeed = new PvtSoundSpeed(),
                Rheology = rheology,
                // The gel of the drilling fluid, when it gels at rest
                Gel = GelFor(configuration, rheology),
                // The Newtonian law handles both cross-sections, so it serves the pipes and the annuli
                PipeFriction = friction,
                AnnulusFriction = friction,
                // Formation temperature at the true vertical depth (frozen geothermal field); without geothermal
                // data, a linear field from the fluid temperature at the surface with the default gradient
                Thermal = FrozenGeothermalTemperature.FromGeothermalProperties(configuration.GeothermalProperties, configuration.FluidTemperature),
                // Eccentricity and rotation factors on the annular friction (stage 7). Their inputs, the position and
                // the rotation of the string, come from the mechanics in modes OneWay and TwoWay only: the other modes
                // keep the friction of a centred, non-rotating string, bit for bit
                AnnularCorrection = configuration.HydraulicCouplingMode is HydraulicCouplingMode.OneWay or HydraulicCouplingMode.TwoWay
                    && configuration.HydraulicAnnularCorrection == HydraulicAnnularCorrection.EccentricityAndRotation
                    ? new EccentricityRotationCorrection()
                    : NoAnnularCorrection.Instance,
                // Stage 12: the transient temperature, when asked for; the thermal field above is then the undisturbed
                // temperature of the rock and the initial temperature of the mud
                HeatTransfer = HeatTransferFor(configuration)
                // VapourPressure keeps its default, HydraulicConventions.DefaultVapourPressure (2.3 kPa)
            };
        }

        /// <summary>
        /// The gel strength of the drilling fluid with <see cref="HydraulicMudAtRest.SticksAndGels"/>, otherwise null: the build-up
        /// from its gel strengths, the break-down from the configuration.
        /// </summary>
        /// <exception cref="InvalidOperationException">The rheology has no yield stress to stick with, or the fluid has no gel strengths.</exception>
        private static GelSettings? GelFor(Configuration configuration, IRheologyProvider rheology)
        {
            if (!Enum.IsDefined(configuration.HydraulicMudAtRest))
                throw new NotSupportedException($"Unknown behaviour of the mud at rest {configuration.HydraulicMudAtRest}.");
            if (configuration.HydraulicMudAtRest != HydraulicMudAtRest.SticksAndGels)
                return null;
            if (rheology is not RheologyProviderFromFits fits || fits.Fits.All(fit => !(fit.Rheology.YieldStress > 0.0)))
                throw new InvalidOperationException($"The gel adds to the yield stress that holds the mud at rest, and the {configuration.HydraulicRheologyModel} rheology has none for this mud. Use a Bingham, Herschel–Bulkley or Robertson–Stiff fit, or {nameof(HydraulicMudAtRest)}.{nameof(HydraulicMudAtRest.Sticks)}.");
            return GelSettings.FromDescription(configuration.DrillingFluidDescription?.GellingProperties?.GelPropertiesTable, rheology, configuration.FluidTemperature,
                configuration.HydraulicGelFastFraction, configuration.HydraulicGelFastBreakTime, configuration.HydraulicGelSlowBreakTime, configuration.HydraulicGelIgnoreTemperature);
        }

        /// <summary>
        /// The heat-transfer settings of the transient temperature (stage 12), or null for the prescribed field: c_p and k of
        /// the mud from its description, the rock and pipe properties of the configuration, Gnielinski's film coefficients.
        /// </summary>
        public static HeatTransferSettings? HeatTransferFor(Configuration configuration)
        {
            if (!configuration.HydraulicTransientTemperature)
                return null;
            return new HeatTransferSettings
            {
                Fluid = FluidThermalProperties.FromDescription(configuration.DrillingFluidDescription),
                PipeWallConductivity = configuration.HydraulicPipeWallConductivity,
                Formation = new FormationThermalProperties
                {
                    Conductivity = configuration.HydraulicFormationConductivity,
                    VolumetricHeatCapacity = configuration.HydraulicFormationHeatCapacity
                }
            };
        }
    }
}
