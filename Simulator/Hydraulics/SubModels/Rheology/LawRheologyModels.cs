using OSDC.DotnetLibraries.Drilling.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology
{
    /// <summary>
    /// A rheology backed by a law of the <c>OSDC.DotnetLibraries.Drilling.Rheology</c> package, with the laminar flow curves
    /// that <see cref="GeneralizedNewtonianWallFriction"/> needs. The curves are tabulated once per cross-section shape, on
    /// first use, so that no root-finding happens in the time loop.
    /// </summary>
    public abstract class LawRheology : IRheologyModel
    {
        private readonly Lazy<ILaminarFlowCurve> pipeCurve;
        private readonly Lazy<ILaminarFlowCurve> annulusCurve;

        /// <param name="law">Constitutive law; the package validates its parameters.</param>
        protected LawRheology(IRheologicalLaw law)
        {
            Law = law ?? throw new ArgumentNullException(nameof(law));
            pipeCurve = new Lazy<ILaminarFlowCurve>(() => new TabulatedLaminarFlowCurve(Law, ConduitShape.Pipe), LazyThreadSafetyMode.ExecutionAndPublication);
            annulusCurve = new Lazy<ILaminarFlowCurve>(() => new TabulatedLaminarFlowCurve(Law, ConduitShape.Annulus), LazyThreadSafetyMode.ExecutionAndPublication);
        }

        /// <summary>The package law.</summary>
        public IRheologicalLaw Law { get; }

        /// <summary>Laminar flow curve of the law in a pipe or in the narrow slot that represents an annulus.</summary>
        public ILaminarFlowCurve FlowCurve(ConduitShape shape) => shape == ConduitShape.Pipe ? pipeCurve.Value : annulusCurve.Value;

        /// <inheritdoc/>
        public double YieldStress => Law.YieldStress;

        /// <inheritdoc/>
        public double ShearStress(double shearRate) => Law.ShearStress(shearRate);

        /// <inheritdoc/>
        public double ApparentViscosity(double shearRate) => Law.ApparentViscosity(shearRate);

        /// <summary>The rheology of a package law.</summary>
        public static LawRheology From(IRheologicalLaw law) => law switch
        {
            BinghamPlasticLaw bingham => new BinghamRheology(bingham),
            PowerLaw powerLaw => new PowerLawRheology(powerLaw),
            NewtonianLaw newtonian => new GenericLawRheology(newtonian),
            HerschelBulkleyLaw hb => new HerschelBulkleyRheology(hb),
            QuemadaLaw quemada => new QuemadaRheology(quemada),
            RobertsonStiffLaw rs => new RobertsonStiffRheology(rs),
            _ => new GenericLawRheology(law)
        };

        /// <summary>Any other package law.</summary>
        private sealed class GenericLawRheology : LawRheology
        {
            public GenericLawRheology(IRheologicalLaw law) : base(law) { }
        }
    }

    /// <summary>Bingham plastic: τ = τ_y + μ_p·γ̇.</summary>
    public sealed class BinghamRheology : LawRheology
    {
        /// <param name="yieldStress">τ_y ≥ 0 [Pa].</param>
        /// <param name="plasticViscosity">μ_p &gt; 0 [Pa·s].</param>
        public BinghamRheology(double yieldStress, double plasticViscosity) : this(new BinghamPlasticLaw(yieldStress, plasticViscosity)) { }

        internal BinghamRheology(BinghamPlasticLaw law) : base(law)
        {
            PlasticViscosity = law.PlasticViscosity;
        }

        /// <summary>μ_p [Pa·s].</summary>
        public double PlasticViscosity { get; }
    }

    /// <summary>Power law: τ = K·γ̇ⁿ.</summary>
    public sealed class PowerLawRheology : LawRheology
    {
        /// <param name="consistency">K &gt; 0 [Pa·sⁿ].</param>
        /// <param name="flowIndex">n &gt; 0 [–].</param>
        public PowerLawRheology(double consistency, double flowIndex) : this(new PowerLaw(consistency, flowIndex)) { }

        internal PowerLawRheology(PowerLaw law) : base(law)
        {
            Consistency = law.Consistency;
            FlowIndex = law.FlowBehaviourIndex;
        }

        /// <summary>K [Pa·sⁿ].</summary>
        public double Consistency { get; }

        /// <summary>n [–].</summary>
        public double FlowIndex { get; }
    }

    /// <summary>Herschel–Bulkley: τ = τ_y + K·γ̇ⁿ.</summary>
    public sealed class HerschelBulkleyRheology : LawRheology
    {
        /// <param name="yieldStress">τ_y ≥ 0 [Pa].</param>
        /// <param name="consistency">K &gt; 0 [Pa·sⁿ].</param>
        /// <param name="flowIndex">n &gt; 0 [–].</param>
        public HerschelBulkleyRheology(double yieldStress, double consistency, double flowIndex)
            : this(new HerschelBulkleyLaw(yieldStress, consistency, flowIndex)) { }

        internal HerschelBulkleyRheology(HerschelBulkleyLaw law) : base(law)
        {
            Consistency = law.Consistency;
            FlowIndex = law.FlowBehaviourIndex;
        }

        /// <summary>K [Pa·sⁿ].</summary>
        public double Consistency { get; }

        /// <summary>n [–].</summary>
        public double FlowIndex { get; }
    }

    /// <summary>
    /// Quemada, τ = η∞·γ̇·((1 + x)/(χ + x))² with x = (γ̇/γ̇_c)^p, in the parametrization of the DrillingFluid microservice
    /// (decision D5 of the rheology migration plan). With p &gt; 0, χ = √(η∞/η₀) gives eq. (98) of Cayeux, OMAE2026-176602.
    /// </summary>
    public sealed class QuemadaRheology : LawRheology
    {
        /// <param name="infiniteShearViscosity">η∞ &gt; 0 [Pa·s].</param>
        /// <param name="criticalShearRate">γ̇_c &gt; 0 [1/s].</param>
        /// <param name="exponent">p [–].</param>
        /// <param name="chi">χ ≥ 0 [–]; the law must be non-decreasing in γ̇.</param>
        public QuemadaRheology(double infiniteShearViscosity, double criticalShearRate, double exponent, double chi)
            : this(new QuemadaLaw(infiniteShearViscosity, criticalShearRate, exponent, chi)) { }

        internal QuemadaRheology(QuemadaLaw law) : base(law)
        {
            InfiniteShearViscosity = law.InfiniteShearViscosity;
            CriticalShearRate = law.CharacteristicShearRate;
            Exponent = law.Exponent;
            Chi = law.Chi;
        }

        /// <summary>η∞ [Pa·s].</summary>
        public double InfiniteShearViscosity { get; }

        /// <summary>γ̇_c [1/s].</summary>
        public double CriticalShearRate { get; }

        /// <summary>p [–].</summary>
        public double Exponent { get; }

        /// <summary>χ [–].</summary>
        public double Chi { get; }
    }

    /// <summary>Robertson–Stiff: τ = A·(γ̇ + C)ᴮ, with yield stress A·Cᴮ.</summary>
    public sealed class RobertsonStiffRheology : LawRheology
    {
        /// <param name="a">A &gt; 0 [Pa·sᴮ].</param>
        /// <param name="b">B &gt; 0 [–].</param>
        /// <param name="c">C ≥ 0 [1/s].</param>
        public RobertsonStiffRheology(double a, double b, double c) : this(new RobertsonStiffLaw(a, b, c)) { }

        internal RobertsonStiffRheology(RobertsonStiffLaw law) : base(law)
        {
            A = law.A;
            B = law.B;
            C = law.C;
        }

        /// <summary>A [Pa·sᴮ].</summary>
        public double A { get; }

        /// <summary>B [–].</summary>
        public double B { get; }

        /// <summary>C [1/s].</summary>
        public double C { get; }
    }
}
