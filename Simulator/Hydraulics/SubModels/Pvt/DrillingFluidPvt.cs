using NORCE.Drilling.Simulator4nDOF.ModelShared;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Pvt
{
    /// <summary>
    /// Reads the coefficients of the polynomial PVT law (eq. 16) from a drilling-fluid description.
    /// This is the only copy of the brine and base-oil mixing; <c>SimulatorFlow</c> and the service's
    /// <c>ContextualDataResolver</c> both use it.
    /// </summary>
    public static class DrillingFluidPvt
    {
        /// <summary>
        /// Coefficients of the fluid: its <c>FluidPVTParameters</c> when present, otherwise the mixture of
        /// its brine and base oil. Null when the source that applies is incomplete.
        /// </summary>
        public static PolynomialPvtCoefficients? ResolveCoefficients(DrillingFluidDescription? drillingFluidDescription)
        {
            if (drillingFluidDescription == null)
                return null;
            if (drillingFluidDescription.FluidPVTParameters != null)
                return FromFluidPvtParameters(drillingFluidDescription.FluidPVTParameters);
            DrillingFluidComposition? composition = drillingFluidDescription.DrillingFluidComposition;
            return MixBrineAndBaseOil(composition?.BrineProperies, composition?.BaseOilProperies);
        }

        /// <summary>Coefficients of a <see cref="FluidPVTParameters"/>; null when one of them is missing.</summary>
        public static PolynomialPvtCoefficients? FromFluidPvtParameters(FluidPVTParameters? parameters)
        {
            double? a = parameters?.A0?.GaussianValue?.Mean;
            double? b = parameters?.B0?.GaussianValue?.Mean;
            double? c = parameters?.C0?.GaussianValue?.Mean;
            double? d = parameters?.D0?.GaussianValue?.Mean;
            double? e = parameters?.E0?.GaussianValue?.Mean;
            double? f = parameters?.F0?.GaussianValue?.Mean;
            if (a == null || b == null || c == null || d == null || e == null || f == null)
                return null;
            return new PolynomialPvtCoefficients(a.Value, b.Value, c.Value, d.Value, e.Value, f.Value);
        }

        /// <summary>
        /// Volume-weighted mixture of the brine and base-oil coefficients. Null when an input is missing
        /// or the weights are not defined.
        /// </summary>
        /// <remarks>
        /// This reproduces the former code exactly, including two points that look wrong and should be
        /// confirmed with the DrillingFluid service before the hydraulic model relies on them:
        /// <list type="number">
        ///   <item>The component "volume" is computed as <c>MassDensity / MassFraction</c>. For a unit mass
        ///   of mud the volume of a component is <c>MassFraction / MassDensity</c>, so the weights are
        ///   inverted.</item>
        ///   <item>The brine <c>MassFraction</c> is used both as the mixing weight and as the salinity χ in
        ///   A = S0 + S1·χ + S2·χ² + S3·χ³.</item>
        /// </list>
        /// Changing either one changes today's mechanical results, so it is left for a separate, validated
        /// correction of the static flow model.
        /// </remarks>
        public static PolynomialPvtCoefficients? MixBrineAndBaseOil(Brine? brine, BaseOil? baseOil)
        {
            BrinePVTParameters? brinePvt = brine?.PVTParameters;
            BaseOilPVTParameters? baseOilPvt = baseOil?.PVTParameters;
            double? aBaseOil = baseOilPvt?.A0?.GaussianValue?.Mean;
            double? bBaseOil = baseOilPvt?.B0?.GaussianValue?.Mean;
            double? cBaseOil = baseOilPvt?.C0?.GaussianValue?.Mean;
            double? dBaseOil = baseOilPvt?.D0?.GaussianValue?.Mean;
            double? eBaseOil = baseOilPvt?.E0?.GaussianValue?.Mean;
            double? fBaseOil = baseOilPvt?.F0?.GaussianValue?.Mean;
            double? s0 = brinePvt?.S0?.GaussianValue?.Mean;
            double? s1 = brinePvt?.S1?.GaussianValue?.Mean;
            double? s2 = brinePvt?.S2?.GaussianValue?.Mean;
            double? s3 = brinePvt?.S3?.GaussianValue?.Mean;
            double? bBrine = brinePvt?.Bw?.GaussianValue?.Mean;
            double? cBrine = brinePvt?.Cw?.GaussianValue?.Mean;
            double? dBrine = brinePvt?.Dw?.GaussianValue?.Mean;
            double? eBrine = brinePvt?.Ew?.GaussianValue?.Mean;
            double? fBrine = brinePvt?.Fw?.GaussianValue?.Mean;
            double? brineMassFraction = brine?.MassFraction?.GaussianValue?.Mean;
            double? brineMassDensity = brine?.MassDensity?.GaussianValue?.Mean;
            double? baseOilMassFraction = baseOil?.MassFraction?.GaussianValue?.Mean;
            double? baseOilMassDensity = baseOil?.MassDensity?.GaussianValue?.Mean;
            if (aBaseOil == null || bBaseOil == null || cBaseOil == null || dBaseOil == null || eBaseOil == null || fBaseOil == null ||
                s0 == null || s1 == null || s2 == null || s3 == null ||
                bBrine == null || cBrine == null || dBrine == null || eBrine == null || fBrine == null ||
                brineMassFraction == null || brineMassDensity == null || baseOilMassFraction == null || baseOilMassDensity == null)
            {
                return null;
            }

            double baseOilVolume = baseOilMassDensity.Value / baseOilMassFraction.Value;
            double brineVolume = brineMassDensity.Value / brineMassFraction.Value;
            double totalVolume = baseOilVolume + brineVolume;
            if (!(totalVolume > 0.0) || double.IsInfinity(totalVolume))
                return null;

            double chi = brineMassFraction.Value;
            double aBrine = s0.Value + s1.Value * chi + s2.Value * chi * chi + s3.Value * chi * chi * chi;

            double ratioOil = baseOilVolume / totalVolume;
            double ratioBrine = 1.0 - ratioOil;
            return new PolynomialPvtCoefficients(
                ratioOil * aBaseOil.Value + ratioBrine * aBrine,
                ratioOil * bBaseOil.Value + ratioBrine * bBrine.Value,
                ratioOil * cBaseOil.Value + ratioBrine * cBrine.Value,
                ratioOil * dBaseOil.Value + ratioBrine * dBrine.Value,
                ratioOil * eBaseOil.Value + ratioBrine * eBrine.Value,
                ratioOil * fBaseOil.Value + ratioBrine * fBrine.Value);
        }
    }
}
