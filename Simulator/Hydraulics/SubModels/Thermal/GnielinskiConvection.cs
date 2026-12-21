using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Thermal
{
    /// <summary>
    /// Forced convection in pipes and concentric annuli (derivation note D5 section 3.1): fully developed laminar flow
    /// below Re = 2300, the correlation of Gnielinski above Re = 10⁴, and his linear interpolation in between (VDI Heat
    /// Atlas, section G1). h = Nu·k/D_h.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Generalised-Newtonian fluids.</b> Re = ρ|u|D_h/η and Pr = c_p·η/k with the apparent viscosity η of the rheology at
    /// the nominal wall shear rate of a Newtonian fluid, 8|u|/D_h in a pipe and 12|u|/D_h in an annulus (slot
    /// approximation). A fluid at rest, or one whose apparent viscosity is not usable, is laminar.
    /// </para>
    /// <para>
    /// <b>Laminar.</b> Nu = 4.36 in a pipe (uniform heat flux). In an annulus, the Nusselt numbers of each wall with the
    /// other one adiabatic, from the table of Kays and Leung (1963) against the diameter ratio r* = D_i/D_o, interpolated
    /// linearly (r* below 0.05 is taken at 0.05).
    /// </para>
    /// <para>
    /// <b>Turbulent.</b> Nu = (f/8)(Re − 1000)Pr / (1 + 12.7·√(f/8)·(Pr^⅔ − 1)), f = (0.79·ln Re − 1.64)⁻². In an annulus,
    /// multiplied by 0.86·r*^−0.16 for the inner wall and by 1 − 0.14·r*^0.6 for the outer wall (Petukhov and Roizen).
    /// </para>
    /// </remarks>
    public sealed class GnielinskiConvection : IConvectiveHeatTransferModel
    {
        /// <summary>Upper Reynolds number of laminar flow.</summary>
        public const double LaminarLimit = 2300.0;

        /// <summary>Lower Reynolds number of fully turbulent flow.</summary>
        public const double TurbulentLimit = 1.0e4;

        /// <summary>Nusselt number of fully developed laminar pipe flow with a uniform heat flux.</summary>
        public const double LaminarPipeNusselt = 4.364;

        // Kays and Leung (1963): r* = D_i/D_o, Nu of the inner wall and of the outer wall, each heated alone
        private static readonly double[] Ratio = { 0.05, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0 };
        private static readonly double[] InnerNusselt = { 17.81, 11.91, 8.499, 6.583, 5.912, 5.58, 5.385 };
        private static readonly double[] OuterNusselt = { 4.792, 4.834, 4.883, 4.979, 5.099, 5.24, 5.385 };

        /// <inheritdoc/>
        public (double InnerWall, double OuterWall) FilmCoefficients(in ConvectionContext context)
        {
            bool annulus = context.Geometry == FlowGeometry.Annulus && context.InnerDiameter > 0.0;
            double hydraulicDiameter = annulus ? context.OuterDiameter - context.InnerDiameter : context.OuterDiameter;
            if (!(hydraulicDiameter > 0.0) || !(context.ThermalConductivity > 0.0))
                throw new ArgumentException("A convection context needs a positive hydraulic diameter and thermal conductivity.", nameof(context));
            double ratio = annulus ? Math.Clamp(context.InnerDiameter / context.OuterDiameter, Ratio[0], 1.0) : 0.0;
            // Laminar Nusselt numbers of the two walls
            (double laminarInner, double laminarOuter) = annulus ? KaysLeung(ratio) : (LaminarPipeNusselt, LaminarPipeNusselt);

            // Reynolds and Prandtl numbers with the apparent viscosity at the nominal wall shear rate
            double speed = Math.Abs(context.BulkVelocity);
            double reynolds = 0.0, prandtl = 0.0;
            if (speed > 0.0 && context.Rheology != null)
            {
                double shearRate = (annulus ? 12.0 : 8.0) * speed / hydraulicDiameter;
                double viscosity = context.Rheology.ApparentViscosity(shearRate);
                if (viscosity > 0.0 && double.IsFinite(viscosity))
                {
                    reynolds = context.Density * speed * hydraulicDiameter / viscosity;
                    prandtl = context.SpecificHeatCapacity * viscosity / context.ThermalConductivity;
                }
            }
            double inner, outer;
            if (!(reynolds > LaminarLimit) || !(prandtl > 0.0))
            {
                (inner, outer) = (laminarInner, laminarOuter);
            }
            else
            {
                // Turbulent law at the Reynolds number, or at 10⁴ for the interpolation in the transition
                double turbulent = Turbulent(Math.Max(reynolds, TurbulentLimit), prandtl);
                double turbulentInner = annulus ? turbulent * 0.86 * Math.Pow(ratio, -0.16) : turbulent;
                double turbulentOuter = annulus ? turbulent * (1.0 - 0.14 * Math.Pow(ratio, 0.6)) : turbulent;
                if (reynolds >= TurbulentLimit)
                {
                    (inner, outer) = (turbulentInner, turbulentOuter);
                }
                else
                {
                    double weight = (reynolds - LaminarLimit) / (TurbulentLimit - LaminarLimit);
                    inner = (1.0 - weight) * laminarInner + weight * turbulentInner;
                    outer = (1.0 - weight) * laminarOuter + weight * turbulentOuter;
                }
            }
            double scale = context.ThermalConductivity / hydraulicDiameter;
            return (inner * scale, outer * scale);
        }

        /// <summary>Gnielinski's correlation for a pipe.</summary>
        private static double Turbulent(double reynolds, double prandtl)
        {
            double f = Math.Pow(0.79 * Math.Log(reynolds) - 1.64, -2.0);
            double eighth = f / 8.0;
            return eighth * (reynolds - 1000.0) * prandtl / (1.0 + 12.7 * Math.Sqrt(eighth) * (Math.Pow(prandtl, 2.0 / 3.0) - 1.0));
        }

        /// <summary>Laminar Nusselt numbers of the inner and outer walls of an annulus, interpolated in the table.</summary>
        private static (double Inner, double Outer) KaysLeung(double ratio)
        {
            int k = 1;
            while (k < Ratio.Length - 1 && ratio > Ratio[k])
                k++;
            double w = (ratio - Ratio[k - 1]) / (Ratio[k] - Ratio[k - 1]);
            return (InnerNusselt[k - 1] + w * (InnerNusselt[k] - InnerNusselt[k - 1]), OuterNusselt[k - 1] + w * (OuterNusselt[k] - OuterNusselt[k - 1]));
        }
    }
}
