using OSDC.DotnetLibraries.Drilling.Rheology;

namespace NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction
{
    /// <summary>
    /// Method of the transitional and turbulent wall friction of <see cref="GeneralizedNewtonianWallFriction"/>. It is a switch
    /// for developers, not a setting of the simulation: change <see cref="Default"/> and rebuild. <see cref="NewtonianWallFriction"/>
    /// always uses the method of Reed and Pilehvari.
    /// </summary>
    /// <remarks>
    /// <list type="bullet">
    ///   <item><see cref="ConduitFrictionMethod.ReedPilehvari"/> (default): the conventions of commonlib. Re′ = 8ρv²/τ_w on the
    ///   effective diameter of Reed and Pilehvari, the roughness on that diameter, and the Churchill blend of the laminar,
    ///   transitional and turbulent factors.</item>
    ///   <item><see cref="ConduitFrictionMethod.HydraulicDiameter"/>: the faster friction the simulator used up to Rheology
    ///   1.2.0: the Metzner–Reed Reynolds number (8ρv²/τ_w in a pipe, 12ρv²/τ_w in a slot), the roughness on the hydraulic
    ///   diameter, and a share of the turbulent excess that is linear in Re′ between the Guillot limits 3250 − 1150n′ and
    ///   4150 − 1150n′. It sets the package's method, the Reynolds number of the fits, the turbulence weight, the weight from
    ///   which the walls of a moving string are evaluated separately, and the apparent viscosity together. It is faster because the Churchill blend needs the
    ///   turbulent factor, an iterative solve, from Re′ ≈ 1000, while the Guillot limits only need it above Re_L. Measured
    ///   with a mud in December 2026, before the threshold for moving walls: the hydraulics took 1.3–1.8 instead of
    ///   3.5–3.8 ms per step at 0.01 m³/s and 3.7–4.7 instead of 5.0–5.3 ms at 0.03 m³/s, and the whole outer step
    ///   10–20 % less.</item>
    ///   <item><see cref="ConduitFrictionMethod.ApparentPowerLaw"/> (Rheology 1.5.0): the reduced friction of the
    ///   SimplifiedTransientModel package, written for speed. The law is taken as a power law through its stress at the wall
    ///   shear rate of that power law (K_a = K + τ_y/γ̇_wⁿ for Herschel–Bulkley), without the laminar flow curve; then the
    ///   Metzner–Reed Re′, the laminar factors 64/Re′ and 96/Re′, smooth-wall Dodge–Metzner with three Newton steps (the
    ///   roughness is not used), and a Darcy factor linear in Re′ between the Guillot limits. The weights are those of
    ///   <see cref="ConduitFrictionMethod.HydraulicDiameter"/>. A package call costs about a third of
    ///   <see cref="ConduitFrictionMethod.ReedPilehvari"/> in turbulent flow. With a yield stress the laminar friction is about
    ///   10 % lower than with the flow curve, and in an annulus with n ≤ 0.5 the friction can fall as the flow rate rises
    ///   between the Guillot limits.</item>
    /// </list>
    /// Every <see cref="GeneralizedNewtonianWallFriction"/> created without its own <c>Method</c> takes <see cref="Default"/>. The tests that check one method set it
    /// on the law they test, so the test suite passes with either default.
    /// </remarks>
    public static class WallFrictionMethod
    {
        /// <summary>The method of the generalised Newtonian friction laws created without their own <c>Method</c>. Change it here to switch the simulator.</summary>
        public static readonly ConduitFrictionMethod Default = ConduitFrictionMethod.ReedPilehvari;

        /// <summary>The method, if the friction laws support it.</summary>
        internal static ConduitFrictionMethod Validate(ConduitFrictionMethod method, string parameterName) =>
            method is ConduitFrictionMethod.ReedPilehvari or ConduitFrictionMethod.HydraulicDiameter or ConduitFrictionMethod.ApparentPowerLaw
                ? method
                : throw new ArgumentOutOfRangeException(parameterName, method, "The generalised Newtonian wall friction supports the methods ReedPilehvari, HydraulicDiameter and ApparentPowerLaw.");
    }
}
