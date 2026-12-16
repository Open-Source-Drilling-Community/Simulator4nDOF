namespace NORCE.Drilling.Simulator4nDOF.Model
{
    // Read once by HydraulicSubModelFactory.Create (Simulator/Hydraulics/SubModels). The correction is
    // SubModels/AnnularCorrections/EccentricityRotationCorrection.cs. The service serialises the values by name.
    /// <summary>
    /// Correction of the annular friction of the transient hydraulic model for the position and the rotation of the
    /// string, which the mechanics gives in coupling mode <see cref="HydraulicCouplingMode.OneWay"/> only; the other
    /// modes ignore it. <see cref="EccentricityAndRotation"/> multiplies the friction of the concentric annulus by the
    /// eccentricity factor of Haciislamoglu and Langlinais (laminar) and Haciislamoglu and Cartalos (turbulent), and
    /// by the rotation factor fitted to full-scale measurements (Cayeux, Dr. Philos. thesis, 2019, eq. 22 to 26).
    /// Inputs outside the ranges of the correlations are extrapolated or held at a limit, and logged as warnings.
    /// </summary>
    public enum HydraulicAnnularCorrection : int
    {
        /// <summary>The friction of a centred, non-rotating string.</summary>
        None = 0,
        /// <summary>Eccentricity and rotation factors on the annular friction.</summary>
        EccentricityAndRotation = 1
    }
}
