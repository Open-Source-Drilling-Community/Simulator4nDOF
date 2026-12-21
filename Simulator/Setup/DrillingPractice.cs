namespace NORCE.Drilling.Simulator4nDOF.Simulator.Setup
{
    /// <summary>
    /// Rules of thumb of rotary drilling with a PDC bit, by bit size: the pump rate, the surface rotary speed and
    /// the rate of penetration a driller would start from. Between the tabulated sizes the values are interpolated
    /// linearly in the bit diameter; outside them they take the value of the nearest size.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The pump rates are those of common practice for hole cleaning (deviated sections, water-based or oil-based
    /// mud): about 2000 L/min in 8½-in hole, 3500 L/min in 12¼-in hole. Above 17½ in the rate no longer grows with the
    /// hole: the pumps of the rig limit it. The rates of penetration are moderate values for medium-hard rock.
    /// </para>
    /// <para>
    /// These are only starting points. <see cref="DrillingSetupEstimator"/> lowers the pump rate when the standpipe
    /// pressure it gives in the hydraulic model exceeds the pressure limit of the pumps.
    /// </para>
    /// </remarks>
    public static class DrillingPractice
    {
        private const double Inch = 0.0254;                 // [m]
        private const double LitrePerMinute = 1e-3 / 60.0;  // [m³/s]
        private const double Rpm = 2.0 * Math.PI / 60.0;    // [rad/s]
        private const double MetrePerHour = 1.0 / 3600.0;   // [m/s]

        // Bit diameter [in], pump rate [L/min], surface rotary speed [rpm], rate of penetration [m/h]
        private static readonly (double Bit, double Flow, double Rpm, double Rop)[] Table =
        {
            (3.75,  400.0, 150.0,  8.0),
            (6.0,   900.0, 140.0, 10.0),
            (8.5,  2000.0, 120.0, 20.0),
            (12.25, 3500.0, 120.0, 25.0),
            (17.5, 4200.0, 100.0, 30.0),
            (26.0, 4500.0,  80.0, 30.0),
        };

        /// <summary>Pump rate for a bit of this diameter [m³/s] (at pump-suction conditions).</summary>
        /// <param name="bitDiameter">Bit diameter [m].</param>
        public static double FlowRate(double bitDiameter) => Interpolate(bitDiameter, row => row.Flow) * LitrePerMinute;

        /// <summary>Surface rotary speed for a bit of this diameter [rad/s].</summary>
        /// <param name="bitDiameter">Bit diameter [m].</param>
        public static double SurfaceRotarySpeed(double bitDiameter) => Interpolate(bitDiameter, row => row.Rpm) * Rpm;

        /// <summary>Rate of penetration for a bit of this diameter [m/s].</summary>
        /// <param name="bitDiameter">Bit diameter [m].</param>
        public static double RateOfPenetration(double bitDiameter) => Interpolate(bitDiameter, row => row.Rop) * MetrePerHour;

        private static double Interpolate(double bitDiameter, Func<(double Bit, double Flow, double Rpm, double Rop), double> value)
        {
            if (!(bitDiameter > 0.0))
                throw new ArgumentOutOfRangeException(nameof(bitDiameter), "The bit diameter must be positive.");
            double inches = bitDiameter / Inch;
            if (inches <= Table[0].Bit)
                return value(Table[0]);
            for (int i = 1; i < Table.Length; i++)
            {
                if (inches <= Table[i].Bit)
                {
                    double weight = (inches - Table[i - 1].Bit) / (Table[i].Bit - Table[i - 1].Bit);
                    return value(Table[i - 1]) + weight * (value(Table[i]) - value(Table[i - 1]));
                }
            }
            return value(Table[^1]);
        }
    }
}
