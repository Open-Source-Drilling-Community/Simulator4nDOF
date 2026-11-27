using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace NORCE.Drilling.Simulator4nDOF.Model
{
    public class Scalars
    {
        public double AvgCumulativeSSI { get; set; } = 0.0;

        // Time based values
        public List<double> BitAxialVelocity { get; set; } = new List<double>();
        public List<double> TopOfStringAxialVelocity { get; set; } = new List<double>();
        public List<double> WOB { get; set; } = new List<double>();
        public List<double> BitRPM { get; set; } = new List<double>();
        public List<double> SurfaceRPM { get; set; } = new List<double>();
        public List<double> BitDepth { get; set; } = new List<double>();
        public List<double> HoleDepth { get; set; } = new List<double>();
        public List<double> SurfaceTorque { get; set; } = new List<double>();
        public List<double> BitTorque { get; set; } = new List<double>();
        public List<double> SensorAngularVelocity { get; set; } = new List<double>();
        public List<double> SensorWhirlVelocity { get; set; } = new List<double>();
        public List<double> SensorAxialVelocity { get; set; } = new List<double>();
        public List<double> SensorRadialVelocity { get; set; } = new List<double>();
        public List<double> SensorRadialAcc { get; set; } = new List<double>();
        public List<double> SensorTangentialAcc { get; set; } = new List<double>();
        public List<double> SensorAxialAcc { get; set; } = new List<double>();
        public List<double> SensorBendingMomentX { get; set; } = new List<double>();
        public List<double> SensorBendingMomentY { get; set; } = new List<double>();

        public List<double> SensorTension { get; set; } = new List<double>();
        public List<double> SensorTorque { get; set; } = new List<double>();

        public List<double> Time { get; set; } = new List<double>();
        public List<double> SSI { get; set; } = new List<double>();

        // Transient hydraulic model; empty when Config.HydraulicCouplingMode is Off
        // One entry per entry of Time while the hydraulic model runs; after a failure these lists stop growing
        // and are shorter than Time (the service logs the failure message).
        public List<double> TopOfStringPressure { get; set; } = new List<double>();   // [Pa] absolute; the standpipe pressure until surface lines are modelled
        public List<double> BottomholePressure { get; set; } = new List<double>();    // [Pa] absolute, annulus at the bit
        // 0 while the bit is above 10 m TVD, where the ECD is not defined (JSON cannot carry NaN)
        public List<double> ECDAtBit { get; set; } = new List<double>();              // [kg/m3] equivalent circulating density at the bit
        public List<double> FlowRateIn { get; set; } = new List<double>();            // [m3/s] at pump-suction conditions
        public List<double> FlowRateOut { get; set; } = new List<double>();           // [m3/s] at the annulus outlet, at pump-suction conditions
        public List<double> BitPressureDrop { get; set; } = new List<double>();       // [Pa] across the bit nozzles
        public List<double> PitVolumeChange { get; set; } = new List<double>();       // [m3] returns minus pumped volume since the start
    }
}
