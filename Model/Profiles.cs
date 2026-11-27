using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace NORCE.Drilling.Simulator4nDOF.Model
{
    public class Profiles
    {
        public double Time { get; set; } = 0.0;

        // depth based values
        public List<double> Depth { get; set; } = new List<double>() { };
        public List<double> DepthAll { get; set; } = new List<double>() { };
        public List<double> SleevesDepth { get; set; } = new List<double>() { };
        public List<double> SideForce { get; set; } = new List<double>() { };
        public List<double> SideForceSoftString { get; set; } = new List<double>() { };
        public List<double> PipeAngularVelocity { get; set; } = new List<double>() { };
        public List<double> SleevesAngularVelocity { get; set; } = new List<double>() { };
        public List<double> RadialClearance { get; set; } = new List<double>() { };
        public List<double> LateralDisplacement { get; set; } = new List<double>() { };
        public List<double> LateralDisplacementAngle { get; set; } = new List<double>() { };
        public List<double> BendingMoment { get; set; } = new List<double>() { };
        public List<double> Torque { get; set; } = new List<double>() { };
        public List<double> Tension { get; set; } = new List<double>() { };
        public List<double> AxialVelocityD { get; set; } = new List<double>() { };
        public List<double> Inclination { get; set; } = new List<double>() { };
        public List<double> Azimuth { get; set; } = new List<double>() { };
        public List<double> Curvature { get; set; } = new List<double>() { };
        public List<double> BuildUpRate { get; set; } = new List<double>() { };

        // Transient hydraulic model, at the depths of Depth; empty when Config.HydraulicCouplingMode is Off
        // One value per entry of Depth, interpolated in the hydraulic grid; also empty in the profiles logged
        // after a failure of the hydraulic model. Velocities are positive in the direction of circulation.
        public List<double> StringPressure { get; set; } = new List<double>() { };    // [Pa] absolute
        public List<double> AnnulusPressure { get; set; } = new List<double>() { };   // [Pa] absolute
        public List<double> AnnulusECD { get; set; } = new List<double>() { };        // [kg/m3]; above 10 m TVD, where it is not defined, the value at the shallowest depth where it is
        public List<double> StringVelocity { get; set; } = new List<double>() { };    // [m/s] positive downwards
        public List<double> AnnulusVelocity { get; set; } = new List<double>() { };   // [m/s] positive upwards
        public List<double> StringDensity { get; set; } = new List<double>() { };     // [kg/m3]
        public List<double> AnnulusDensity { get; set; } = new List<double>() { };    // [kg/m3]
    }
}
