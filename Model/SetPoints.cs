using OSDC.DotnetLibraries.Drilling.DrillingProperties;
using OSDC.DotnetLibraries.General.DataManagement;
using System;

namespace NORCE.Drilling.Simulator4nDOF.Model
{
    public class SetPoints
    {
        public double TimeDuration { get; set; } = 1;              // [sec]
        public double SurfaceRPM { get; set; } = 0;                // [rad/s]
        public double TopOfStringVelocity { get; set; } = 0;       // [m/s] 

        public double BottomExtraSideForce { get; set; } = 0; // N
        public double StribeckCriticalVelocity { get; set; } = 0.05; // [m/s]
        public double DifferenceStaticKineticFriction { get; set; } = 0;
        public bool Sticking { get; set; } = false;

        // Transient hydraulic model (used when Config.HydraulicCouplingMode is not Off)
        // Over the TimeDuration of a set point, the pump rate and the back pressure move to its values in
        // Config.HydraulicPumpRampTime and then hold them. The first set point also gives the steady circulation
        // the hydraulic model starts from.
        public double FlowRate { get; set; } = 0;              // [m3/s] pump rate at pump-suction conditions
        public double SurfaceBackPressure { get; set; } = 0;   // [Pa] back pressure at the annulus outlet, added to the wellhead pressure
    }
}
