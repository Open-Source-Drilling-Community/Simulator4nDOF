using OSDC.DotnetLibraries.General.DataManagement;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Net.NetworkInformation;

namespace NORCE.Drilling.Simulator4nDOF.Model
{
    public class Config
    {
        public double VirtualSensorPositionFromBit { get; set; } = 63;
        public double LoggingIntervalScalarValues { get; set; } = 0.5;
        public double LoggingIntervalProfiles { get; set; } = 0.0;

        public double CoulombStaticFriction  { get; set; } = 0.3;         // [-] Coulomb static friction coefficient, f.mu_s_factor
        public double CoulombKineticFriction { get; set; } = 0.2;       // [-] coulomb kinetic friction coefficient, f.mu_k_factor

        public bool UseHeave { get; set; } = false;                     // true - use heave, false - no heave
        public double HeaveAmplitude { get; set; } = 0.0;             // [m] heave amplitude(assumed constant over time)
        public double HeavePeriod { get; set; } = 11;              // [s] heave period(assumed constant over time)

        public double TopDriveStartupTime { get; set; } = 0;            // [s] time for starting top drive after connection

        public double LengthBetweenLumpedElements { get; set; } = 30;
        public double MinimumAxialElementLength { get; set; } = 10;     // [m] shorter axial-torsional elements are merged with their neighbours (0 - no merging)
        public double MinimumElementLength { get; set; } = 1.0;         // [m] shorter components (e.g. the bit) are merged with their neighbour into a lateral element with equivalent properties (0 - no merging)

        // Transient hydraulic model. Off keeps the static flow model only; Uncoupled runs the hydraulics next to
        // the mechanics without exchange; in OneWay the hydraulics follows the motion of the string; in TwoWay it
        // also loads the string: pressures, wall shear, jet and interior mud mass enter the mechanics (stage 8).
        public HydraulicCouplingMode HydraulicCouplingMode { get; set; } = HydraulicCouplingMode.Off;
        // A positive length refines the grid below the spacing that the CFL condition gives at the outer time
        // step; the hydraulics then take several sub-steps per outer step (finer profiles, more computation).
        public double HydraulicGridLength { get; set; } = 0;                 // [m] largest grid spacing of the hydraulic model (0 - derived from the time step)
        // The surface back pressure ramps over the same time; 0 applies each set point at once.
        public double HydraulicPumpRampTime { get; set; } = 5;               // [s] time for the pump rate to move from one set point to the next
        // C_d in the orifice law ṁ = C_d·A·√(2ρ·Δp) of the nozzles, A being the total flow area of the bit
        // (0.75 in² when the drill string does not give it); in (0, 1], otherwise the service uses 0.95.
        public double BitNozzleDischargeCoefficient { get; set; } = 0.95;    // [-] discharge coefficient of the bit nozzles
        // Every law but Newtonian is fitted to the rheometer flow curves of the drilling fluid; a simulation without flow
        // curves fails when it starts.
        public HydraulicRheologyModel HydraulicRheologyModel { get; set; } = HydraulicRheologyModel.Newtonian;
        public double HydraulicViscosity { get; set; } = 0.02;               // [Pa.s] viscosity of the Newtonian model
        // What a mud with a yield stress does at rest: Creeps, Sticks or SticksAndGels. Gelling needs sticking, so this is one setting.
        // SticksAndGels needs gel strengths in the drilling fluid (GellingProperties) and a rheology with a yield stress; a simulation
        // without them fails when it starts.
        public HydraulicMudAtRest HydraulicMudAtRest { get; set; } = HydraulicMudAtRest.Creeps;
        // Break-down of the gel in flow, with SticksAndGels only. Values that are not positive (and a share above 1) give the defaults.
        public double HydraulicGelFastFraction { get; set; } = 0.75;         // [-] share of the gel that breaks down fast
        public double HydraulicGelFastBreakTime { get; set; } = 10;          // [s] time constant of the fast part
        public double HydraulicGelSlowBreakTime { get; set; } = 100;         // [s] time constant of the slow part, not below the fast one
        // With gel strengths at several temperatures, the gel follows the temperature along the well. True turns that off: one gel
        // strength at all temperatures. False is the default, also for clients that leave it out.
        public bool HydraulicGelIgnoreTemperature { get; set; } = false;
        // Eccentricity and rotation factors on the annular friction, from the position and rotation of the string
        // in coupling mode OneWay (ignored in the other modes). Inputs outside the fitted ranges are logged.
        public HydraulicAnnularCorrection HydraulicAnnularCorrection { get; set; } = HydraulicAnnularCorrection.None;
    }
}
