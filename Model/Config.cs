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

        // Transient hydraulic model. Off keeps the static flow model only; Uncoupled runs the hydraulics next to
        // the mechanics without exchange (OneWay and TwoWay come with later stages and are rejected for now).
        public HydraulicCouplingMode HydraulicCouplingMode { get; set; } = HydraulicCouplingMode.Off;
        public double HydraulicGridLength { get; set; } = 0;                 // [m] largest grid spacing of the hydraulic model (0 - derived from the time step)
        public double HydraulicPumpRampTime { get; set; } = 5;               // [s] time for the pump rate to move from one set point to the next
        public double BitNozzleDischargeCoefficient { get; set; } = 0.95;    // [-] discharge coefficient of the bit nozzles
        public HydraulicRheologyModel HydraulicRheologyModel { get; set; } = HydraulicRheologyModel.Newtonian; // only Newtonian until stage 4
        public double HydraulicViscosity { get; set; } = 0.02;               // [Pa.s] viscosity of the Newtonian model
    }
}
