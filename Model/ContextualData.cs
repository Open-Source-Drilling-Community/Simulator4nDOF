using NORCE.Drilling.Simulator4nDOF.ModelShared;
using System;

namespace NORCE.Drilling.Simulator4nDOF.Model
{
    public class ContextualData
    {
        public Guid? DrillStringID { get; set; } = null;
        public Guid? DrillingFluidDescriptionID { get; set; } = null;
        public Guid? WellBoreArchitectureID { get; set; } = null;
        public Guid? TrajectoryID { get; set; } = null;
        public Guid? SurveyRunID { get; set; } = null;
        public TrajectoryCalculationType TrajectoryCalculationType { get; set; } = TrajectoryCalculationType.MinimumCurvatureMethod;
        public Guid? RigID { get; set; } = null;
        public Guid? GeothermalPropertiesID { get; set; } = null;        
        public int? CasingID { get; set; } = null;
        public double Temperature { get; set; } = 293;                 // [K] mud temperature at the pump suction
        public double WellheadPressure { get; set; } = 101_325;         // [Pa] absolute pressure where the returns leave the annulus; atmospheric by default, and when not positive
        // [Pa] absolute pressure inside the top of the string, the boundary condition of the static flow model. Not
        // positive (the default): estimated by the service, the pressure of steady circulation at the pump rate of
        // the first set point in the hydraulic model, so that both models start in agreement
        public double SurfacePipePressure { get; set; } = 0;
        public SolverType SolverType { get; set; }
    }
}
