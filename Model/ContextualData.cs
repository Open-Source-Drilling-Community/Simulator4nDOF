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
        public double WellheadPressure { get; set; } = 100_000;
        public double SurfacePipePressure { get; set; } = 100_000;
        public SolverType SolverType { get; set; }
    }
}
