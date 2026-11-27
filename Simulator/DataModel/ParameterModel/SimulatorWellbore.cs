using MathNet.Numerics.LinearAlgebra;
using NORCE.Drilling.Simulator4nDOF.Model;
using NORCE.Drilling.Simulator4nDOF.Simulator;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
namespace NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel
{
    public class SimulatorWellbore
    {
        // Move topdrive
        public readonly double WallStiffness = 5.0e7;                 // [N.s/m] coefficient of damping at wellbore wall
        public readonly double WallDamping = 5.0e4;                   // percent of mass imbalance compared to total mass

        // Geometry to be configured
        private List<SimulatorBoreHole> BoreHoleSizes {get; set;}
        public Vector<double> DrillStringClearance;            // [m] drillstring radial clearance to the borehole wall

        private Vector<double> boreholeRadius;                   // [m] Wellbore radius calculation

        // Hole and casing sections for HoleDiameterAt, from top to bottom: bottom MD and inner diameter [m]
        private readonly double[] sectionBottomDepth;
        private readonly double[] sectionDiameter;
        private readonly double bitDiameter;                     // [m] hole diameter below the last section

        public SimulatorWellbore(
            in SimulatorDrillString drillString,
            in CasingSection casingSection,
            OpenHoleSection? openHoleSection = null)
        {
            
            List<SimulatorBoreHole> boreHoleSizes = new();
            double depth = casingSection.TopDepth.GaussianValue.Mean ?? 0;
            foreach (BoreHoleSize boreHoleSize in casingSection.CasingSectionSizeTable)
            {
                boreHoleSizes.Add(
                    new SimulatorBoreHole
                    {
                        Depth = (double ) depth,
                        Diameter = (double) boreHoleSize.HoleSize.GaussianValue.Mean!,
                        Length  = (double) boreHoleSize.Length.GaussianValue.Mean!  
                    }
                );
                depth += boreHoleSize.Length.GaussianValue.Mean ?? 0.0;
            }
            // Sections below the casing, with their depths accumulated, for HoleDiameterAt
            List<SimulatorBoreHole> openHoleSizes = new();
            double openHoleDepth = depth;
            if (openHoleSection?.HoleSizes != null)
            {
                foreach (BoreHoleSize boreHoleSize in openHoleSection.HoleSizes)
                {
                    boreHoleSizes.Add(
                        new SimulatorBoreHole
                        {
                            Depth = (double ) depth,
                            Diameter = (double) boreHoleSize.HoleSize.GaussianValue.Mean!,
                            Length  = (double) boreHoleSize.Length.GaussianValue.Mean!  
                        }
                    );
                    // The list above gives every open-hole size the depth of the casing shoe, because depth
                    // is not accumulated in this loop. The mechanics keeps that behaviour until it is
                    // reviewed; the hydraulic geometry uses accumulated depths.
                    openHoleSizes.Add(
                        new SimulatorBoreHole
                        {
                            Depth = openHoleDepth,
                            Diameter = (double) boreHoleSize.HoleSize.GaussianValue.Mean!,
                            Length  = (double) boreHoleSize.Length.GaussianValue.Mean!
                        }
                    );
                    openHoleDepth += boreHoleSize.Length.GaussianValue.Mean ?? 0.0;
                } 
            }
            BoreHoleSizes = boreHoleSizes;

            List<SimulatorBoreHole> sections = boreHoleSizes.Take(boreHoleSizes.Count - openHoleSizes.Count).Concat(openHoleSizes).ToList();
            sectionBottomDepth = sections.Select(section => section.Depth + section.Length).ToArray();
            sectionDiameter = sections.Select(section => section.Diameter).ToArray();
            bitDiameter = 2.0 * drillString.BitRadius;
            DrillStringClearance = Vector<double>.Build.Dense(drillString.RelativeNodeDepth.Count);

            UpdateWellbore(drillString);
        }
        
        /// <summary>
        /// Bottom MD [m] of each casing or hole section, from top to bottom, with accumulated depths; the
        /// diameter changes there. Below the last one the hole has the bit diameter.
        /// </summary>
        /// <remarks>
        /// The hydraulic model splits the annulus at these depths (casing shoes, hole-size changes), so that
        /// each annular section has a single hole diameter.
        /// </remarks>
        public IReadOnlyList<double> SectionBottomDepths => sectionBottomDepth;

        /// <summary>
        /// Inner diameter [m] of the casing or hole at any measured depth [m]. Above the first section it
        /// is the diameter of the first section, and below the last one it is the bit diameter, as at the
        /// nodes. At the boundary between two sections it is the diameter of the upper one.
        /// </summary>
        public double HoleDiameterAt(double measuredDepth)
        {
            for (int i = 0; i < sectionDiameter.Length; i++)
            {
                if (measuredDepth <= sectionBottomDepth[i])
                    return sectionDiameter[i];
            }
            return bitDiameter;
        }

        public void UpdateWellbore(in SimulatorDrillString drillString)
        {
            // Wellbore radius calculation at each node
            boreholeRadius = Vector<double>.Build.Dense(drillString.RelativeNodeDepth.Count);
            if (DrillStringClearance == null || DrillStringClearance.Count != drillString.RelativeNodeDepth.Count)
                DrillStringClearance = Vector<double>.Build.Dense(drillString.RelativeNodeDepth.Count);
            int index = 0;
            double localRadius;
            for (int i = 0; i < drillString.RelativeNodeDepth.Count; i++)
            {

                // If the node depth is greater than the borehole, go to the next one
                if (index < BoreHoleSizes.Count)
                    index += (drillString.RelativeNodeDepth[i] > (BoreHoleSizes[index].Depth + BoreHoleSizes[index].Length)) ? 1 : 0; 
                // Switch between borehole radius and bit radius
                localRadius = index < BoreHoleSizes.Count ? 0.5 * BoreHoleSizes[index].Diameter : drillString.BitRadius;
                //Update radius list
                boreholeRadius[i] = localRadius;            
            }
            for (int i = 0; i < drillString.RelativeNodeDepth.Count; i++)
            {
                double outerRadius = drillString.SleeveIndexPosition.Contains(i) ? drillString.SleeveOuterRadius : drillString.NodeOuterRadius[i];
                DrillStringClearance[i] = boreholeRadius[i] - outerRadius;                
            }        
        }
    }
}
