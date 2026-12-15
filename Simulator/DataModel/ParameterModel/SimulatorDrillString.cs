using MathNet.Numerics.LinearAlgebra;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using SharpYaml.Events;
namespace NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel
{
    /// <summary>
    /// SimulatorDrillString is used to convert a DrillString object from the DrillString Microservice 
    /// onto a simulation ready format. This 
    /// implies that each similar consecutive part of the drill-string will have an 
    /// averaged behaviour with all of the material properties. This is implemented as
    /// a separete class as it can be imported in the future for other models. 
    /// 
    ///     Element description must not contain method-related variables (e.g.: stiffness values).
    /// Those are expected to be calculated at the model's constructor level. 
    ///     To make model consistency easier to mantain, the public variables are split into element-
    /// wise and node-wise. For instance, some properties, such as mass and inertia are from the element  
    ///                       ___________________________
    ///  --------------------|                           |--------------------
    ///        1             |             2             |          3
    ///  --------------------|___________________________|--------------------
    /// 
    ///  Inertia1(Radius1)   |      Inertia2(Radius2)    |   Inertia3(Radius3)    
    ///    Mass1(Radius1)    |        Mass2(Radius2)     |     Mass3(Radius3)
    /// 
    /// However, other relevant properties require the node. For instance, the clearance is computed
    /// at the node, thus, node-wise external radius must be available. Note that node-wise radius will
    /// contain the largest value among the node, given the discontinuity. Element-wise radius is not
    /// ambiguous though.
    /// 
    /// </summary>
    public class SimulatorDrillString
    {

        //Default values
        /// <summary>
        /// [m] Bit radius (used in both Detournay and MSE model)
        /// </summary>
        public double BitRadius = .2159 / 2;
        /// <summary>
        /// [kg / m3] Density of steel
        /// </summary>
        public readonly double SteelDensity = 7850;
        /// <summary>
        /// Poisson ratio of steel
        /// </summary>
        public readonly double PoissonRatio = 0.28;
        /// <summary>
        /// [m] Default tool joint length
        /// </summary>
        public double ToolJointLength = 0.5;

        /// <summary>
        /// [m] Sleeve inner radius
        /// </summary>
        public double SleeveInnerRadius = 0.1651 / 2;
        /// <summary>
        /// [m] Sleeve outer radius
        /// </summary>
        public double SleeveOuterRadius = 0.1905 / 2 + 0.005;
        /// <summary>
        /// [m] Sleeve length
        /// </summary>
        public double SleeveLength = 1.0;
        /// <summary>
        /// [N.s/rad] Sleeve torsional damping coefficient
        /// </summary>
        public double SleeveTorsionalDampingCoefficient = 2.0e2;
        /// <summary>
        /// Axial friction reduction factor due to spur wheels
        /// </summary>
        public double AxialFrictionReduction = 0.99;
        /// <summary>
        /// Added fluid mass coefficient
        /// </summary>
        public readonly double AddedFluidMassCoefficient = 1.7;
        /// <summary>
        /// Percent (fraction?) of mass imbalance compared to total mass - todo rename?
        /// </summary>
        public readonly double MassImbalancePercentage = .05;

        public List<double> RelativeNodeDepth = new();
        public List<double> ElementDepth = new();
        public List<double> ElementLength = new();
        public List<double> ElementDensity = new();
        /// <summary>
        /// [m] Outer radius vector
        /// </summary>
        public List<double> NodeOuterRadius = new();
        /// <summary>
        /// [m] Inner radius vector
        /// </summary>
        public List<double> NodeInnerRadius = new();
        /// <summary>
        /// [m⁴] Second moment of area
        /// </summary>
        public List<double> ElementSecondMomentOfArea = new();                
        /// <summary>
        /// [m] Outer radius vector
        /// </summary>
        public List<double> ElementOuterRadius = new();
        /// <summary>
        /// [m] Inner radius vector
        /// </summary>
        public List<double> ElementInnerRadius = new();
        /// <summary>
        /// [m] Eccentricity vector
        /// </summary>
        public List<double> ElementEccentricity = new();
        /// <summary>
        /// [m^2] Drillpipe outer area vector
        /// </summary>
        public List<double> ElementOuterArea = new();
        /// <summary>
        /// [m^2] Drillpipe inner area vector
        /// </summary>
        public List<double> ElementInnerArea = new();
        /// <summary>
        /// [m^2] Tool joint cross-sectional area vector, computed from the maximum OuterDiameter
        /// and minimum InnerDiameter within each merged component
        /// </summary>
        public List<double> ElementToolJointOuterArea = new();
        /// <summary>
        /// [m^2] Tool joint inner area vector, computed from the minimum InnerDiameter
        /// within each merged component
        /// </summary>
        public List<double> ElementToolJointInnerArea = new();
        /// <summary>
        /// [m^2] Drillpipe cross sectional area vector
        /// </summary>
        public List<double> ElementArea = new();
        /// <summary>
        /// [m^4] Drillpipe moment of inertia vector
        /// </summary>
        public List<double> ElementPolarInertia = new();

        /// <summary>
        /// [-] Linear weight correction factor vector
        /// </summary>
        public List<double> ElementWeightCorrectionFactor = new();
        /// <summary>
        /// [Pa] Young's modulus vector
        /// </summary>
        public List<double> ElementYoungModuli = new();
        /// <summary>
        /// [Pa] Shear modulus vector
        /// </summary>
        public List<double> ElementShearModuli = new();
        /// <summary>
        /// [kg] Added fluid mass
        /// </summary>
        public List<double> ElementFluidAddedMass = new();
        /// <summary>
        /// [kg] Eccentric mass
        /// </summary>
        public List<double> ElementEccentricMass = new();

        /// <summary>
        /// [m] Inactive element length vector
        /// </summary>
        public List<double> InactiveElementLength = new();
        /// <summary>
        /// [kg/m^3] Inactive element density vector
        /// </summary>
        public List<double> InactiveElementDensity = new();

        /// <summary>
        /// [m] Outer radius vector
        /// </summary>
        public List<double> InactiveElementOuterRadius = new();
        /// <summary>
        /// [m] Inner radius vector
        /// </summary>
        public List<double> InactiveElementInnerRadius = new();
        /// <summary>
        /// [m] Eccentricity vector
        /// </summary>
        public List<double> InactiveElementEccentricity = new();
        /// <summary>
        /// [m^2] Drillpipe outer area vector
        /// </summary>
        public List<double> InactiveElementOuterArea = new();
        /// <summary>
        /// [m^2] Drillpipe inner area vector
        /// </summary>
        public List<double> InactiveElementInnerArea = new();

        /// <summary>
        /// [m^2] Tool joint cross-sectional area vector, computed from the maximum OuterDiameter
        /// and minimum InnerDiameter within each merged component
        /// </summary>
        public List<double> InactiveElementToolJointOuterArea = new();
        /// <summary>
        /// [m^2] Tool joint inner area vector, computed from the minimum InnerDiameter
        /// within each merged component
        /// </summary>
        public List<double> InactiveElementToolJointInnerArea = new();

        // Inertial properties
        /// <summary>
        /// [m^4] Drillpipe polar moment of inertia vector
        /// </summary>
        public List<double> InactiveElementPolarInertia = new();
        /// <summary>
        /// [m^2] Drillpipe cross sectional area vector
        /// </summary>
        public List<double> InactiveElementArea = new();
        /// <summary>
        /// [-] Linear weight correction factor vector
        /// </summary>
        public List<double> InactiveElementWeightCorrectionFactor = new();
        /// <summary>
        /// [Pa] Young's modulus vector
        /// </summary>
        public List<double> InactiveElementYoungModuli = new();
        /// <summary>
        /// [Pa] Shear modulus vector
        /// </summary>
        public List<double> InactiveElementShearModuli = new();
        /// <summary>
        /// [kg] Added fluid mass
        /// </summary>
        public List<double> InactiveElementFluidAddedMass = new();
        /// <summary>
        /// [kg] Eccentric mass
        /// </summary>
        public List<double> InactiveElementEccentricMass = new();
        /// <summary>
        /// [m⁴] Inactive second moment of area
        /// </summary>        
        public List<double> InactiveElementSecondMomentOfArea = new();
        /// <summary>
        /// [m] Minimum length of a lateral element. A component shorter than this, such as the bit, is merged with
        /// its neighbour into one component with equivalent properties (see MergeShortComponents). The lateral
        /// bending stiffness grows as 1/L³ while the node mass only grows as L, so a short element sets a very small
        /// stable time step. Zero or less disables the merging.
        /// </summary>
        public double MinimumElementLength = 1.0;

        // Axial-torsional discretization. Each axial-torsional element is a first order finite
        // element that groups consecutive lateral elements. Short components are grouped together
        // until the element reaches MinimumAxialElementLength.
        /// <summary>
        /// [m] Minimum length of an axial-torsional element. Shorter elements limit the stable time step,
        /// in particular with stiffness-proportional damping, so they are merged with their neighbours
        /// </summary>
        public double MinimumAxialElementLength = 10;
        /// <summary>
        /// [-] Number of lateral elements in each active axial-torsional element (top-first)
        /// </summary>
        public List<int> AxialElementLateralCount = new();
        /// <summary>
        /// [-] Number of lateral elements in each inactive axial-torsional element
        /// </summary>
        public List<int> InactiveAxialElementLateralCount = new();
        /// <summary>
        /// [m] Axial-torsional element length
        /// </summary>
        public List<double> AxialElementLength = new();
        /// <summary>
        /// [kg/m³] Axial-torsional element density
        /// </summary>
        public List<double> AxialElementDensity = new();
        /// <summary>
        /// [m²] Axial-torsional element cross-section area
        /// </summary>
        public List<double> AxialElementArea = new();
        /// <summary>
        /// [m⁴] Axial-torsional element polar moment of inertia
        /// </summary>
        public List<double> AxialElementPolarInertia = new();
        /// <summary>
        /// [Pa] Axial-torsional element Young's modulus
        /// </summary>
        public List<double> AxialElementYoungModuli = new();
        /// <summary>
        /// [Pa] Axial-torsional element shear modulus
        /// </summary>
        public List<double> AxialElementShearModuli = new();
        /// <summary>
        /// [-] Lateral node index of each axial-torsional node
        /// </summary>
        public List<int> AxialToLateralNode = new();
        /// <summary>
        /// [-] Axial-torsional element containing each lateral node
        /// </summary>
        public List<int> LateralToAxialElement = new();
        /// <summary>
        /// [-] Natural coordinate (0 at the top node, 1 at the bottom node) of each lateral
        /// node inside its axial-torsional element
        /// </summary>
        public List<double> LateralNaturalCoordinate = new();
                                                       

        // Sleeves - to be configured
        /// <summary>
        /// [m] Distances from bit to each sleeve
        /// </summary>
        public Vector<double> SleeveDistancesFromBit;

        // Sleeves - calculated
        /// <summary>
        /// Total number of sleeves
        /// </summary>
        public int TotalSleeveNumber;
        /// <summary>
        /// Index of sleeves in lumped nodes
        /// </summary>
        public List<int> SleeveIndexPosition;
        /// <summary>
        /// [kg.m^2] Sleeve mass moment of inertia
        /// </summary>
        public double SleeveMassMomentOfInertia;
        /// <summary>
        /// [N.s/rad] Sleeve torsional damping coefficient
        /// </summary>
        public Vector<double> SleeveTorsionalDamping;

        // Structural damping uses Rayleigh damping, C = a·M + b·K
        /// <summary>
        /// [1/s] Torsional mass-proportional damping coefficient a
        /// </summary>
        public double MassProportionalTorsional = 0.35;
        /// <summary>
        /// [s] Torsional stiffness-proportional damping coefficient b
        /// </summary>
        public double StiffnessProportionalTorsional = 0.006;
        /// <summary>
        /// [1/s] Axial mass-proportional damping coefficient a
        /// </summary>
        public double MassProportionalAxial = 0.35;
        /// <summary>
        /// [s] Axial stiffness-proportional damping coefficient b
        /// </summary>
        public double StiffnessProportionalAxial = 0.006;
        /// <summary>
        /// [1/s] Lateral mass-proportional damping coefficient a
        /// </summary>
        public double MassProportionalLateral = 0.0;
        /// <summary>
        /// [s] Lateral stiffness-proportional damping coefficient b
        /// </summary>
        public double StiffnessProportionalLateral = 0.0;
        public double TotalLength;

        //IMU sensors - configure
        /// <summary>
        /// [m] Axial distance (relative to bit depth) of an IMU measuring downhole RPM and accelerations
        /// </summary>
        public double SensorDistanceFromBit = 63;
        /// <summary>
        /// [rad] Polar angle of the accelerometer misalignment
        /// </summary>
        public readonly double SensorMisalignmentPolarAngle = 0 * Math.PI / 180;
        /// <summary>
        /// [rad] Azimuth angle of the accelerometer misalignment
        /// </summary>
        public readonly double SensorMisalignmentAzimuthAngle = 0 * Math.PI / 180;
        /// <summary>
        /// Radial, tangential and axial displacements in the local frame of the accelerometer
        /// </summary>
        public readonly Vector<double> SensorDisplacementsInLocalFrame = Vector<double>.Build.Dense(3, 0);

        //IMU sensors - to be calculated
        public int IndexSensor;
        /// <summary>
        /// [m] Radial distance from centerline of the tool to the accelerometer
        /// </summary>
        public double SensorRadialDistance;


        private List<double> mergedComponentLength = new List<double> { 0.0 };
        private List<double> mergedComponentOuterRadius = new List<double> { 0.0 };
        private List<double> mergedComponentArea = new List<double> { 0.0 };
        private List<double> mergedComponentInnerArea = new List<double> { 0.0 };
        private List<double> mergedComponentOuterArea = new List<double> { 0.0 };
        private List<double> mergedComponentInnerRadius = new List<double> { 0.0 };
        private List<double> mergedComponentInertia = new List<double> { 0.0 };
        private List<double> mergedComponentYoungsModulus = new List<double> { 0.0 };
        private List<double> mergedComponentShearModulus = new List<double> { 0.0 };
        private List<double> mergedComponentDensity = new List<double> { 0.0 };
        private List<double> mergedComponentToolJointMaxOuterDiameter = new List<double> { 0.0 };
        private List<double> mergedComponentToolJointMinInnerDiameter = new List<double> { double.MaxValue };
        private List<double> mergedComponentSecondMomentOfArea = new List<double>();
        private double topOfString;
        
        public SimulatorDrillString(Configuration configuration)
        {
            double expectedElementLength = configuration.ElementLength;
            DrillString drillString = configuration.DrillString;
            double fluidDensity = configuration.FluidDensity;                               
            double bitDepth = configuration.BitDepth;
            topOfString = configuration.TopOfStringPosition;
            BitRadius = configuration.BitRadius;
            SensorDistanceFromBit = configuration.SensorDistanceFromBit; 
            SleeveDistancesFromBit = configuration.SleeveDistancesFromBit;
            SleeveTorsionalDampingCoefficient = configuration.SleeveDamping;
            MassProportionalTorsional = configuration.MassProportionalTorsional;
            StiffnessProportionalTorsional = configuration.StiffnessProportionalTorsional;
            MassProportionalAxial = configuration.MassProportionalAxial;
            StiffnessProportionalAxial = configuration.StiffnessProportionalAxial;
            MassProportionalLateral = configuration.MassProportionalLateral;
            StiffnessProportionalLateral = configuration.StiffnessProportionalLateral;
            MinimumAxialElementLength = configuration.MinimumAxialElementLength;
            MinimumElementLength = configuration.MinimumElementLength;
            #region Drill-String simplification
            // Simplify geometry by merging similar components 
            //  Sections with Count = 0 are repeated zero times: they are not part of the string and are left out
            // of the model, as in the hydraulic geometry (DrillStringHydraulicGeometry.FromDrillString). Left in,
            // such a section would add a zero-length component, whose length-averaged properties are 0/0, or
            // change the tool-joint diameters of the neighbour it is merged with. A negative count is invalid.
            if (drillString.DrillStringSectionList.Any(section => section.Count < 0))
                throw new ArgumentException("A drill-string section has a negative count.");
            List<DrillStringSection> sectionsInString = drillString.DrillStringSectionList.Where(section => section.Count > 0).ToList();
            if (sectionsInString.Count == 0)
                throw new ArgumentException("The drill string has no section with a positive count.");
            List<DrillStringComponentTypes> componentTypeList = new List<DrillStringComponentTypes>
                                                {
                                                    sectionsInString.ElementAt(0).
                                                    SectionComponentList.ElementAt(0).
                                                    Type
                                                };
            // Loop through the sections in the string
            foreach (DrillStringSection section in sectionsInString)
            {
                // Number of times the section is repeated
                int sectionRepetitions = section.Count;
                foreach (DrillStringComponent component in section.SectionComponentList)
                {
                    foreach (DrillStringComponentPart part in component.PartList)
                    {
                        //  Check if the last element is the same type as the previous.
                        // If so, merge them.
                        if (componentTypeList[componentTypeList.Count - 1] == component.Type)
                        {
                            mergedComponentLength[mergedComponentLength.Count - 1] += sectionRepetitions * part.TotalLength;
                            //      Elements in here are to be averaged based on the length.
                            // They will be divided by the mergedComponent length later on
                            mergedComponentYoungsModulus[mergedComponentYoungsModulus.Count - 1] += sectionRepetitions * part.TotalLength * part.YoungModulus;
                            mergedComponentShearModulus[mergedComponentShearModulus.Count - 1] += sectionRepetitions * part.TotalLength
                                    * part.YoungModulus / ( 2.0* ( 1.0 + part.PoissonRatio ) );
                            mergedComponentInertia[mergedComponentInertia.Count - 1] += sectionRepetitions * part.TotalLength * part.FirstCrossSectionTorsionalInertia;
                            mergedComponentOuterRadius[mergedComponentOuterRadius.Count - 1] += 0.5 * sectionRepetitions * part.TotalLength * part.OuterDiameter;
                            mergedComponentArea[mergedComponentArea.Count - 1] += sectionRepetitions * part.TotalLength * part.CrossSectionArea;
                            mergedComponentDensity[mergedComponentDensity.Count - 1] += sectionRepetitions * part.TotalLength * part.MaterialDensity;
                            double innerArea = 0.25 * part.InnerDiameter * part.InnerDiameter * Math.PI;
                            double outerArea = part.CrossSectionArea + innerArea;
                            mergedComponentInnerArea[mergedComponentInnerArea.Count - 1] += sectionRepetitions * part.TotalLength * innerArea;
                            mergedComponentOuterArea[mergedComponentOuterArea.Count - 1] += sectionRepetitions * part.TotalLength * outerArea;
                            mergedComponentInnerRadius[mergedComponentInnerRadius.Count - 1] += 0.5 * sectionRepetitions * part.TotalLength * part.InnerDiameter;
                            mergedComponentToolJointMaxOuterDiameter[mergedComponentToolJointMaxOuterDiameter.Count - 1] = Math.Max(mergedComponentToolJointMaxOuterDiameter[mergedComponentToolJointMaxOuterDiameter.Count - 1], part.OuterDiameter);
                            mergedComponentToolJointMinInnerDiameter[mergedComponentToolJointMinInnerDiameter.Count - 1] = Math.Min(mergedComponentToolJointMinInnerDiameter[mergedComponentToolJointMinInnerDiameter.Count - 1], part.InnerDiameter);
                        }
                        else
                        {
                            //      If the element type is different,
                            // then add one item and start anew.
                            componentTypeList.Add(component.Type);
                            mergedComponentLength.Add(sectionRepetitions * part.TotalLength);
                            //      Elements in here are to be averaged based on the length.
                            // They will be divided by the mergedComponent length later on
                            mergedComponentYoungsModulus.Add(sectionRepetitions * part.TotalLength * part.YoungModulus);
                            mergedComponentShearModulus.Add( sectionRepetitions * part.TotalLength
                                    * part.YoungModulus / ( 2.0* ( 1.0 + part.PoissonRatio ) ) );
                            mergedComponentInertia.Add(sectionRepetitions * part.TotalLength * part.FirstCrossSectionTorsionalInertia);
                            mergedComponentOuterRadius.Add(0.5 * sectionRepetitions * part.TotalLength * part.OuterDiameter);
                            mergedComponentArea.Add(sectionRepetitions * part.TotalLength * part.CrossSectionArea);
                            mergedComponentDensity.Add(sectionRepetitions * part.TotalLength * part.MaterialDensity);
                            double innerArea = 0.25 * part.InnerDiameter * part.InnerDiameter * Math.PI;
                            double outerArea = part.CrossSectionArea + innerArea;
                            mergedComponentInnerArea.Add(sectionRepetitions * part.TotalLength * innerArea);
                            mergedComponentOuterArea.Add(sectionRepetitions * part.TotalLength * outerArea);
                            mergedComponentInnerRadius.Add(0.5 * sectionRepetitions * part.TotalLength * part.InnerDiameter);
                            mergedComponentToolJointMaxOuterDiameter.Add(part.OuterDiameter);
                            mergedComponentToolJointMinInnerDiameter.Add(part.InnerDiameter);
                        }
                    }
                }
            }            
            //  Those properties that are to be averaged are called here and divided 
            // by the length calulated for the merged component
            for (int i = 0; i < mergedComponentLength.Count; i++)
            {
                mergedComponentYoungsModulus[i] /= mergedComponentLength[i];
                mergedComponentShearModulus[i] /= mergedComponentLength[i];
                mergedComponentInertia[i] /= mergedComponentLength[i];
                mergedComponentOuterRadius[i] /= mergedComponentLength[i];
                mergedComponentArea[i] /= mergedComponentLength[i];
                mergedComponentDensity[i] /= mergedComponentLength[i];
                mergedComponentInnerArea[i] /= mergedComponentLength[i];
                mergedComponentOuterArea[i] /= mergedComponentLength[i];
                mergedComponentInnerRadius[i] /= mergedComponentLength[i];
            }
            //  If the drill-string starts with drill-pipes, 
            // then it must be reverted to a Bit/BHA-first order
            bool drillPipesFirst = componentTypeList[0] == DrillStringComponentTypes.DrillPipe ||componentTypeList[0] == DrillStringComponentTypes.HeavyWeightDrillPipe;            
            if (drillPipesFirst)
            {
                componentTypeList.Reverse();
                mergedComponentLength.Reverse();
                mergedComponentOuterRadius.Reverse();
                mergedComponentArea.Reverse();
                mergedComponentInertia.Reverse();
                mergedComponentYoungsModulus.Reverse();
                mergedComponentShearModulus.Reverse();
                mergedComponentDensity.Reverse();
                mergedComponentInnerArea.Reverse();
                mergedComponentOuterArea.Reverse();
                mergedComponentInnerRadius.Reverse();
                mergedComponentToolJointMaxOuterDiameter.Reverse();
                mergedComponentToolJointMinInnerDiameter.Reverse();

            }
            // Second moment of area of each component, from its length-averaged radii
            for (int i = 0; i < mergedComponentLength.Count; i++)
                mergedComponentSecondMomentOfArea.Add(0.25 * Math.PI * (Math.Pow(mergedComponentOuterRadius[i], 4) - Math.Pow(mergedComponentInnerRadius[i], 4)));
            //  Components shorter than the minimum element length are merged with their neighbour
            MergeShortComponents(componentTypeList, MinimumElementLength);
            #endregion
            #region Element Discretization
            //  In here the lumped elements are discretized. There are 
            // two expected circumstances:
            //  I - the merged component length > 2 * Expected Element Length
            //       - divide the section in equally spaced elements
            // II - the merged component length < 2 * Expected Element Length
            //       - Use a single element
            //   The drill-string used for the simulation case might 
            // be smaller than the one provided through the microservice.
            // In this case, there will most likely be unused drill-pipe sections.
            // Those  
            
            //  Current position of the last elemebt in relation to the drill-string
            // length (from the bit)
            double lastElementPosition = 0;
            RelativeNodeDepth.Add(bitDepth);
            int lateralElementsPerAxialElement = Math.Max(configuration.LateralElementsPerAxialElement, 1);

            // Loop through all drill-string length
            for (int i = 0; i < mergedComponentLength.Count; i++)
            {
                // Using this integer notation, if the
                //  max(  floor(length/expectedLength) - 1, 0 ) + 1
                //   will return 1 for all length/expectedLength < 2
                //   will round up the number of elements for all length/expectedLength > 2
                int numberOfElementsInSection = Math.Max((int) Math.Floor(mergedComponentLength[i] / expectedElementLength - 1), 0) + 1;
                //  The axial-torsional elements group consecutive lateral elements of the same component, so
                // their properties are constant. The last group of the component takes the remainder.
                int numberOfAxialElementsInSection = Math.Max(numberOfElementsInSection / lateralElementsPerAxialElement, 1);
                bool groupIsActive = true;
                for (int j = 0; j < numberOfElementsInSection; j++ )
                {
                    int axialIndexInSection = Math.Min(j / lateralElementsPerAxialElement, numberOfAxialElementsInSection - 1);
                    if (j == axialIndexInSection * lateralElementsPerAxialElement)
                    {
                        //  The whole group is either active or inactive. Check if the
                        // last node is still within the expected range
                        groupIsActive = RelativeNodeDepth[RelativeNodeDepth.Count-1] >= topOfString;
                        int lateralCount = (axialIndexInSection == numberOfAxialElementsInSection - 1) ?
                                            numberOfElementsInSection - axialIndexInSection * lateralElementsPerAxialElement :
                                            lateralElementsPerAxialElement;
                        if (groupIsActive)
                            AxialElementLateralCount.Add(lateralCount);
                        else
                            InactiveAxialElementLateralCount.Add(lateralCount);
                    }
                    if (groupIsActive)
                    {
                        // Divide by the number of elements
                        ElementLength.Add( mergedComponentLength[i] / (double) numberOfElementsInSection );
                        //The Element depth is always in-between nodes
                        ElementDepth.Add(RelativeNodeDepth[RelativeNodeDepth.Count-1] - 0.5 * ElementLength[ElementLength.Count-1]);
                        // The node depth
                        RelativeNodeDepth.Add(
                                RelativeNodeDepth[ElementDepth.Count-1] - ElementLength[ElementLength.Count-1]
                            );

                        ElementOuterRadius.Add( mergedComponentOuterRadius[i] );
                        ElementInnerRadius.Add( mergedComponentInnerRadius[i] );                                                  
                        ElementSecondMomentOfArea.Add( mergedComponentSecondMomentOfArea[i] );
                        //  Those properties do not need to be divided, 
                        // as they have been averaged by the length beforehand:
                        ElementDensity.Add( mergedComponentDensity[i] );                        
                        ElementYoungModuli.Add( mergedComponentYoungsModulus[i] );
                        ElementShearModuli.Add( mergedComponentShearModulus[i] );
                        ElementPolarInertia.Add( mergedComponentInertia[i] );
                        ElementArea.Add( mergedComponentArea[i] );                        
                        ElementInnerArea.Add( mergedComponentInnerArea[i] );
                        ElementOuterArea.Add( mergedComponentOuterArea[i] );
                        ElementToolJointOuterArea.Add( Math.PI / 4.0 * mergedComponentToolJointMaxOuterDiameter[i] * mergedComponentToolJointMaxOuterDiameter[i] );
                        ElementToolJointInnerArea.Add( Math.PI / 4.0 * mergedComponentToolJointMinInnerDiameter[i] * mergedComponentToolJointMinInnerDiameter[i] );
                        double volume = mergedComponentArea[i] * mergedComponentLength[i] / (double) numberOfElementsInSection;
                        ElementFluidAddedMass.Add( fluidDensity * volume );
                        ElementEccentricMass.Add( mergedComponentDensity[i] * volume );
                        ElementEccentricity.Add( MassImbalancePercentage * mergedComponentOuterRadius[i]);
                        ElementWeightCorrectionFactor.Add(1.0);
                    }
                    else 
                    {
                        //  If the elements are not part of the initial state, they are nonetheless calculated.
                        // if there drill-string displace downwards enough, a new element will be needed and 
                        // thus the initial configuration shall be preserved.
                        // Divide by the number of elements
                        InactiveElementLength.Add( mergedComponentLength[i] / (double) numberOfElementsInSection );
                        //  Those properties do not need to be divided, 
                        // as they have been averaged by the length beforehand:
                        InactiveElementDensity.Add( mergedComponentDensity[i] );                                              
                        InactiveElementOuterRadius.Add( mergedComponentOuterRadius[i] );
                        InactiveElementSecondMomentOfArea.Add( mergedComponentSecondMomentOfArea[i] );
                        InactiveElementYoungModuli.Add( mergedComponentYoungsModulus[i] );
                        InactiveElementShearModuli.Add( mergedComponentShearModulus[i] );
                        InactiveElementPolarInertia.Add( mergedComponentInertia[i] );
                        InactiveElementArea.Add( mergedComponentArea[i] );  
                        InactiveElementInnerRadius.Add( mergedComponentInnerRadius[i] );
                        InactiveElementInnerArea.Add( mergedComponentInnerArea[i] );
                        InactiveElementOuterArea.Add( mergedComponentOuterArea[i] );
                        InactiveElementToolJointOuterArea.Add( Math.PI / 4.0 * (mergedComponentToolJointMaxOuterDiameter[i] * mergedComponentToolJointMaxOuterDiameter[i]
                            - mergedComponentToolJointMinInnerDiameter[i] * mergedComponentToolJointMinInnerDiameter[i]) );
                        InactiveElementToolJointInnerArea.Add( Math.PI / 4.0 * mergedComponentToolJointMinInnerDiameter[i] * mergedComponentToolJointMinInnerDiameter[i] );
                        double volume = mergedComponentArea[i] * mergedComponentLength[i] / (double) numberOfElementsInSection;
                        InactiveElementFluidAddedMass.Add( fluidDensity * volume );
                        InactiveElementEccentricMass.Add( mergedComponentDensity[i] * volume );
                        InactiveElementEccentricity.Add( MassImbalancePercentage * mergedComponentOuterRadius[i] );        
                        InactiveElementWeightCorrectionFactor.Add(1.0);
                  
                    }
                    lastElementPosition += mergedComponentLength[i] / (double) numberOfElementsInSection;
                }     
            }
            #endregion
            //  Merge the short axial-torsional elements, still in bit-first order. Active and inactive
            // elements are merged separately, as inactive elements are activated one at a time
            AxialElementLateralCount = MergeShortAxialElements(AxialElementLateralCount, ElementLength, MinimumAxialElementLength);
            InactiveAxialElementLateralCount = MergeShortAxialElements(InactiveAxialElementLateralCount, InactiveElementLength, MinimumAxialElementLength);

            // The lists always starts from the bit. However, the rest of the simulator uses from top-first
            ElementLength.Reverse();
            ElementDensity.Reverse();
            ElementOuterRadius.Reverse();
            ElementYoungModuli.Reverse();
            ElementShearModuli.Reverse();
            ElementPolarInertia.Reverse();
            ElementFluidAddedMass.Reverse();
            ElementArea.Reverse();
            ElementInnerRadius.Reverse();
            ElementInnerArea.Reverse();
            ElementOuterArea.Reverse();
            ElementToolJointOuterArea.Reverse();
            ElementToolJointInnerArea.Reverse();
            ElementEccentricMass.Reverse();
            ElementEccentricity.Reverse();
            ElementDepth.Reverse();
            ElementWeightCorrectionFactor.Reverse();
            ElementSecondMomentOfArea.Reverse();
            RelativeNodeDepth.Reverse();

            InactiveElementLength.Reverse();
            InactiveElementDensity.Reverse();
            InactiveElementOuterRadius.Reverse();
            InactiveElementYoungModuli.Reverse();
            InactiveElementShearModuli.Reverse();
            InactiveElementPolarInertia.Reverse();
            InactiveElementFluidAddedMass.Reverse();
            InactiveElementArea.Reverse();
            InactiveElementInnerRadius.Reverse();
            InactiveElementInnerArea.Reverse();
            InactiveElementOuterArea.Reverse();
            InactiveElementToolJointOuterArea.Reverse();
            InactiveElementToolJointInnerArea.Reverse();
            InactiveElementEccentricMass.Reverse();
            InactiveElementEccentricity.Reverse();
            InactiveElementWeightCorrectionFactor.Reverse();
            InactiveElementSecondMomentOfArea.Reverse();
            AxialElementLateralCount.Reverse();
            InactiveAxialElementLateralCount.Reverse();


            NodeOuterRadius.Add(ElementOuterRadius[0]);
            NodeInnerRadius.Add(ElementInnerRadius[0]);
            
            for (int i = 1; i < ElementOuterRadius.Count; i++)
            {
                NodeOuterRadius.Add(Math.Max(ElementOuterRadius[i], ElementOuterRadius[i - 1]));                
                NodeInnerRadius.Add(Math.Min(ElementInnerRadius[i], ElementInnerRadius[i - 1]));                
            }
            NodeOuterRadius.Add(ElementOuterRadius[ElementOuterRadius.Count - 1]);                
            NodeInnerRadius.Add(ElementInnerRadius[ElementInnerRadius.Count - 1]);    

            IndexSensor = Enumerable.Range(0, RelativeNodeDepth.Count)
                .MinBy(i => Math.Abs(RelativeNodeDepth[i] - SensorDistanceFromBit));

            SleeveIndexPosition = SleeveDistancesFromBit
                .Select(sleeveDepth => Enumerable.Range(0, ElementDepth.Count)
                    .MinBy(i => Math.Abs(RelativeNodeDepth[i] - sleeveDepth)))
                .ToList();
            SleeveMassMomentOfInertia = Math.PI / 2.0 * SteelDensity * SleeveLength
                * (Math.Pow(SleeveOuterRadius, 4) - Math.Pow(SleeveInnerRadius, 4)); // [kg.m^2]

            BuildAxialGrid();
        }
        /// <summary>
        /// Builds the axial-torsional element properties and the mapping between the axial-torsional
        /// and the lateral grids from <see cref="AxialElementLateralCount"/>. Each axial-torsional element
        /// is a linear finite element spanning a group of consecutive lateral elements, so every
        /// axial-torsional node is also a lateral node.
        /// </summary>
        public void BuildAxialGrid()
        {
            AxialElementLength.Clear();
            AxialElementDensity.Clear();
            AxialElementArea.Clear();
            AxialElementPolarInertia.Clear();
            AxialElementYoungModuli.Clear();
            AxialElementShearModuli.Clear();
            AxialToLateralNode.Clear();
            LateralToAxialElement.Clear();
            LateralNaturalCoordinate.Clear();

            AxialToLateralNode.Add(0);
            int firstLateralElement = 0;
            for (int e = 0; e < AxialElementLateralCount.Count; e++)
            {
                int lateralCount = AxialElementLateralCount[e];
                //  An element may span several components. Its equivalent properties keep the total mass ρ·A·L,
                // the total rotational inertia ρ·J·L, and the series axial and torsional stiffnesses
                // 1/k = Σ L_k/(E_k·A_k) and 1/k = Σ L_k/(G_k·J_k). They reduce to the component properties
                // when the element spans a single component.
                double length = 0;
                double areaTimesLength = 0;
                double mass = 0;
                double rotationalInertia = 0;
                double axialFlexibility = 0;
                double torsionalFlexibility = 0;
                for (int k = firstLateralElement; k < firstLateralElement + lateralCount; k++)
                {
                    length += ElementLength[k];
                    areaTimesLength += ElementArea[k] * ElementLength[k];
                    mass += ElementDensity[k] * ElementArea[k] * ElementLength[k];
                    rotationalInertia += ElementDensity[k] * ElementPolarInertia[k] * ElementLength[k];
                    axialFlexibility += ElementLength[k] / (ElementYoungModuli[k] * ElementArea[k]);
                    torsionalFlexibility += ElementLength[k] / (ElementShearModuli[k] * ElementPolarInertia[k]);
                }
                double area = areaTimesLength / length;
                double density = mass / (area * length);
                // Density-weighted polar inertia, so that density·J·L is the rotational inertia of the element
                double polarInertia = rotationalInertia / (density * length);
                AxialElementLength.Add(length);
                AxialElementDensity.Add(density);
                AxialElementArea.Add(area);
                AxialElementPolarInertia.Add(polarInertia);
                AxialElementYoungModuli.Add(length / (area * axialFlexibility));
                AxialElementShearModuli.Add(length / (polarInertia * torsionalFlexibility));
                // Natural coordinate of each lateral node inside the axial-torsional element
                double position = 0;
                for (int k = firstLateralElement; k < firstLateralElement + lateralCount; k++)
                {
                    LateralToAxialElement.Add(e);
                    LateralNaturalCoordinate.Add(position / length);
                    position += ElementLength[k];
                }
                firstLateralElement += lateralCount;
                AxialToLateralNode.Add(firstLateralElement);
            }
            if (firstLateralElement != ElementLength.Count)
                throw new InvalidOperationException($"The axial-torsional grid covers {firstLateralElement} lateral elements, but there are {ElementLength.Count}.");
            // The bit node is the last node of both grids
            LateralToAxialElement.Add(AxialElementLateralCount.Count - 1);
            LateralNaturalCoordinate.Add(1.0);
        }
        /// <summary>
        /// Merges each component shorter than <paramref name="minimumLength"/> with its neighbour away from the bit
        /// (with the one towards the bit for the last component), until no component is shorter or only one is left.
        /// The lists are in bit-first order and hold the component properties.
        /// </summary>
        /// <param name="componentTypes">Component types, in the same order; the merged component keeps the type of the first one.</param>
        /// <param name="minimumLength">[m] Minimum component length. Zero or less disables the merging.</param>
        private void MergeShortComponents(List<DrillStringComponentTypes> componentTypes, double minimumLength)
        {
            if (minimumLength <= 0)
                return;
            int i = 0;
            while (i < mergedComponentLength.Count && mergedComponentLength.Count > 1)
            {
                if (mergedComponentLength[i] >= minimumLength)
                {
                    i++;
                    continue;
                }
                int first = i < mergedComponentLength.Count - 1 ? i : i - 1;
                MergeComponentPair(first);
                componentTypes.RemoveAt(first + 1);
                i = first;
            }
        }
        /// <summary>
        /// Replaces the components <paramref name="first"/> and <paramref name="first"/> + 1 by one component with
        /// equivalent properties. They keep:
        /// <list type="bullet">
        /// <item>the mass Σ ρ·A·L and the rotational inertia Σ ρ·J·L;</item>
        /// <item>the series axial, torsional and bending stiffnesses: L/(E·A) = Σ L_k/(E_k·A_k), L/(G·J) = Σ L_k/(G_k·J_k)
        /// and L/(E·I) = Σ L_k/(E_k·I_k);</item>
        /// <item>the steel, bore and outer volumes, and the inner radius, as length averages.</item>
        /// </list>
        /// The outer radius is the largest of the two, as it is used for the contact with the wellbore and the
        /// clearance; so are the tool-joint diameters (largest outer, smallest inner).
        /// </summary>
        /// <param name="first">Index of the first component of the pair, in bit-first order.</param>
        private void MergeComponentPair(int first)
        {
            int a = first, b = first + 1;
            double la = mergedComponentLength[a], lb = mergedComponentLength[b];
            double length = la + lb;
            double area = (mergedComponentArea[a] * la + mergedComponentArea[b] * lb) / length;
            double mass = mergedComponentDensity[a] * mergedComponentArea[a] * la + mergedComponentDensity[b] * mergedComponentArea[b] * lb;
            double density = mass / (area * length);
            double polarInertia = (mergedComponentDensity[a] * mergedComponentInertia[a] * la + mergedComponentDensity[b] * mergedComponentInertia[b] * lb) / (density * length);
            double youngModulus = length / (area * (la / (mergedComponentYoungsModulus[a] * mergedComponentArea[a]) + lb / (mergedComponentYoungsModulus[b] * mergedComponentArea[b])));
            double shearModulus = length / (polarInertia * (la / (mergedComponentShearModulus[a] * mergedComponentInertia[a]) + lb / (mergedComponentShearModulus[b] * mergedComponentInertia[b])));
            double secondMomentOfArea = length / (youngModulus * (la / (mergedComponentYoungsModulus[a] * mergedComponentSecondMomentOfArea[a])
                                                                + lb / (mergedComponentYoungsModulus[b] * mergedComponentSecondMomentOfArea[b])));
            static double LengthAverage(List<double> values, int a, int b, double la, double lb) => (values[a] * la + values[b] * lb) / (la + lb);
            double innerArea = LengthAverage(mergedComponentInnerArea, a, b, la, lb);
            double outerArea = LengthAverage(mergedComponentOuterArea, a, b, la, lb);
            double innerRadius = LengthAverage(mergedComponentInnerRadius, a, b, la, lb);

            mergedComponentLength[a] = length;
            mergedComponentArea[a] = area;
            mergedComponentDensity[a] = density;
            mergedComponentInertia[a] = polarInertia;
            mergedComponentYoungsModulus[a] = youngModulus;
            mergedComponentShearModulus[a] = shearModulus;
            mergedComponentSecondMomentOfArea[a] = secondMomentOfArea;
            mergedComponentInnerArea[a] = innerArea;
            mergedComponentOuterArea[a] = outerArea;
            mergedComponentInnerRadius[a] = innerRadius;
            mergedComponentOuterRadius[a] = Math.Max(mergedComponentOuterRadius[a], mergedComponentOuterRadius[b]);
            mergedComponentToolJointMaxOuterDiameter[a] = Math.Max(mergedComponentToolJointMaxOuterDiameter[a], mergedComponentToolJointMaxOuterDiameter[b]);
            mergedComponentToolJointMinInnerDiameter[a] = Math.Min(mergedComponentToolJointMinInnerDiameter[a], mergedComponentToolJointMinInnerDiameter[b]);
            foreach (List<double> list in new[] { mergedComponentLength, mergedComponentArea, mergedComponentDensity, mergedComponentInertia,
                                                  mergedComponentYoungsModulus, mergedComponentShearModulus, mergedComponentSecondMomentOfArea,
                                                  mergedComponentInnerArea, mergedComponentOuterArea, mergedComponentInnerRadius, mergedComponentOuterRadius,
                                                  mergedComponentToolJointMaxOuterDiameter, mergedComponentToolJointMinInnerDiameter })
                list.RemoveAt(b);
        }
        /// <summary>
        /// Merges consecutive axial-torsional elements until each one is at least <paramref name="minimumLength"/> long.
        /// The elements are walked from the first one, and a short remainder at the end is merged into the previous element.
        /// </summary>
        /// <param name="lateralCounts">Number of lateral elements in each axial-torsional element.</param>
        /// <param name="elementLengths">Lateral element lengths, in the same order as <paramref name="lateralCounts"/>.</param>
        /// <param name="minimumLength">[m] Minimum axial-torsional element length. Zero or less disables the merging.</param>
        /// <returns>Number of lateral elements in each merged axial-torsional element.</returns>
        public static List<int> MergeShortAxialElements(IReadOnlyList<int> lateralCounts, IReadOnlyList<double> elementLengths, double minimumLength)
        {
            if (minimumLength <= 0)
                return lateralCounts.ToList();
            List<int> merged = new();
            int lateralElement = 0;
            int count = 0;
            double length = 0;
            foreach (int lateralCount in lateralCounts)
            {
                for (int k = lateralElement; k < lateralElement + lateralCount; k++)
                    length += elementLengths[k];
                lateralElement += lateralCount;
                count += lateralCount;
                if (length >= minimumLength)
                {
                    merged.Add(count);
                    count = 0;
                    length = 0;
                }
            }
            if (count > 0)
            {
                if (merged.Count > 0)
                    merged[^1] += count;
                else
                    merged.Add(count);
            }
            return merged;
        }
        /// <summary>
        /// First order (linear) shape functions of the axial-torsional elements.
        /// </summary>
        /// <param name="naturalCoordinate">Natural coordinate inside the element, from 0 (top node) to 1 (bottom node).</param>
        public static (double N1, double N2) ShapeFunctions(double naturalCoordinate)
        {
            return (1.0 - naturalCoordinate, naturalCoordinate);
        }
        /// <summary>
        /// Linearly interpolates an axial-torsional nodal value to lateral node <paramref name="k"/>.
        /// </summary>
        public double InterpolateToLateral(IList<double> axialNodal, int k)
        {
            int e = LateralToAxialElement[k];
            (double n1, double n2) = ShapeFunctions(LateralNaturalCoordinate[k]);
            return n1 * axialNodal[e] + n2 * axialNodal[e + 1];
        }
        /// <summary>
        /// Linearly interpolates axial-torsional nodal values to all lateral nodes.
        /// </summary>
        public void InterpolateToLateral(IList<double> axialNodal, IList<double> lateralNodal)
        {
            for (int k = 0; k < lateralNodal.Count; k++)
            {
                lateralNodal[k] = InterpolateToLateral(axialNodal, k);
            }
        }
        /// <summary>
        /// Converts point loads applied at the lateral nodes into the consistent nodal load vector of the
        /// axial-torsional elements, F_e += N1·F_k and F_e+1 += N2·F_k. It preserves the total load and its moment.
        /// </summary>
        public void ConsistentNodalLoad(IList<double> lateralPointLoads, IList<double> axialNodalLoads)
        {
            for (int j = 0; j < axialNodalLoads.Count; j++)
            {
                axialNodalLoads[j] = 0.0;
            }
            for (int k = 0; k < lateralPointLoads.Count; k++)
            {
                int e = LateralToAxialElement[k];
                (double n1, double n2) = ShapeFunctions(LateralNaturalCoordinate[k]);
                axialNodalLoads[e] += n1 * lateralPointLoads[k];
                axialNodalLoads[e + 1] += n2 * lateralPointLoads[k];
            }
        }
        /// <summary>
        /// Activates the first inactive axial-torsional element and all of its lateral elements
        /// at the top of the string.
        /// </summary>
        /// <returns>The number of lateral elements added and the length of the new axial-torsional element.</returns>
        public (int LateralElementsAdded, double AddedLength) ActivateAxialElement()
        {
            if (InactiveAxialElementLateralCount.Count == 0)
                return (0, 0.0);
            int lateralCount = InactiveAxialElementLateralCount[0];
            double addedLength = 0;
            for (int k = 0; k < lateralCount; k++)
            {
                ActivateElements();
                addedLength += ElementLength[0];
            }
            AxialElementLateralCount.Insert(0, lateralCount);
            if (InactiveAxialElementLateralCount.Count > 1) InactiveAxialElementLateralCount.RemoveAt(0);
            BuildAxialGrid();
            return (lateralCount, addedLength);
        }
        public void ActivateElements()
        {
             // Insert first inactive element at the top of each active list
            ElementLength.Insert(0, InactiveElementLength[0]);
            ElementDensity.Insert(0, InactiveElementDensity[0]);
            NodeOuterRadius.Insert(0, InactiveElementOuterRadius[0]);
            NodeInnerRadius.Insert(0, InactiveElementInnerRadius[0]);
            ElementEccentricity.Insert(0, InactiveElementEccentricity[0]);
            ElementOuterArea.Insert(0, InactiveElementOuterArea[0]);
            ElementInnerArea.Insert(0, InactiveElementInnerArea[0]);
            ElementToolJointOuterArea.Insert(0, InactiveElementToolJointOuterArea[0]);
            ElementToolJointInnerArea.Insert(0, InactiveElementToolJointInnerArea[0]);
            ElementArea.Insert(0, InactiveElementArea[0]);
            ElementPolarInertia.Insert(0, InactiveElementPolarInertia[0]);
            ElementWeightCorrectionFactor.Insert(0, InactiveElementWeightCorrectionFactor[0]);
            ElementYoungModuli.Insert(0, InactiveElementYoungModuli[0]);
            ElementShearModuli.Insert(0, InactiveElementShearModuli[0]);
            ElementFluidAddedMass.Insert(0, InactiveElementFluidAddedMass[0]);
            ElementEccentricMass.Insert(0, InactiveElementEccentricMass[0]);
            ElementSecondMomentOfArea.Insert(0, InactiveElementSecondMomentOfArea[0]);
           
            RelativeNodeDepth.Insert(0, topOfString);
            // Add the length of the new element to all the depth nodes
            for (int i = 1; i < RelativeNodeDepth.Count; i++)
            {
                RelativeNodeDepth[i] += ElementLength[0];
            }

            // Remove the first element from each inactive list, only if it has more than 1 element
            if (InactiveElementLength.Count > 1) InactiveElementLength.RemoveAt(0);
            if (InactiveElementDensity.Count > 1) InactiveElementDensity.RemoveAt(0);
            if (InactiveElementOuterRadius.Count > 1) InactiveElementOuterRadius.RemoveAt(0);
            if (InactiveElementInnerRadius.Count > 1) InactiveElementInnerRadius.RemoveAt(0);
            if (InactiveElementEccentricity.Count > 1) InactiveElementEccentricity.RemoveAt(0);
            if (InactiveElementOuterArea.Count > 1) InactiveElementOuterArea.RemoveAt(0);
            if (InactiveElementInnerArea.Count > 1) InactiveElementInnerArea.RemoveAt(0);
            if (InactiveElementToolJointOuterArea.Count > 1) InactiveElementToolJointOuterArea.RemoveAt(0);
            if (InactiveElementToolJointInnerArea.Count > 1) InactiveElementToolJointInnerArea.RemoveAt(0);
            if (InactiveElementPolarInertia.Count > 1) InactiveElementPolarInertia.RemoveAt(0);
            if (InactiveElementArea.Count > 1) InactiveElementArea.RemoveAt(0);
            if (InactiveElementWeightCorrectionFactor.Count > 1) InactiveElementWeightCorrectionFactor.RemoveAt(0);
            if (InactiveElementYoungModuli.Count > 1) InactiveElementYoungModuli.RemoveAt(0);
            if (InactiveElementShearModuli.Count > 1) InactiveElementShearModuli.RemoveAt(0);
            if (InactiveElementFluidAddedMass.Count > 1) InactiveElementFluidAddedMass.RemoveAt(0);
            if (InactiveElementEccentricMass.Count > 1) InactiveElementEccentricMass.RemoveAt(0);
            if (InactiveElementSecondMomentOfArea.Count > 1) InactiveElementSecondMomentOfArea.RemoveAt(0);        
        }
    }
}
