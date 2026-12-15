
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;
namespace NORCE.Drilling.Simulator4nDOF.Simulator.BitRockModels
{
    public class Detournay : IBitRock
    {        
        /// <summary>
        /// [-] Bit - rock friction coefficient(used in both Detournay and MSE model)
        /// </summary>
        private double Mu = 0.9;                        
        //todo flytte bitEfficiencyfactor til drillstring?
        private double AlphaROP;                                // ROP filter weight
        /// <summary>
        /// [N] Frictional component of weight on bit (Detournay model)
        /// </summary>
        private double WeightOnBitFrictionComponent;
        /// <summary>
        /// [N.m] Frictional component of torque on bit (Detournay model)
        /// </summary>
        private double TorqueFrictionComponent;
        /// <summary>
        /// [Pa] Rock strength parameter (used in both Detournay model)
        /// </summary>
        private readonly double RockStrength = 100e6;
        /// <summary>
        /// [-] Ratio of vertical to horizontal cutting forces (Detournay model)
        /// </summary>
        private readonly double zeta = .8;
        /// <summary>
        /// [Pa] Bit - rock contact stress (Detournay model)
        /// </summary>
        private readonly double sigma = 60e6;
        /// <summary>
        /// [m] Wear flat length (Detournay model)
        /// </summary>
        private readonly double l = 5e-3;
        /// <summary>
        /// [-] Bit geometry parameter (Detournay model)
        /// </summary>
        private readonly double gamma = 1;
        /// <summary>
        /// [-] Number of blades of the PDC bit (Detournay model)
        /// </summary>
        private readonly double N = 5;                
        /// <summary>
        /// [m/s] Axial velocity of the bit above which it moves into the rock and the contact force is fully mobilized
        /// </summary>
        private const double PenetrationVelocityThreshold = 1e-4;

        private double torqueOnBit;
        private double weightOnBit;
        private double bitAngularVelocity;
        private double bitStrain;

        private double previousDepthOfCut;
        private double diffDepthOfCut;
        private double lastElement;
        private double maxValue;
       
        private double d;
        private double reg;
        private double cuttingWeightOnBit;
        private double cuttingTorque;
        private double ga = 1;
        private double weightOnBitFriction;
        private double torqueFriction;
        public Detournay(
            in SimulatorDrillString drillString,
            in Configuration configuration
            )
        {
            RockStrength = configuration.RockStrengthEpsilon;
            l = configuration.BitWearLength;
            Mu = configuration.BitRockFrictionCoeff;
            N = configuration.PdcBladeNo;
            
            
            /* Alpha ROP is not used! */
            //double dtTemp = axialModel.ElementLength / 
            //    Math.Max(torsionalModel.WaveSpeed, axialModel.WaveSpeed) * 0.80; //As per the CFL condition for the axial / torsional wave equations
            //double fc_ROP = 1.0;                                //[Hz] ROP filter cut-off frequency
            //AlphaROP = 2 * Math.PI * dtTemp * fc_ROP / (2 * Math.PI * dtTemp * fc_ROP + 1); // ROP filter weight
        } 

        public void CalculateInteractionForce(State state, in SimulationParameters parameters, in BitInternalForces bitInternalForces)
        {
            bitAngularVelocity = state.AngularVelocity[state.AngularVelocity.Count - 1]; // [rad/s] Angular velocity of the bit
            bitStrain = (state.ZDisplacement[state.ZDisplacement.Count - 1] - state.ZDisplacement[state.ZDisplacement.Count - 2]) / parameters.Drillstring.AxialElementLength[parameters.Drillstring.AxialElementLength.Count - 1]; // The last axial-torsional element corresponds to the bit
            if (state.BitOnBotton)
            {
                lastElement = state.DepthOfCut[state.DepthOfCut.Count - 1]; // Get the last element of l
                maxValue = Math.Max(lastElement, 0); // Compute max(l(end), 0)
                d = N * maxValue; // Compute d
                // Regularized sign of the bit rotation, smooth below 2π·0.2 rad/s
                double regularization = 2 * Math.PI * 0.2;
                reg = bitAngularVelocity / Math.Sqrt(Math.Pow(bitAngularVelocity, 2) + Math.Pow(regularization, 2));
                // Cutting components (Detournay): W_c = ζ·ε·a·d and T_c = ε·a²·d/2, with ε the intrinsic specific
                // energy of the rock (RockStrength), a the bit radius and d the depth of cut per revolution
                cuttingWeightOnBit = d * parameters.Drillstring.BitRadius * zeta * RockStrength;
                cuttingTorque = d * Math.Pow(parameters.Drillstring.BitRadius, 2) * RockStrength / 2.0 * reg;
                // Bit - rock interaction parameters
                //  Contact (wear flat) component, fully mobilized at a·l·σ while the bit moves into the rock. Otherwise it
                // is a reaction: it holds the part of the string's net push that the cutting does not, up to a·l·σ, so that a
                // bit pressed less than that stays where it is, and a bit that is not pressed is not pushed off bottom
                double fullContactWeight = parameters.Drillstring.BitRadius * l * sigma;
                WeightOnBitFrictionComponent = state.ZVelocity[state.ZVelocity.Count - 1] > PenetrationVelocityThreshold
                    ? fullContactWeight
                    : Math.Min(fullContactWeight, Math.Max(bitInternalForces.AxialForceSum - cuttingWeightOnBit, 0.0));  // [N] Frictional component of weight on bit(Detournay model)
                TorqueFrictionComponent = gamma * Mu * parameters.Drillstring.BitRadius / 2 * WeightOnBitFrictionComponent;                   // [N.m] Frictional component of torque on bit(Detournay model)
                weightOnBitFriction = WeightOnBitFrictionComponent * ga;
            
                torqueFriction = 0.5 * (1 + Math.Exp(-Mu * bitAngularVelocity / (2.0 * Math.PI))) * TorqueFrictionComponent * ga;
                
                double totalBitTorque = bitInternalForces.ElasticTorque - cuttingTorque - torqueFriction;                
                totalBitTorque = (bitAngularVelocity < 0.1) ? Math.Min(totalBitTorque, 0) : 0;              

                double totalWeightOnBit = bitInternalForces.ElasticAxialForce - cuttingWeightOnBit - weightOnBitFriction;
                totalWeightOnBit = (Math.Abs(totalBitTorque) > 1e-3) ? totalWeightOnBit : 0;
            
                // Calculate torque on bit and weight on bit
                torqueOnBit = cuttingTorque + torqueFriction + totalBitTorque;
                weightOnBit = cuttingWeightOnBit + weightOnBitFriction + totalWeightOnBit;
                // Depth of cut of each blade: l_t + (ω·N/2π)·l_x = V on x ∈ [0, 1] (one blade passage), upwind in x with
                // cells of width dxl, so the advection speed per cell is ω·N/(2π·dxl)
                double constant = Math.Max(bitAngularVelocity, 0) * N / (2 * Math.PI * parameters.dxl);
                for (int i = 0; i < state.DepthOfCut.Count; i++)
                {
                    previousDepthOfCut = i == 0 ? 0:state.DepthOfCut[i-1];
                    diffDepthOfCut = state.DepthOfCut[i] - previousDepthOfCut;
                    state.DepthOfCut[i] -= parameters.InnerLoopTimeStep * ( constant * diffDepthOfCut - state.ZVelocity[state.ZVelocity.Count - 1]);        
                }
            }
            else
            {
                torqueOnBit = 0;
                weightOnBit = 0;
            }    
            state.TorqueOnBit = torqueOnBit; 
            state.WeightOnBit = weightOnBit;    
            
            return;
        }           
                
    }
}