using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.Rheology;
using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.SubModels.WallFriction;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics
{
    /// <summary>
    /// Stage 4 of the integration plan, non-Newtonian wall friction: placeholders. The tests that stage 4 must
    /// pass are listed and ignored; the placeholders themselves are checked to refuse being used.
    /// </summary>
    public class NonNewtonianFrictionTests
    {
        private const string Pending = "Stage 4 of the hydraulic integration plan (non-Newtonian wall friction) is not implemented yet.";

        [Test]
        public void PlaceholdersRefuseToBeUsed()
        {
            Assert.Multiple(() =>
            {
                Assert.Throws<NotImplementedException>(() => new BinghamRheology(5.0, 0.02).ShearStress(100.0));
                Assert.Throws<NotImplementedException>(() => new PowerLawRheology(0.5, 0.6).ApparentViscosity(100.0));
                Assert.Throws<NotImplementedException>(() => new HerschelBulkleyRheology(5.0, 0.5, 0.6).ShearStress(100.0));
                Assert.Throws<NotImplementedException>(() => new QuemadaRheology(10.0, 0.01, 50.0).ShearStress(100.0));
                Assert.Throws<NotImplementedException>(() => new RobertsonStiffRheology(0.5, 0.6, 2.0).ShearStress(100.0));
                Assert.Throws<NotImplementedException>(() => new RheologyProviderFromFits().At(1e7, 330.0));
                Assert.Throws<NotImplementedException>(() => new GeneralizedNewtonianWallFriction().Evaluate(new WallFrictionContext()));
            });
        }

        [Test, Ignore(Pending)]
        public void BinghamLaminarPipeFlowFollowsBuckinghamReiner() { }

        [Test, Ignore(Pending)]
        public void QuemadaPipeAndAnnulusFlowMatchTheReferenceCases() { }

        [Test, Ignore(Pending)]
        public void YieldStressHoldsAStaticColumnUpTo4TauYLOverD() { }

        [Test, Ignore(Pending)]
        public void WallShearStressHasNoJumpAcrossRegimeChanges() { }

        [Test, Ignore(Pending)]
        public void HerschelBulkleyAndQuemadaLossesMatchTheReferencesInPipesAndAnnuli() { }

        [Test, Ignore(Pending)]
        public void EveryRheologyModelPassesTheRheologyContract() { }
    }
}
