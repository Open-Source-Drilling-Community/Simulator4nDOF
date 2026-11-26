using NORCE.Drilling.Simulator4nDOF.Simulator.Hydraulics.Network.BoundaryConditions;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest.Hydraulics.Contracts
{
    /// <summary>Contract of <see cref="IHydraulicBoundaryCondition"/>.</summary>
    public abstract class HydraulicBoundaryConditionContract
    {
        protected abstract IHydraulicBoundaryCondition CreateBoundaryCondition();

        private static readonly double[] Times = { 0.0, 0.01, 1.0, 30.0, 3600.0, 86400.0 };

        [Test]
        public void KindNeverChanges()
        {
            IHydraulicBoundaryCondition boundary = CreateBoundaryCondition();
            HydraulicBoundaryKind kind = boundary.Kind;
            foreach (double t in Times)
            {
                boundary.Evaluate(t);
                Assert.That(boundary.Kind, Is.EqualTo(kind));
            }
        }

        [Test]
        public void ValuesAreFiniteAndPressuresAreAbsolute()
        {
            IHydraulicBoundaryCondition boundary = CreateBoundaryCondition();
            Assert.Multiple(() =>
            {
                foreach (double t in Times)
                {
                    double value = boundary.Evaluate(t);
                    Assert.That(double.IsFinite(value), $"value at t = {t} s");
                    if (boundary.Kind == HydraulicBoundaryKind.Pressure)
                        Assert.That(value, Is.GreaterThan(0.0), $"absolute pressure at t = {t} s");
                }
            });
        }
    }

    public class ConstantMassRateBoundaryConditionContract : HydraulicBoundaryConditionContract
    {
        protected override IHydraulicBoundaryCondition CreateBoundaryCondition() => new MassRateBoundaryCondition(42.0);
    }

    public class RampedMassRateBoundaryConditionContract : HydraulicBoundaryConditionContract
    {
        protected override IHydraulicBoundaryCondition CreateBoundaryCondition() => new MassRateBoundaryCondition(t => 42.0 * Math.Min(1.0, t / 30.0));
    }

    public class PressureBoundaryConditionContract : HydraulicBoundaryConditionContract
    {
        protected override IHydraulicBoundaryCondition CreateBoundaryCondition() => new PressureBoundaryCondition(101325.0);
    }

    public class ClosedEndBoundaryConditionContract : HydraulicBoundaryConditionContract
    {
        protected override IHydraulicBoundaryCondition CreateBoundaryCondition() => new ClosedEndBoundaryCondition();
    }

    public class RampMassRateBoundaryConditionContract : HydraulicBoundaryConditionContract
    {
        protected override IHydraulicBoundaryCondition CreateBoundaryCondition() => MassRateBoundaryCondition.Ramp(42.0, 10.0, 1.0);
    }

    public class ValveClosureBoundaryConditionContract : HydraulicBoundaryConditionContract
    {
        protected override IHydraulicBoundaryCondition CreateBoundaryCondition() => MassRateBoundaryCondition.Closure(-42.0, 2.0, 5.0, 2.0);
    }
}
