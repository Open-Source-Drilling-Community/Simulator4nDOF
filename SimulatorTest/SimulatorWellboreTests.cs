using System.Runtime.CompilerServices;
using NORCE.Drilling.Simulator4nDOF.ModelShared;
using NORCE.Drilling.Simulator4nDOF.Simulator.DataModel.ParametersModel;

namespace NORCE.Drilling.Simulator4nDOF.SimulatorTest
{
    public class SimulatorWellboreTests
    {
        private const double BitRadius = 0.2159 / 2;

        private static SimulatorDrillString CreateDrillString(int elementCount, double elementLength, double outerRadius)
        {
            // Only the node depths, the node outer radii, the sleeves and the bit radius are used by SimulatorWellbore
            var drillString = (SimulatorDrillString)RuntimeHelpers.GetUninitializedObject(typeof(SimulatorDrillString));
            drillString.RelativeNodeDepth = Enumerable.Range(0, elementCount + 1).Select(i => i * elementLength).ToList();
            drillString.NodeOuterRadius = Enumerable.Repeat(outerRadius, elementCount + 1).ToList();
            drillString.SleeveIndexPosition = new List<int>();
            drillString.BitRadius = BitRadius;
            return drillString;
        }

        private static BoreHoleSize Size(double diameter, double length) => new()
        {
            HoleSize = new GaussianDrillingProperty { GaussianValue = new GaussianDistribution { Mean = diameter } },
            Length = new GaussianDrillingProperty { GaussianValue = new GaussianDistribution { Mean = length } }
        };

        private static CasingSection Casing(double topDepth, params BoreHoleSize[] sizes) => new()
        {
            TopDepth = new GaussianDrillingProperty { GaussianValue = new GaussianDistribution { Mean = topDepth } },
            CasingSectionSizeTable = sizes.ToList()
        };

        [Test]
        public void HoleDiameterIsAvailableAtAnyMeasuredDepth()
        {
            var drillString = CreateDrillString(10, 30, 0.0635);
            var casing = Casing(100, Size(0.2445, 1000), Size(0.2200, 500));
            var openHole = new OpenHoleSection { HoleSizes = new List<BoreHoleSize> { Size(0.2300, 300), Size(0.2250, 400) } };
            var wellbore = new SimulatorWellbore(drillString, casing, openHole);

            Assert.Multiple(() =>
            {
                Assert.That(wellbore.HoleDiameterAt(0), Is.EqualTo(0.2445), "above the casing top: first section");
                Assert.That(wellbore.HoleDiameterAt(600), Is.EqualTo(0.2445));
                Assert.That(wellbore.HoleDiameterAt(1100), Is.EqualTo(0.2445), "on a section boundary: upper section");
                Assert.That(wellbore.HoleDiameterAt(1100.01), Is.EqualTo(0.2200));
                Assert.That(wellbore.HoleDiameterAt(1700), Is.EqualTo(0.2300), "first open-hole size, 1600 to 1900 m");
                Assert.That(wellbore.HoleDiameterAt(2000), Is.EqualTo(0.2250), "second open-hole size, 1900 to 2300 m");
                Assert.That(wellbore.HoleDiameterAt(2400), Is.EqualTo(2 * BitRadius), "below the last section: bit diameter");
            });
        }

        [Test]
        public void HoleDiameterAtTheNodesMatchesTheClearance()
        {
            var drillString = CreateDrillString(40, 30, 0.0635);
            var casing = Casing(0, Size(0.2445, 500), Size(0.2200, 400));
            var openHole = new OpenHoleSection { HoleSizes = new List<BoreHoleSize> { Size(0.2300, 2000) } };
            var wellbore = new SimulatorWellbore(drillString, casing, openHole);

            for (int i = 0; i < drillString.RelativeNodeDepth.Count; i++)
            {
                double expected = 0.5 * wellbore.HoleDiameterAt(drillString.RelativeNodeDepth[i]) - drillString.NodeOuterRadius[i];
                Assert.That(wellbore.DrillStringClearance[i], Is.EqualTo(expected).Within(1e-15), $"node {i} at {drillString.RelativeNodeDepth[i]} m");
            }
        }
    }
}
