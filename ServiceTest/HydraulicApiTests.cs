using System.Text.Json;
using System.Text.Json.Nodes;
using NORCE.Drilling.Simulator4nDOF.ModelShared;

namespace NORCE.Drilling.Simulator4nDOF.ServiceTest;

/// <summary>
/// Stage 5 of the hydraulic integration plan: the transient hydraulic model in the published API. These tests
/// read the OpenAPI bundle the service publishes and the generated client model, so they need no running
/// service.
/// </summary>
public class HydraulicApiTests
{
    private static JsonObject Schemas()
    {
        string schemaPath = Path.GetFullPath(Path.Combine(
            TestContext.CurrentContext.TestDirectory,
            "..", "..", "..", "..", "Service", "wwwroot", "json-schema", "Simulator4nDOFMergedModel.json"));
        return JsonNode.Parse(File.ReadAllText(schemaPath))!["components"]!["schemas"]!.AsObject();
    }

    private static JsonObject Properties(JsonObject schemas, string name) => schemas[name]!["properties"]!.AsObject();

    [Test]
    public void PublishedApiDescribesTheHydraulicModel()
    {
        JsonObject schemas = Schemas();
        JsonObject config = Properties(schemas, "Config");
        JsonObject setPoints = Properties(schemas, "SetPoints");
        JsonObject scalars = Properties(schemas, "Scalars");
        JsonObject profiles = Properties(schemas, "Profiles");
        string[] modes = schemas["HydraulicCouplingMode"]!["enum"]!.AsArray().Select(value => value!.GetValue<string>()).ToArray();
        string[] rheologies = schemas["HydraulicRheologyModel"]!["enum"]!.AsArray().Select(value => value!.GetValue<string>()).ToArray();
        string[] corrections = schemas["HydraulicAnnularCorrection"]!["enum"]!.AsArray().Select(value => value!.GetValue<string>()).ToArray();
        string[] atRest = schemas["HydraulicMudAtRest"]!["enum"]!.AsArray().Select(value => value!.GetValue<string>()).ToArray();
        Assert.Multiple(() =>
        {
            Assert.That(config["HydraulicCouplingMode"]!["$ref"]!.GetValue<string>(), Does.EndWith("/HydraulicCouplingMode"));
            Assert.That(modes, Is.EqualTo(new[] { "Off", "Uncoupled", "OneWay", "TwoWay" }));
            Assert.That(rheologies, Does.Contain("Newtonian").And.Contain("HerschelBulkley"));
            // Stage 7: eccentricity and rotation factors on the annular friction, in mode OneWay
            Assert.That(config["HydraulicAnnularCorrection"]!["$ref"]!.GetValue<string>(), Does.EndWith("/HydraulicAnnularCorrection"));
            Assert.That(corrections, Is.EqualTo(new[] { "None", "EccentricityAndRotation" }));
            // Sticking and gelling are one setting, since the second needs the first
            Assert.That(config["HydraulicMudAtRest"]!["$ref"]!.GetValue<string>(), Does.EndWith("/HydraulicMudAtRest"));
            Assert.That(atRest, Is.EqualTo(new[] { "Creeps", "Sticks", "SticksAndGels" }));
            Assert.That(config["HydraulicGelIgnoreTemperature"]!["type"]!.GetValue<string>(), Is.EqualTo("boolean"));
            foreach (string name in new[] { "HydraulicGridLength", "HydraulicPumpRampTime", "BitNozzleDischargeCoefficient", "HydraulicViscosity",
                "HydraulicGelFastFraction", "HydraulicGelFastBreakTime", "HydraulicGelSlowBreakTime" })
                Assert.That(config[name]!["type"]!.GetValue<string>(), Is.EqualTo("number"), $"Config.{name}");
            foreach (string name in new[] { "FlowRate", "SurfaceBackPressure" })
                Assert.That(setPoints[name]!["type"]!.GetValue<string>(), Is.EqualTo("number"), $"SetPoints.{name}");
            foreach (string name in new[] { "TopOfStringPressure", "BottomholePressure", "ECDAtBit", "FlowRateIn", "FlowRateOut", "BitPressureDrop", "PitVolumeChange" })
                Assert.That(scalars[name]!["items"]!["type"]!.GetValue<string>(), Is.EqualTo("number"), $"Scalars.{name}");
            foreach (string name in new[] { "StringPressure", "AnnulusPressure", "AnnulusECD", "StringVelocity", "AnnulusVelocity", "StringDensity", "AnnulusDensity" })
                Assert.That(profiles[name]!["items"]!["type"]!.GetValue<string>(), Is.EqualTo("number"), $"Profiles.{name}");
        });
    }

    [Test]
    public void ClientModelCarriesTheHydraulicFields()
    {
        var simulation = new Simulation
        {
            Config = new Config { HydraulicCouplingMode = HydraulicCouplingMode.OneWay, HydraulicViscosity = 0.03, BitNozzleDischargeCoefficient = 0.9, HydraulicAnnularCorrection = HydraulicAnnularCorrection.EccentricityAndRotation, HydraulicMudAtRest = HydraulicMudAtRest.SticksAndGels, HydraulicGelFastBreakTime = 12.0, HydraulicGelIgnoreTemperature = true },
            SetPointsList = new List<SetPoints> { new() { TimeDuration = 60, FlowRate = 0.035, SurfaceBackPressure = 2e6 } },
            Results = new Results
            {
                Scalars = new Scalars { TopOfStringPressure = new List<double> { 2.1e7 }, ECDAtBit = new List<double> { 1715.0 } },
                Profiles = new List<Profiles> { new() { AnnulusECD = new List<double> { 1712.0, 1713.0 } } }
            }
        };
        string json = JsonSerializer.Serialize(simulation);
        Simulation copy = JsonSerializer.Deserialize<Simulation>(json)!;
        Assert.Multiple(() =>
        {
            Assert.That(json, Does.Contain("\"HydraulicCouplingMode\":\"OneWay\""), "enums travel as strings, as the service writes them");
            Assert.That(json, Does.Contain("\"HydraulicAnnularCorrection\":\"EccentricityAndRotation\""));
            Assert.That(copy.Config.HydraulicCouplingMode, Is.EqualTo(HydraulicCouplingMode.OneWay));
            Assert.That(copy.Config.HydraulicAnnularCorrection, Is.EqualTo(HydraulicAnnularCorrection.EccentricityAndRotation));
            Assert.That(copy.Config.HydraulicViscosity, Is.EqualTo(0.03));
            Assert.That(json, Does.Contain("\"HydraulicMudAtRest\":\"SticksAndGels\""));
            Assert.That(copy.Config.HydraulicMudAtRest, Is.EqualTo(HydraulicMudAtRest.SticksAndGels));
            Assert.That(copy.Config.HydraulicGelFastBreakTime, Is.EqualTo(12.0));
            Assert.That(copy.Config.HydraulicGelIgnoreTemperature, Is.True);
            Assert.That(copy.SetPointsList.Single().FlowRate, Is.EqualTo(0.035));
            Assert.That(copy.SetPointsList.Single().SurfaceBackPressure, Is.EqualTo(2e6));
            Assert.That(copy.Results.Scalars.TopOfStringPressure, Is.EqualTo(new[] { 2.1e7 }));
            Assert.That(copy.Results.Profiles.Single().AnnulusECD, Is.EqualTo(new[] { 1712.0, 1713.0 }));
        });
    }

    [Test]
    public void SimulationsStoredBeforeTheHydraulicModelStillLoad()
    {
        // A configuration and set points written before stage 5, without the hydraulic fields
        const string json = """
            {
              "Config": { "VirtualSensorPositionFromBit": 63, "LengthBetweenLumpedElements": 30 },
              "SetPointsList": [ { "TimeDuration": 10, "SurfaceRPM": 4.2, "TopOfStringVelocity": 0 } ]
            }
            """;
        Simulation simulation = JsonSerializer.Deserialize<Simulation>(json)!;
        Assert.Multiple(() =>
        {
            Assert.That(simulation.Config.HydraulicCouplingMode, Is.EqualTo(HydraulicCouplingMode.Off), "the hydraulic model stays off");
            Assert.That(simulation.Config.HydraulicAnnularCorrection, Is.EqualTo(HydraulicAnnularCorrection.None), "and uncorrected");
            Assert.That(simulation.Config.HydraulicMudAtRest, Is.EqualTo(HydraulicMudAtRest.Creeps), "without sticking or gelling");
            Assert.That(simulation.SetPointsList.Single().FlowRate, Is.EqualTo(0.0));
        });
    }
}
