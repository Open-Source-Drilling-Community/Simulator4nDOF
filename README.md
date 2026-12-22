# Simulator4nDOF

The Simulator4nDOF repository hosts a microservice and client webapp for running near real-time 4n degree of freedom transient torque and drag simulations, as described in detail in SPE paper [https://doi.org/10.2118/230785-MS](https://doi.org/10.2118/230785-MS)

# Simulator4nDOF - Model definition

Every model is defined as a variation of IModel< ModelType > interaface. In this case, each IModel must contain a definition of the treatment in case of addition of a lumped parameter and a definition of how the accelerations/forces are calculated.

An ODE solver option requires a model input. It is when the accelerations are calculated. This choice was made to facilitate the addition of new solvers/models.

## Transient hydraulic model

Next to the mechanics, the simulator can run a transient hydraulic model of the circulation system, based on E. Cayeux, *Multi-component, multi-phase, transient hydraulic model based on the method of characteristics* (OMAE2026-176602). It is switched on by `Config.HydraulicCouplingMode`:

- `Off` (default): no hydraulic model; the mechanics uses the static flow model, as before.
- `Uncoupled`: the hydraulic model runs over every outer step, driven by the `FlowRate` (pump rate at pump-suction conditions) and `SurfaceBackPressure` set points. Nothing is exchanged with the mechanics, whose results are unchanged.
- `OneWay` and `TwoWay` (the drill string driving the hydraulics, and back) are not implemented yet and are rejected.

What it models:

- The U-tube of the well: the string interior from the pump, the bit nozzles, the annulus up to the wellhead at MD 0, and the open hole below the bit.
- The geometry comes from the raw drill-string parts, the casing and hole sizes and the trajectory, at the initial position of the string. Tool joints are distributed minor losses. Components too short to resolve are lumped: tools by their pressure-loss constants when given, otherwise by geometric friction.
- One liquid, with the polynomial PVT law of the drilling fluid and the geothermal temperature profile.
- Newtonian wall friction (`Config.HydraulicViscosity`): the exact laminar stresses, with moving walls, and the transitional and turbulent friction of Reed and Pilehvari (1993) from the Rheology package.
- Non-Newtonian wall friction from the `OSDC.DotnetLibraries.Drilling.Rheology` package (`Config.HydraulicRheologyModel` = `Bingham`, `PowerLaw`, `HerschelBulkley`, `Quemada` or `RobertsonStiff`). Each rheometer flow curve of `DrillingFluidDescription.FlowCurve` gets a least-squares fit, at its own pressure and temperature. The friction is computed with the neighbouring fits at the same velocity and interpolated linearly in temperature, then in pressure. Outside the measured range the end values are held. The friction uses Rabinowitsch–Mooney laminar flow (narrow slot for annuli) and the method of Reed and Pilehvari (1993) for the transitional and turbulent friction: the Reynolds number 8ρv²/τ_w on an effective diameter, Dodge–Metzner turbulent friction with roughness, and a smooth blend of the laminar, transitional and turbulent factors. For developers, `WallFrictionMethod.Default` (`Simulator/Hydraulics/SubModels/WallFriction/WallFrictionMethod.cs`) switches the non-Newtonian friction to the faster method used up to Rheology 1.2.0 (Metzner–Reed Reynolds number, hydraulic diameter, Guillot limits), or to the reduced method of the SimplifiedTransientModel package (`ApparentPowerLaw`, Rheology 1.5.0); see ModelDescription.md. A simulation that selects one of these models without flow curves is rejected. So is one with too few shear rates in a flow curve: `Quemada` needs four, and `HerschelBulkley` and `RobertsonStiff` three.
- `Config.HydraulicMudAtRest` chooses what a yield-stress fluid does at rest. By default it creeps, so a pressure trapped after a pump stop bleeds off. A mud that sticks stands still while the pressure gradient is within its yield gradient 4τ_y/D_h, in the conduits and in the short lumped passages. It is one setting because gelling needs sticking:

  | Value | Sticks | Gels | Needs |
  |---|---|---|---|
  | `Creeps` (default) | no | no | |
  | `Sticks` | yes | no | |
  | `SticksAndGels` | yes | yes | A rheology with a yield stress (`Bingham`, `HerschelBulkley` or `RobertsonStiff`), and gel strengths after at least two times at rest in `DrillingFluidDescription.GellingProperties.GelPropertiesTable`. Otherwise the simulation is rejected |

  With `SticksAndGels`, the build-up comes from the gel table and the break-down in flow from `HydraulicGelFastFraction` (0.75), `HydraulicGelFastBreakTime` (10 s) and `HydraulicGelSlowBreakTime` (100 s). These defaults are rounded from a laboratory fluid (Laponite), not a drilling mud: measure them for the mud when the restart pressure matters. With gel readings at several temperatures, the gel follows the temperature along the well; `HydraulicGelIgnoreTemperature = true` turns this off and fits one curve to all the readings. The short lumped passages do not gel, and with several fluids only the drilling fluid does.
- Column separation at the vapour pressure (discrete vapour cavity model), for example when the mud free-falls after the pumps stop.

The results are `Scalars.TopOfStringPressure` (the SPP until surface lines are modelled), `BottomholePressure` (annulus at the bit), `ECDAtBit`, `FlowRateIn`, `FlowRateOut`, `BitPressureDrop` and `PitVolumeChange`. The profiles are `StringPressure`, `AnnulusPressure`, `AnnulusECD`, velocities and densities at the depths of `Profiles.Depth`. Pressures are absolute; the web app shows them as gauge pressures in its Hydraulics tab.

The code is in `Simulator/Hydraulics`:

- `Network`: method of characteristics on conduit branches, nodes, lumped links and their Newton cluster solver, the steady-state march, and the `CirculationSystem` that builds the well's network.
- `Geometry`: string and annulus geometry.
- `SubModels`: the closure laws behind interfaces (PVT, sound speed, rheology, wall friction, temperature).
- `HydraulicModel.cs`: the facade used by `Solver`.

The tests are in `SimulatorTest/Hydraulics`. The package version is set in `Simulator/Simulator.csproj`.

# Solution architecture

The solution is composed of:
- **ModelSharedIn**
  - contains C# auto-generated classes of Model dependencies
  - these dependencies are stored as json files (following the OpenApi standard) and C# classes are generated on execution of the program
  - *dependencies* = some external microservices (OpenApi schemas in json format)
- **Model**
  - defines the main classes and methods to run the microservice
  - *dependencies* = BaseModels
- **Service**
  - defines the proper microservice API
  - *dependencies* = Model
- **ModelSharedOut**
  - contains C# auto-generated classes for microservice clients dependencies
  - these dependencies are stored as json files (following the OpenAPI standard) and C# classes are generated on execution of the program
  - these dependencies include the OpenApi schema of the microservice itself as well as other dependencies that may be useful to run the microservice
  - *dependencies* = Simulator4nDOF.json + some external microservices (OpenApi schemas in json format)
- **ModelTest**
  - performs unit tests on the Model (in particular for base computations)
  - *dependencies* = Model
- **ServiceTest**
  - microservice client that performs unit tests on the microservice (by default, an instance of the microservice must be running on http port 8080 to run tests)
  - *dependencies* = ModelShared
- **WebApp**
  - microservice web app client that manages data associated with Simulator4nDOF and allow to interact with the microservice
  - *dependencies* = ModelShared
- **FieldRunner**
  - console application that runs the simulator on every wellbore of a field (by default Ullandhaug), with the data of the OSDC microservices, read only; see *FieldRunner/README.md*
  - compiles the service's `ContextualDataResolver` and `SimulationConfigurationFactory`, so a well is configured as the service configures it
  - *dependencies* = Model, Simulator
- **home** (auto-generated)
  - data are persisted in the microservice container using the Sqlite database located at *home/Simulator4nDOF.db*

# Security/Confidentiality

Data are persisted as clear text in a unique Sqlite database hosted in the docker container.
Neither authentication nor authorization have been implemented.
Would you like or need to protect your data, docker containers of the microservice and webapp are available on dockerhub, under the digiwells organization, at:

https://hub.docker.com/?namespace=digiwells

More info on how to run the container and map its database to a folder on your computer, at:

https://github.com/NORCE-DrillingAndWells/DrillingAndWells/wiki

# Deployment

Microservice is available at:

https://dev.digiwells.no/Simulator4nDOF/api/Simulation

https://app.digiwells.no/Simulator4nDOF/api/Simulation

Web app is available at:

https://dev.digiwells.no/Simulator4nDOF/webapp/Simulation

https://app.digiwells.no/Simulator4nDOF/webapp/Simulation

The OpenApi schema of the microservice is available and testable at:

https://dev.digiwells.no/Simulator4nDOF/swagger (development server) 

https://app.digiwells.no/Simulator4nDOF/swagger (production server)

The microservice and webapp are deployed as Docker containers using Kubernetes and Helm. More info at:

https://github.com/NORCE-DrillingAndWells/DrillingAndWells/wiki

# Funding

The current work has been funded by the [Research Council of Norway](https://www.forskningsradet.no/) and [Industry partners](https://www.digiwells.no/about/board/) in the framework of the cent for research-based innovation [SFI Digiwells (2020-2028)](https://www.digiwells.no/) focused on Digitalization, Drilling Engineering and GeoSteering. 

# Contributors

**Sonja Moi**, *NORCE Energy Modelling and Automation*

**Eric Cayeux**, *NORCE Energy Modelling and Automation*

## Persisted calculation-case lifecycle

`Simulation` is a persisted queued calculation case. SemanticCatalogue 0.16.0 metadata distinguishes its specification, progress, state and server-derived results. Light endpoints are status retrieval operations, while the paged-results endpoint is result-chunk retrieval; POST and PUT are queued submission and replacement operations, and DELETE is calculation-case deletion.
