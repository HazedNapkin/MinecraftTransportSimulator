# Vehicle summoning

This file covers the vehicle summoning system on this branch: what it is, how it fits together, and the rules for changing it. The open work is listed in [SUMMONING_PLAN.md](SUMMONING_PLAN.md).

## What it does

A player registers vehicles on a phone item (sneak-click the vehicle), then calls one from the phone's screen. The vehicle comes to them under its own power:

- **Ground vehicles** are placed out of sight about `summonDistance` blocks away (default 30), then drive in with the real throttle, brake, steering and gears, and pull up beside the player with the side their `summonArrivalAngle` says facing them. A vehicle that is already loaded and nearby drives over from where it is and is never teleported.
- **Arrival modes.** A pack can let a ground vehicle arrive in a skid as well (`summonArrivalModes`), and the player picks the mode on the phone. **Normal** is the drive above. **Skid** drives in faster with the real controls, then the ground autopilot skids it to the stop over the last few blocks. **Scripted** has the ground autopilot move it along the whole route, drifting in corners, and skid to the stop. A vehicle that tows something, floats or flies always arrives normally.
- **Aircraft with `summonFlyIn`** are placed above the buildings, fly over the player and land straight down in the nearest clear spot. Other aircraft are placed on the ground near the player.
- **Fallbacks** when the nice way is not possible: no route means teleport to where it would have pulled up; no room by the player means the nearest spot further out; stuck means one replan, then teleport; nowhere to land means hover overhead until a player gets in.

## Goals, in priority order

1. **Reliable.** A call always ends in a safe, known state: parked with the parking brake on, hovering held, or handed to a rider. It never loses, duplicates or strands a vehicle, never leaves controls applied with no job watching, and never hurts the player.
2. **Works as expected.** The vehicle ends up where the player is, facing the way the pack asked, and every outcome tells the player what happened in chat.
3. **Cinematic.** It should look driven by a person: appears out of sight, rolls in already moving, smooth steering, slows before turns, brakes gently to an exact stop. Teleporting in view is the last resort.
4. **Cheap.** All of this runs on the server thread. Planning is time-sliced and must stay within its budget; world lookups, allocations and packets are all counted and should only go down.

When goals conflict, the earlier one wins. A cheaper search that sometimes fails to stop, or a prettier route that clips a wall, is a regression.

## Where the code is

The code is in two packages under `mccore/src/main/java/minecrafttransportsimulator/systems/`, with tests in the same packages under `mccore/src/test/java/`:

- **`navigation/`** is general vehicle route planning, driving and flying: the terrain, the vehicle's shape and steering, the route search, the autopilot that drives a route, the one that flies an aircraft to a point, what a vehicle tows, finding the water's edge, and giving way to things in the road. It knows nothing about phones, players or summoning, so anything else that needs a vehicle to drive itself somewhere (AI traffic, a tow truck, a parking command) can use it. It must never import from `summoning`.
- **`summoning/`** is the phone feature: what a call is, where the vehicle should pull up and set off from, and the job that runs one call using `navigation`.

| Stage | Package | Class | Role |
|---|---|---|---|
| Entry | summoning | `VehiclePhone`, `VehicleSummonManager` | Phone entries, permission checks, and the phones' location tracker (`VehiclePhone.LOCATIONS`). The manager owns one job per vehicle, checks the `summonEnabled` switch and `summonCooldown`, ticks the jobs each server tick and shares out the search time (`summonSearchTime`, 10 ms a tick by default) evenly across every call in every world, never less than 0.5 ms a call. |
| Job | summoning | `VehicleSummonJob`, `FlightSummonController` | The state machine for one call: locate, plan, teleport, hitch a trailer again, drive (following the caller, giving way, rechecking the route ahead), skid or drive scripted, plan a flight, fly, land, fall back. `FlightSummonController` runs the flight and landing phases for it. It reaches the vehicle, world and player only through the interfaces below. |
| Arrival | summoning | `ArrivalMode`, `TerminalSkid` | Which arrival modes a vehicle allows and the phone cycles through, and the skid to the stop: which way the tail swings out, how far that swings it, how far out it starts, and how far back a skid's straight line to the goal fits. |
| Seams | navigation | `IDrivenVehicle`, `WrapperDrivenVehicle` | What anything that drives a ground vehicle needs of it (position, speed, controls, gears, its kind and the medium it moves on), and the real MTS vehicle behind that. |
| Seams | summoning | `ISummonVehicle`, `ISummonWorld`, `ISummonPlayer`, `WrapperSummon*` | What the job needs besides: readiness, pack fields, teleporting (with a trailer too), what it tows, flight, chunk loading, players and obstacles nearby, other dimensions, the call range, messages. The `WrapperSummon*` classes are the only ones that touch the real vehicle, world and player. |
| Finding it | navigation | `VehicleLocationTracker` | Last saved position of every vehicle per world, keyed by whatever ID its owner chooses, so an unloaded one can be found and its chunk loaded. Phones keep theirs in `VehiclePhone.LOCATIONS`, keyed by phone ID. |
| World | navigation | `ITerrainQuery`, `TerrainMap`, `Medium` | The only way planning asks about blocks. `TerrainMap` caches answers for one plan, for a vehicle that moves on land, water or both. |
| Vehicle | navigation | `VehicleShape`, `VehicleKinematics`, `PoseChecker`, `Trailer` | The space the vehicle takes up (alone, or with its trailer lined up behind), how it steers (copied from MTS's own steering maths) and climbs, whether it fits at a pose, and how a trailer follows it as MTS tows it. |
| Planning | summoning | `RoutePlanner` | Runs the stages below a time slice at a time, and with a trailer, checks the route by following it. |
| 1 | summoning | `ArrivalPlanner`, `ArrivalSearch` | Where it pulls up: exact `RouteGoal`s beside the player, each with a straight run-in. `ArrivalSearch` does that round the player, or for a boat round the nearest shores. |
| 1a | navigation | `ShoreFinder` | For a boat: walks out from the player to the nearest banks beside open water. |
| 2 | navigation | `FlowField` | Flood out from the goals: drive distance from every nearby cell. Guides the search. |
| 3 | summoning | `SpawnSelector` | Hidden places about the summon distance out to set off from, and what each costs as a start. |
| 4 | navigation | `HybridSearch`, `AnalyticPaths` | Hybrid A* forward from the starts to the goals, joining the run-in exactly with Dubins or Reeds-Shepp curves. Reversing and turning on the spot only when they save a lot. |
| 5 | navigation | `PathSmoother`, `Route`, `RouteGoal` | Eases the steering between arcs, re-checking fit. The route is poses half a block apart, each with its curvature. |
| Driving | navigation | `SpeedProfile`, `PathTracker`, `DriveControls`, `DriveMemory`, `GiveWay` | Speeds along the route, steering and target speed each tick, and what that means for pedals and gears. `DriveControls` learns the vehicle's brakes and coasting as it goes, and `DriveMemory` remembers that per kind of vehicle for the next drive. `GiveWay` stops for anything in the road ahead and waits. |
| Autopilot | navigation | `GroundAutopilot` | Moves a ground vehicle kinematically, on both sides, for the skid and scripted modes: a skid to a target pose synced in variables, or a whole route sent by `PacketVehicleGroundAutopilot`. It keeps per-vehicle state in maps on each side, dropped when the vehicle is removed. A skid can't pause: whatever drives it must cut it short instead. |
| Flying | navigation | `FlightAutopilot`, `FlightCorridor` | Moves an aircraft to a target, on both sides, from synced variables; and works out, a slice at a time, how high to fly to clear everything on the way. |
| Debug | navigation, summoning | `VehicleDebugMarkers`, `SummonPlanReport`, `SummonDriveReport` | Markers drawn on a vehicle (general, in `navigation`), and chat reports, when the `summonDebug` config is on. |

Small helpers that are not about vehicles at all go in `baseclasses`, next to what they work on: `RotationMatrix.clampAngle` wraps a heading difference to -180..180 for every class here. `LongIntMap`, `LongPairIntMap` and `LongObjectMap` are primitive open-addressing maps that planning caches use so nothing is boxed.

Wiring outside the packages:

- `EntityManager` calls `VehicleSummonManager.tickWorld` and `onWorldUnload`.
- `AEntityVehicleD_Moving` calls `VehicleSummonManager.onVehicleTick`, `VehicleSummonManager.onVehicleRemoved` from `remove`, and `VehiclePhone.onVehicleSave` from `save`. The manager runs `FlightAutopilot.apply` and `GroundAutopilot.apply` from `onVehicleTick`, on both sides.
- `PartGroundDevice` asks `GroundAutopilot.isSkidding` to stop the wheels turning and show `ground_skidding` while the autopilot skids a vehicle.
- `ItemItem.packVehicle` calls `VehiclePhone.onVehiclePacked`.
- `EntityVehicleF_Physics` calls `VehicleDebugMarkers.render`, and `PacketVehicleDebugMarkerChange` sends the markers.
- `AEntityG_Towable.isLinkingSavedConnections` says when a loaded vehicle has rejoined its trailer.
- `VehicleGroundDeviceCollection.getMaxStepHeight` (from `VehicleGroundDeviceBox`) says how high it climbs.
- `PacketVehiclePhoneAction` (with `CYCLE_MODE` for the arrival mode) and `GUIVehiclePhone` are the phone screen. `PacketVehicleGroundAutopilot` sends a scripted route to clients.
- `JSONVehicle` holds the pack fields (`summonFlyIn`, `summonDistance`, `summonArrivalAngle`, `summonSpeed`, `summonArrivalGap`), the arrival modes (`summonArrivalMode`, `summonArrivalModes`), driving tuning (`summonBraking`, `summonTurnSpeed`, `summonSideAcceleration`, `summonApproachSideBias`), the skid (`summonSkidSpeed`, `summonSkidAngle`, `summonSkidBraking`, `summonSkidDistance`, `summonSkidRoll`, `summonSkidPitch`) and what it does on arriving (`summonArrivalHorn`, `summonArrivalFlash`, `summonArrivalBrakeHold`). `EntityVehicleF_Physics` copies each into a `summon*Var`.
- `JSONConfigSettings` holds `summonDebug`, `summonEnabled`, `summonSearchTime`, `summonCooldown` and `summonMaxDistance`.
- Chat messages are `INTERACT_PHONE_*` in `LanguageSystem`. Those added since the first version are `BLOCKED`, `NOROOMABOVE`, `FLIGHTSTOPPED`, `OTHERCALLER`, `DISABLED`, `COOLDOWN`, `TOOFAR`, `OTHERDIMENSION`, `NOWATER`, `TOWED`, `TRAILERSLEFT`, `TRAILERLEFT` and `TRAILERUNHITCHED`. The phone's mode button reads `GUI_PHONE_MODE_NORMAL`, `GUI_PHONE_MODE_SKID` and `GUI_PHONE_MODE_SCRIPTED`.
- Each of the six `mcinterface*` projects has its own `WrapperWorld` implementing `keepChunkLoaded`, `chunkLoaded` and `getBlockSurfaceFlags`. The last uses `AWrapperWorld.getPartialTopFlags` for slabs and paths (`BLOCK_LOW_TOP`). So a change to `AWrapperWorld` must be made in all six.

## Conventions the code relies on

- Yaw is in degrees and rises turning left; a vehicle heads along `(sin yaw, cos yaw)` in x, z. Curvature is radians per block, positive turning left. Rudder input has the opposite sign.
- Speeds are in m/s inside navigation and summoning. MTS's `velocity` is blocks per tick before `speedFactor`; convert at the edges only.
- A surface at height `y` is the top of the solid block at `y - 1`, or a bottom slab in block `y` over a drop of at least 3 blocks or over liquid (`TerrainMap.isGround`). For a vehicle that floats, a water surface is the top of a liquid block at `y - 1` with no liquid at `y`. A column can have several surfaces, so always look one up near a known height.
- The vehicle yaws about its origin, so the origin is the point that follows the route. A trailer pivots about its own origin, as MTS tows it.
- Unloaded columns are blocked. Liquid columns are blocked for a vehicle on land; a boat drives only on water surfaces, and an amphibious vehicle on both (`Medium`).

## Testing

Run the navigation, summoning and primitive map tests from the repo root (about a minute):

```bash
./gradlew :mccore:test --tests 'minecrafttransportsimulator.systems.summoning.*' --tests 'minecrafttransportsimulator.systems.navigation.*' --tests 'minecrafttransportsimulator.baseclasses.*' -i
```

Use the package names, not `'*summoning*'`: on Windows the Java launcher expands wildcards itself, so that pattern matches `SUMMONING_PLAN.md` in the repo root and Gradle finds no tests.

Tests of `navigation` classes live in the `navigation` test package and must not use anything from `summoning`. The shared fakes (`FakeTerrain`, `CountingTerrain`, `DriveSimulator`, `TestShapes`) are there too, so summoning tests can use them. `FakeTerrain` can make water (`fillWater`) and blocks of any height in sixteenths (`fillPartial`). `navigation` also has `GiveWayTest`, `ShoreFinderTest`, `TrailerTest` and `FlightCorridorTest`, and `baseclasses` has `PrimitiveMapTest`.

- **`SummonInvariantsTest`** is what summoning may never do: a route the vehicle cannot drive, one that touches the player, or a plan that differs with how its time was sliced. Never weaken it to make a change pass.
- **`SummonScorecardTest`** scores every vehicle at every place plus 30 made-up places against `mccore/src/test/resources/summoning/scorecard-baseline.tsv`, and fails if a guarded metric gets worse. Each run writes `mccore/build/summon-scorecard.tsv`. Lines starting `SCORE` in the output show totals, improvements and regressions. The car is also scored at every place arriving in the skid and scripted modes (rows `<place>/car@skid` and `<place>/car@scripted`): planning at the faster speed, the skid mode's drive with the controls as far as the skid, and the skid's straight line, followed as the autopilot moves it (`skidSwing`, `skidEntrySpeed`, `skidClipped`). The scripted drive itself follows the route exactly, so only its planning and skid are scored.
- **`SummonSweepTest`** prints one `SWEEP` line per summon with timings and search counts, for tuning.
- **`TraceDriveMain`** prints one drive tick by tick, for working out why it went as it did: `<stop> placed|standing|again`, or `<place> <vehicle>` (e.g. `forest cartrailer`). A towed trailer is followed and its clipping shown.
- `SummonScenarios` holds the shared vehicles and places. Add one there and every test picks it up.

Rules for the baseline:

- Copy the new scorecard over the baseline only when the change is meant to move those numbers, and say in the commit message what moved and by how much.
- A regression in one metric is acceptable only when it is the stated price of a larger gain, and the trade is written down. Never update the baseline just to make the test pass.
- When you fix a bug, add the place or stop that shows it to `SummonScenarios` or the scorecard first, so the fix is visible in the numbers.

- **`VehicleSummonJobTest`** runs the job in `FakeSummonWorld`, with `FakeSummonVehicle` (driven like `SimVehicle`, flown as `FlightAutopilot` would, moved as `GroundAutopilot` would, and towing a `FakeTrailer` that hitches again as MTS does) and `FakeSummonPlayer`. It covers every way a call goes, for ground vehicles, boats, aircraft, vehicles with trailers and the skid and scripted arrival modes. It also covers cancel, logout, `fail` and riders in every phase and waiting state. Add a test there for any new phase or exit. `ArrivalModesTest` covers choosing and cycling the arrival modes.
- **`VehicleSummonManagerTest`** covers sharing search time, the cooldown and telling a caller whose call was taken over.

What the tests do not cover: the `WrapperSummon*` and `WrapperDrivenVehicle` adapters, real teleporting and re-hitching, flight and landing, floating, `GroundAutopilot` itself (it needs a real vehicle, so the fake only copies what it does) and its syncing to clients, and anything that depends on real MTS physics. `SimVehicle` is a stand-in whose numbers are not taken from MTS. Changes in those areas need an in-game check, which you cannot do yourself: say plainly what was not verified and give the user the steps to check it.

## Guidelines for changes

### Reliability

- Every way out of `VehicleSummonJob.tick` must leave the vehicle parked, held in the air, or with a rider. When adding a phase or an early return, trace cancel, player logout, vehicle unload and world unload through it.
- Anything set on the vehicle for the duration of a call (controls, simple throttle, flight variables, forced chunk) needs a matching restore on every exit, and a guard for when the job disappears without running it.
- Teleporting is remove now, spawn next tick. Nothing may be done between that could lose the saved data.
- Planning must give the same route however its time is sliced. No decisions based on wall-clock time, only on work done.

### Expected behaviour

- Every outcome sends the player a message. A new outcome needs a new `INTERACT_PHONE_*` entry, not a reused one that is nearly right.
- A vehicle that was already nearby is never teleported (`driveOnly`).
- Respect the pack's fields. Derive behaviour from the vehicle (shape, kinematics, engines, gears) and not from its name or type.

### Cinematic

- Prefer what a driver would do: slow early, steer smoothly, stop once. Avoid stop-start, pedal flicking and steering jumps; `pedalSwitches`, `steeringTravel` and `stray` on the scorecard measure these.
- Keep the vehicle out of sight when it appears where the terrain allows (`hidden`).
- A fallback teleport should be the result of a failed attempt, not a shortcut.

### Cost

- Never do unbounded work in one tick. Anything that searches takes a time budget and can be resumed.
- Ask the world only through `ITerrainQuery`, and cache within a plan. `worldCalls` and `raycasts` are guarded metrics.
- Allocation matters as much as time on a server. Avoid boxing and per-query objects in the planning loops; watch `planMb`.
- Control changes are packets to every client. Send only when a value changes by a meaningful step (`PEDAL_STEP`, `RUDDER_STEP`, the `set` helper); `controlsSent` is guarded.
- Driving and flying ticks must stay trivial: no searching, no world scans every tick.

### Fitting in with core MTS

This code ships inside MTS, so it must look and be laid out like the rest of `mccore`. Before adding anything, look at how core MTS already does the same kind of thing and follow it.

- **Layout.** A feature gets its own package under the area it belongs to, as `systems/summoning` and `rendering/dynamiclight` do. Core classes reach it through one static hook per event (`VehicleSummonManager.tickWorld`, `onVehicleTick` and so on), never by reaching into its internals. Packets go in `packets/instances`, screens in `guis/instances`, pack fields in `jsondefs`, config in `JSONConfigSettings`, chat text in `LanguageSystem`, and world access through `AWrapperWorld` (in all six interfaces).
- **Naming.** Interfaces start with `I` and abstract classes with `A`, as in core. Packets are `Packet<Area><Action>` and screens `GUI<Name>`.
- **Registration lists** (packets in `APacketBase`, language entries, config entries) stay in the order the list already uses, which for packets is alphabetical within each section. Packet indices come from that order, so never insert one mid-list out of order.
- **Code style.** Every class has a Javadoc ending in an `@author` line, as all of core does. Four-space indents, braces on the same line, `//Comment` with no space after the slashes, and `/**...**/` on one-line member docs. Lambdas are fine; streams and `Optional` are not used anywhere in core, so use loops. Java 8 only.
- **Line endings.** Core files are a mix of CRLF and LF. Keep each file's existing endings when editing it, and use LF for new files. A whole-file line-ending change hides the real diff. With `core.autocrlf=true`, stage a file with mixed line endings with `git -c core.autocrlf=false add`.

### Generalise what could be used elsewhere

When something new could serve more than summoning, build it general from the start rather than moving it later:

- Put it in `navigation` (vehicle driving and planning) or `baseclasses` (plain maths and data) rather than `summoning`, and give it a name without "Summon" or "Phone".
- Write it in general terms: a centre point, goals and starts, not the player, the phone or the spawn. Keep the summoning policy, such as hiding from the player, the summon distance and what pulling up beside them costs, in `summoning`, and pass it in as costs, settings or goals.
- Make the class and the members other packages need `public`, and keep the rest private. A general class must not depend on a summoning class; if it needs something from one, the thing it needs is general too and moves with it.
- If a piece is general in principle but tied to summoning in practice (saved variable names, phone IDs), leave it and add it to the generalisation list in [SUMMONING_PLAN.md](SUMMONING_PLAN.md) with what it would take.

### Style

- Keep new logic in small classes that know nothing of the real vehicle or world, as `DriveControls` and `ITerrainQuery` do, so it can be tested with fakes. Keep `VehicleSummonJob` to orchestration.
- Tuning numbers are named constants with a comment saying what they are, their unit, and why that value.
- Comments are plain English in the existing `/**...**/` style and explain why. Commit messages are one plain sentence about what changed for the player, with the scorecard movement in the body.
- One change per commit, with the tests passing. Commit only when the user asks.
- Minecraft 1.12.2 through 1.21.1 are all supported from one `mccore`, which targets Java 8. Do not use newer language features or APIs there.
