# Vehicle summoning: improvement plan

This is a work plan for a model continuing the vehicle summoning system on the `summon2` branch. Read [CLAUDE.md](CLAUDE.md) first: it explains the system, the goals and the rules for changing it. The goals, in priority order, are **reliable, works as expected, cinematic, cheap**.

Every step must also fit in with core MTS and generalise what could be used elsewhere, as **Fitting in with core MTS** and **Generalise what could be used elsewhere** in CLAUDE.md describe. In practice: new route planning and driving logic goes in `systems/navigation` in general terms, summon policy stays in `systems/summoning`, and new code follows core's naming, `@author` Javadocs and file layout. Phase 0 lists what is still to be generalised.

## How to work through this

- Do the phases in order. Within a phase, do the steps in order unless one says otherwise. Each step is one commit.
- Before starting, run the summoning tests and confirm they pass against the committed baseline:

  ```bash
  ./gradlew :mccore:test --tests 'minecrafttransportsimulator.systems.summoning.*' --tests 'minecrafttransportsimulator.systems.navigation.*' -i
  ```

- Each step lists where to look, what to change, how to verify and when it is done. The file and line references were correct at commit `ee0782a7d`; re-find them by name if the code has moved. Since then the general classes have moved to `systems/navigation`, `TerrainQuery` became `ITerrainQuery`, `SummonRoute` became `Route`, `ArrivalPlanner.Goal` became `RouteGoal`, and the start cost moved from `HybridSearch` to `SpawnSelector`.
- Several findings come from reading the code and were never reproduced in game. Steps that rest on one say **Confirm first**. If the finding turns out to be wrong, skip the step and tell the user why.
- You cannot run Minecraft. Where a step needs an in-game check, finish the code and tests, then give the user the exact steps to check it and say plainly that it is unverified until they do.
- Steps marked **Ask the user** need a decision that is theirs. Ask before writing code for that step, and carry on with the next independent step meanwhile.
- Follow the baseline rules in CLAUDE.md. Report the scorecard movement of every step.

## Starting point

At commit `ee0782a7d` the scorecard reads: 37 of 41 named summons find a route (the bus, tank and truck do not fit in the passage, and the bus does not fit in the forest), 60 of 60 made-up ones do, and every route found is driven to a stop. Clipping is 3 ticks in total, worst stray 0.32 blocks, worst stop error 0.21 blocks for normal vehicles. Planning takes 4 to 154 ms and allocates about 65 MB a plan on average. The outlier is a car with weak brakes, which overshoots by about 4.9 blocks.

## Status (updated 2026-12-21)

Nothing below has been checked in game: every step marked done is done in code and tests only. The checks for the user are collected in **In-game check list** at the end.

**Done.**
- Phase 0: fitting in with core, and generalising `FlightAutopilot`, `VehicleLocationTracker`, `VehicleDebugMarkers`, `IDrivenVehicle` and the primitive maps.
- Phase 1: 1.1, 1.2, 1.3 (decided, done as Phase 10), and 1.4 but for the gap below.
- Phase 2: the ground and flight halves.
- Phase 3: 3.1, 3.2 and 3.3.
- Phase 4: steps 1 and 2; step 3 waits on Phase 9.
- Phase 5: 5.1, 5.2 and 5.3.
- Phase 6: 6.1, 6.2 and 6.3.
- Phase 7: 7.1, 7.2 and 7.3.
- Phase 8.
- Phase 10: steps 1 to 4.
- Phase 11: 11.1 to 11.8.
- The final review of everything since `6c752d8af` against CLAUDE.md:
  - Fixed: a call cancelled or failed in the tick a vehicle is moved without what it was towing now tells the player it was left.
  - Tested: cancel, logout, failure and someone getting in while an aircraft plans its flight (from afar and nearby), while hitching, while planning to follow the caller, while waiting for the caller or something else in the road, and while stopping short of a block put in the way.
  - Checked and fine:
    - Every exit from `tick` leaves the vehicle parked, held in the air or with a rider, and every new phase restores what it set.
    - Teleporting spawns before anything else is done.
    - Every time-sliced stage (`FlightCorridor`, `ShoreFinder`, `ArrivalSearch`, the landing search) gives the same answer however it's sliced.
    - Every new outcome has its own `INTERACT_PHONE_*` message.
    - World access in planning is only through `ITerrainQuery`.
    - `navigation` imports nothing from `summoning`.
    - Every new main class has an `@author` Javadoc; there are no streams, no `Optional` and nothing past Java 8.
    - No line endings were changed.
    - Nothing is left over from debugging.
  - The packet order is as `master` has it: see Phase 0.
- After the final review (2026-12-10), each with its tests:
  - A call refused straight away refunds the player's cooldown (`a62e55032`).
  - Search time is shared only between calls that are searching (`ce6855d49`).
  - A replan after waiting for something standing in the road keeps clear of it (`68d396add`).
  - `HybridSearch` keeps its visited states in a `LongObjectMap`, cutting allocation with the same routes (`abca75caf`).
  - A landing aircraft also holds above vehicles and mobs under the spot, and reuses its footprint buffers (`56266a8d7`).
  - Phase 10 gap 4: a nearby fly-in aircraft that's towing unhitches and parks what it tows before taking off, and says so (`766804499`).
  - Phase 10 gap 2: `GiveWay` follows a towed trailer along the route ahead (`9886a5bf5`).
  - The flight and landing phases moved into `FlightSummonController`, behaviour unchanged (`2f82d8415`).
  - **Arrival modes** (`2ba8fedaf`): see below.

**Arrival modes (2026-12-21).** A pack can let a ground vehicle arrive in a skid (`summonArrivalModes`, default `summonArrivalMode`), and the phone's mode button cycles through what it allows. Skid drives in faster with the real controls and hands over to `GroundAutopilot` to skid the last few blocks; scripted has `GroundAutopilot` move it along the whole route (sent by `PacketVehicleGroundAutopilot`) and skid at the end. Towing, floating and flying vehicles always arrive normally. Brought up to the rules in CLAUDE.md:
- Fixed:
  - A skid ignored a player stepping into its path. A skid can't pause, so it's now cut short into a straight stop a block before whatever stepped in, then the vehicle drives on with the controls once the way is clear (`cutSkidShortIfBlocked`).
  - A scripted drive whose autopilot ran to the end of its route while the vehicle was held back was called arrived. Now an autopilot that ends more than a block from the goal counts as stuck (`finishAutopilot`).
  - A scripted drive had no stuck check. It now has the same one the normal drive has: one replan, then a teleport.
  - The skid started wherever the trigger distance fell, so on a route that turns near the end its straight line to the goal cut the corner, through what the route went round. It now starts only where the vehicle fits all along that line, kept clear of the caller (`TerminalSkid.getSkidReach`).
  - The ground autopilot's state on the client was never cleared. `AEntityVehicleD_Moving.remove` now calls `VehicleSummonManager.onVehicleRemoved`, which drops it on both sides.
  - Commit `2ba8fedaf` had turned 11 files from LF to CRLF. Their endings are restored.
- Tested in `VehicleSummonJobTest`: both modes skid to a stop by the player; cancel, logout, failure and someone getting in while skidding and while driving scripted; unloading in either; the caller stepping into a scripted drive and into a skid; a scripted drive held back is stuck, not arrived; how far a skid swings and starts.
- Scored: the car at every place in both modes (`<place>/car@skid`, `<place>/car@scripted`), with `skidSwing`, `skidEntrySpeed`, `skidDistance` and `skidClipped`. New baseline rows only; no existing row moved. All 34 rows find a route and arrive, 28 of 34 have room to swing the tail out, and none of the skids clip, but for `forest` (2 of the skid row's checks, 1 of the scripted row's), where the goal is right against a tree, as for the normal car.

**Open.**
- **1.4:** a vehicle (and its trailer) can be lost if the server stops in the one tick of `TELEPORT_SPAWN`. This needs investigating in game.
- **Phase 9**, and with it Phase 4 step 3: these need the user's drive reports (`summonDebug` on) from a car, a truck or bus, and a tracked vehicle.
- **Phase 10:** trailer gaps 1 (a nearby vehicle with a trailer) and 3 (replans with a trailer), listed under its steps, and `forest/cartrailer`'s 57 clipped ticks, which need a soft margin on goals.
- **Arrival modes:**
  - In skid mode the car slows for the last turn before its run-in, so on most routes it starts skidding only about 5 to 6 blocks out at about 5 m/s (`skidEntrySpeed`). That's a short, slow skid. Planning the last turn gentler, or later, would let it come in faster.
  - Scripted mode doesn't follow a caller who moves (3.1) or recheck the route for blocks put in its way (3.3). It does stop for things in the road and for the caller.
  - A scripted drive whose skid was cut short finishes the last block or so with the real controls.
  - The ground autopilot's client side, and dropping its state when a vehicle unloads on a client, are untested: `GroundAutopilot` needs a real vehicle.
- **Generalising:**
  - `ISummonVehicle` is tied to summoning by its saved variable names (`phone_drive`, `phone_fly_held`).
  - The debug markers are switched by `summonDebug`.
  - `VehiclePhone.holdIfFlownBefore` can go once aircraft saved hovering under the old `phone_fly` names are rare.
  - `GroundAutopilot` (in `navigation`) is run and forgotten through `VehicleSummonManager`'s hooks. Anything else that used it would need core to call it directly, as `PartGroundDevice` does for `isSkidding`.
- **Not compiled here:** `mcinterfaceneoforge1211` (Minecraft 1.21.1). It needs JDK 21, which isn't installed, and it isn't in `settings.gradle.kts`. Its `WrapperWorld` changes match the other five line for line, and those compile.
- **The descent's check for players under the landing spot** asks the world for players every tick while an aircraft comes down. It's a small box and only while landing, and not hurting the player comes first, so it's left as is. Every few ticks would do if it shows up in a profile.

---

## Phase 0: Fit with core MTS

**Done (2026-11-17).** Reviewed the branch against core MTS's layout and style:

- The general route planning and driving classes moved to `systems/navigation` and were made public: `ITerrainQuery`, `TerrainMap`, `VehicleShape`, `VehicleKinematics`, `PoseChecker`, `FlowField`, `HybridSearch`, `AnalyticPaths`, `PathSmoother`, `Route`, `RouteGoal`, `SpeedProfile`, `PathTracker` and `DriveControls`. Their tests and the shared fakes moved with them. Nothing in `navigation` imports `summoning`.
- `HybridSearch` no longer knows about the player or about hiding: it is laid out round a centre point that it keeps clear when turning on the spot, and the summon start cost (`getStartCost`, with its distance, visibility and behind costs) moved to `SpawnSelector`.
- The angle wrap moved from `VehicleSummonFlight` to `RotationMatrix.clampAngle`.
- `TerrainQuery` became `ITerrainQuery` to match core's interface naming; every new class got an `@author` line; the one stream was replaced with a loop.
- Corrected in the final review (2026-12-10): this used to say `PacketVehiclePhoneAction` had been put in alphabetical order. It hasn't: it's registered between `PacketVehicleControlNotification` and `PacketVehicleDeployment`, exactly where it is on `master`, which already ships it. It's left there, so packet indices stay the same as `master`'s; they only have to match between a client and server of the same build, and the tile entity section isn't alphabetical either. The new `PacketVehicleDebugMarkerChange` is the only entry in a "Debug packets" section at the end, so no existing index moves.

None of this changes behaviour; the scorecard is unchanged.

**Still to generalise.** Each is general in principle but tied to summoning in practice. Do each when a step next touches it, or when something else needs it:

- **`VehicleSummonFlight`** is a general "fly this aircraft to a point" autopilot. Its synced variables are named `phone_fly_*` and are saved with vehicles, so renaming them needs the guard in `VehicleSummonManager.onVehicleTick` to read the old names for a while. Move it to `navigation` as a flight autopilot when Phase 7 changes it.

  **Done (2026-12-10), unverified in game.** It's `navigation/FlightAutopilot` now, with its variables named `autopilot_fly*`. An aircraft saved while a call flew it under the old `phone_fly` flag is held in the air by `VehiclePhone.holdIfFlownBefore`, called from the once-a-second guard in `onVehicleTick`; that can go once vehicles saved before this are rare. `phone_fly_held` keeps its name, as holding an aircraft for a rider is the phone's.

  **Done (2026-12-10), unverified in game.** The guard in `onVehicleTick` now also runs on a vehicle's first tick, so such an aircraft is held at once instead of dropping for up to a second, and a vehicle left driving or flying by a call is parked or held at once too. The per-tick cost is one more comparison.
- **`VehicleLocationTracker`** finds any vehicle's last saved position, but is keyed by phone ID. Keying it by `uniqueUUID`, or by any ID the caller chooses, would let other features find unloaded vehicles. Look at this with the open `TELEPORT_SPAWN` question in 1.4, which may change which ID survives a teleport.

  **Done (2026-12-10).** It's `navigation/VehicleLocationTracker` now, one instance per feature, each with its own file and keyed by whatever ID its caller chooses. Phones keep theirs in `VehiclePhone.LOCATIONS`, keyed by phone ID and saved to `mtsvehiclelocations.txt` in the same `uuid x y z` lines, so existing saves are read as before. Core's save and pick-up hooks go through `VehiclePhone.onVehicleSave` and `onVehiclePacked`, which record and forget by phone ID. Another feature makes its own tracker and calls `update`, `forget` and `onWorldUnload` from its own hooks; one keyed by `uniqueUUID` would also need a hook in `AEntityVehicleD_Moving.save`.

  On the teleport question, from reading the code: both IDs survive. `phoneUUID` is saved with the vehicle and read back as it is. `uniqueUUID` is saved too, and `AEntityA_Base` only gives a spawned copy a new one if an entity with the old one is still tracked; `remove()` takes the old vehicle out of the tracked map straight away, so the copy keeps it, and would even if it were spawned on the same tick. So whatever clashes when spawning on the same tick is not MTS's own ID; it's still to be found in game, as 1.4 says.
- **`VehicleSummonDebug` and `PacketVehicleSummonDebug`** draw markers on a vehicle for debugging. Nothing in them is summon-specific except the config switch and the name.

  **Done (2026-12-10).** They're `navigation/VehicleDebugMarkers` and `PacketVehicleDebugMarkerChange` now. The markers always send when asked; the `summonDebug` config stays summoning's policy, checked by `WrapperSummonWorld.isDebugOn` and so by `isDebugEnabled` and `WrapperSummonVehicle.sendDebugMarkers`. The `SPAWN` marker kind is now `START`, with the same ordinal and colour. The config is still named `summonDebug`, as only summoning uses the markers; a feature that adds its own would want its own switch, or a general one replacing it.
- **Phase 2's job interfaces**: done for vehicle control (`navigation/IDrivenVehicle`). The rest of `ISummonVehicle` is tied to summoning by its saved variable names (`phone_drive`, `phone_fly_held`); flying itself is general now (`FlightAutopilot`).
- **Phase 5.1's primitive maps** belong in `baseclasses` if they are written, as nothing about them is specific to planning.

---

## Phase 1: Safety holes in the job

Small, independent fixes in `VehicleSummonJob` and `VehicleSummonManager`. None should move the scorecard.

### 1.1 Park a ground vehicle whose job has gone

**Done (2026-11-17), unverified in game.** The drive sets `phone_drive` and remembers the simple throttle in `phone_drive_simplethrottle`; `stopControls` clears both. The once-a-second guard in `onVehicleTick` parks a vehicle that has the flag with no job, and a new call parks one it finds still flagged.

**Problem.** While driving, the job holds throttle on, brakes and parking brake off, and simple throttle on. If the vehicle unloads mid-drive (the player teleports away) or the server stops without a clean unload, `tick()` ends the job with "lost contact" and nothing resets the controls. `throttle`, `brake`, `p_brake` and `simplethrottle` are all saved with the vehicle, so it would load again later with the throttle applied and nobody driving. Aircraft already have a guard for the equivalent case in `VehicleSummonManager.onVehicleTick`; ground vehicles do not.

**Confirm first.** Check that these variables really are restored from saved data (`new ComputedVariable(this, "throttle", data)` in `AEntityVehicleE_Powered`) and that nothing in MTS already brakes an unoccupied vehicle on load.

**Change.**
- Add a saved, synced variable on the vehicle, for example `phone_drive`, set in `beginDriving()` and cleared in `stopControls()`. Follow how `VehicleSummonFlight.VAR_ACTIVE` and `VehiclePhone.VAR_FLY_HELD` are used.
- The drive also turns simple throttle on and remembers the old value only in the job (`simpleThrottleBefore`). Store the old value on the vehicle too, so the guard can restore it.
- In `onVehicleTick`, in the existing once-a-second server block, if `phone_drive` is set and `jobs` has no job for this vehicle's phone ID, zero the throttle, rudder and brake, set the parking brake, restore simple throttle, take any engine out of reverse, and clear the variable.
- Keep the per-tick cost at one variable read: do not add work outside the once-a-second block.

**Verify.** Unit-test whatever logic you can pull out of the entity. In-game check for the user: summon a car from far away, and while it is driving in, teleport several hundred blocks away, then return. The car should be parked with the parking brake on.

**Done when** no path leaves the drive variable set without a job, and the scorecard is unchanged.

### 1.2 Check for riders again before every teleport

**Done (2026-11-17), unverified in game.** Implemented as one check at the top of every ground tick after `LOCATE`, which covers every teleport and replaces the check in `drive()`. It hands over silently to the caller, and tells the caller `INTERACT_PHONE_INUSE` if someone else got in.

**Problem.** Riders are checked in `locate()` and each tick of `drive()`. Planning takes up to a second or so in between, and `teleport()` removes the vehicle and respawns it from saved data without checking again. The same is true of the teleports from `findSpot()`.

**Change.** Add one helper that says whether any part has a rider, and call it at the top of `teleport()`'s callers or inside `teleport()` itself. If someone is aboard, stop the controls, send `INTERACT_PHONE_INUSE`, release the chunk and end the job. Make sure the aircraft timeout path, which already hands over to a player rider, still does.

**Done when** every call to `teleport()` is preceded by the check.

### 1.3 Decide what happens to trailers

**Problem.** `teleport()` calls `vehicle.disconnectAllConnections()`, so a vehicle summoned from afar silently leaves its trailer behind. A vehicle that is itself being towed can also be summoned.

**Decided (2026-11-17):** the user wants the trailer brought along. That is too large for phase 1, so it has its own phase: see **Phase 10**. Until then the behaviour is unchanged.

A nearby vehicle that drives over without teleporting already keeps its trailer; `canReverse()` and `canPivot()` stop it backing up or turning on the spot while towing.

### 1.4 Review every exit from the job

Read `tick()` and each phase method once more with this question: on cancel, player logout, vehicle unload and world unload, is the vehicle parked, held, or handed over, and is the forced chunk released? Fix any gap found and list what you checked in the commit message. Known places to look: the "lost contact" return, `onWorldUnload` during `TELEPORT_SPAWN`, and `cancel()` during `FIND_SPOT` for a flight that timed out.

**Done (2026-11-17), with one gap left open.** Fixed: an exception thrown in a job no longer escapes into the server tick; the manager now catches it, logs it, parks or holds the vehicle through `VehicleSummonJob.fail()`, and tells the player (`INTERACT_PHONE_FAILED`). Checked and fine: "lost contact" (now covered by 1.1's guard), cancel in every phase, a flight that timed out, player logout and dimension change.

**Open: a vehicle can be lost if the world stops during `TELEPORT_SPAWN`.** Teleporting removes the vehicle on one tick and spawns it from saved data on the next. Forge fires the world unload event after the world has been saved, so if the server stops between those two ticks, the vehicle is in neither the save nor the world. Spawning it from `onWorldUnload` happens after the save, so it does not help. The window is one tick. Fixing it means spawning the copy on the same tick, which the two-tick split exists to avoid (most likely a clash with the old entity's ID). Investigate in game before changing it: find out what goes wrong spawning on the same tick, and whether giving the copy a new `uniqueUUID` is safe now that phones find vehicles by `phoneUUID`.

From reading the code (2026-12-10): the copy keeps both its `phoneUUID` and its `uniqueUUID`, and would keep them if spawned on the same tick, since `remove()` untracks the old `uniqueUUID` at once. See the location tracker under Phase 0. What does go wrong on the same tick is still unknown.

---

## Phase 2: Make the job testable

**Ground half done (2026-11-17), unverified in game.** The job reaches the vehicle only through `ISummonVehicle` (which extends the general `navigation/IDrivenVehicle`), and the world and player through `ISummonWorld` and `ISummonPlayer`. The real ones are `WrapperDrivenVehicle`, `WrapperSummonVehicle`, `WrapperSummonWorld` and `WrapperSummonPlayer`; the manager keeps one `WrapperSummonWorld` per world. Behaviour and the scorecard are unchanged. `VehicleSummonJobTest` covers, for ground vehicles: a placed drive to arrival, a nearby vehicle driving over, an unloaded vehicle being loaded, no route (teleport, or stay put when nearby), no room (spot further out), stuck then replan then teleport (or stay put when nearby), cancel, logout and `fail()` in every ground phase, the vehicle unloading mid-drive, the caller or someone else getting in, every refusal in `locate`, and a vehicle left flagged by an earlier call being parked first (1.1). 1.2 is covered by someone getting in while planning.

**Flight half done (2026-12-10), unverified in game.** `FakeSummonVehicle` now flies as `VehicleSummonFlight.apply` does (towards the target at the set speed, easing in, turning to the set heading or the way it's going) and is stopped by blocks while flying, settling onto what it comes down on. `VehicleSummonJobTest` covers: a fly-in from afar to landing, a nearby aircraft climbing, flying over and landing, nowhere to land (held hovering), the flight timing out (from afar: put on the ground; nearby: held where it is, not teleported), a player getting in mid-flight, and cancel, logout and `fail()` in every flight phase and while being placed in the air (held there). Writing them found that an aircraft placed in the air from afar wasn't flown until the tick after, so a call cut off in between parked it in mid-air; it's now held from the moment it's placed.

The fakes are in the summoning test package because they drive a `SimVehicle`; move a plain fake `IDrivenVehicle` to the navigation test package when something there needs one.

**Problem.** `VehicleSummonJob` is about 1,400 lines covering the state machine, teleporting, driving glue and flight, and has no tests, because it works directly on `EntityVehicleF_Physics`, `AWrapperWorld` and `IWrapperPlayer`. Phases 3 and 6 change its behaviour and need tests to be safe.

**Change.**
- Introduce a narrow interface for what the job needs from the vehicle (position, yaw, speed, riders, engines and gears, control setters, save and respawn, validity) and one for the world and player (player position and look, chunk loading, messages), in the way `ITerrainQuery` already separates planning from the world. Follow Phase 0: the vehicle-control interface is general and goes in `navigation`. Provide the real implementations as thin adapters.
- Move the job onto those interfaces without changing behaviour. Do it in small commits: ground first, flight after.
- If the file is still unwieldy, split flight into its own class behind the same job interface.
- Write a fake vehicle and world for tests. `SimVehicle` and `FakeTerrain` are the starting points.
- Add tests for the paths that matter most: a normal placed drive to arrival, a nearby vehicle driving over, no route leading to a teleport, no room leading to the spot search, stuck then replan then teleport, cancel in each phase, player gone in each phase, vehicle gone in each phase, and a rider getting in.

**Verify.** The scorecard and invariants are unchanged. In-game check for the user: one ground summon from afar, one nearby, one fly-in aircraft.

**Done when** the paths above are tested and Phase 1's fixes each have a test.

---

## Phase 3: Do what the player expects while driving

### 3.1 Follow a player who moves

**Problem.** The route ends where the player stood when planning started (`planCenter`). If they walk on, the vehicle parks where they were. Aircraft already follow the player.

**Change.**
- While driving, every half second or so, compare the player's position with `planCenter`. If they have moved more than a threshold (start with the larger of 4 blocks and the arrival gap) and the vehicle still has a worthwhile distance to go, plan again from where the vehicle is to where the player is now.
- Keep driving the current route while the new one is planned, and switch over when it is ready, starting the new speed profile from the current speed. Do not stop to think: that is the cinematic requirement. `startPlanner(true)` and `startRoute()` already support planning from the vehicle's position; the stuck path stops the controls first, which this must not.
- Limit how often it can happen (for example one replan in flight at a time, and a minimum interval), so a player running in circles cannot keep the planner busy.
- If the new plan finds nothing, carry on with the old route.

**Verify.** Tests in the Phase 2 harness: player steps a short way (no replan), player walks 15 blocks (replan, arrives at the new spot), player keeps moving (bounded replans). Add a scorecard scenario so the cost shows.

**Done (2026-12-10), unverified in game.** Every half second of driving forward, the job checks whether the caller is more than 4 blocks (or the arrival gap, if more) across from where the route ends up. If so, and there's a fair way left, it plans from the pose 1.5 seconds ahead along the route (at least 3 blocks, within the same way it's going, and leaving at least 8 blocks after it) to where they are now, forward only, sharing the call's search time, while it drives on. When the plan's done and the vehicle is still short of that pose and not waiting for anyone, the new route is joined on there (the general `Route.joinedTo`), the speeds are planned again from the speed it's doing, and it drives on with the same `DriveControls`, so nothing it learnt is lost; if there's no route, or it's got past, it carries on as it was. At most 6 such plans a call, at least 2 seconds apart. Nothing is set on the vehicle for it, so every exit is as before. Tested in `VehicleSummonJobTest`: a short step (not followed), walking 15 blocks off (followed without slowing below 0.5 m/s, arrives by them), running in circles (plans at least 40 ticks apart, at most 6), and cancelling mid-plan. The scorecard has new `follow/<vehicle>` rows: every vehicle, its player walking 15 blocks aside a quarter of the way in, planned and driven as the job does. Each follow plan costs 14,000 to 17,000 world calls, no search expansions (the run-in joins analytically) and 2.3 to 2.6 MB, and every vehicle arrives within 0.07 blocks of the end of the joined route.

### 3.2 Give way to things in the road

**Problem.** `isPlayerInTheWay()` only looks at the player who called. Other players, mobs and vehicles are driven into.

**Change.**
- Every few ticks, not every tick, ask the world for entities in a box ahead of the vehicle along its direction of travel, sized from `VehicleShape` and the current stopping distance (`DriveControls.getStoppingDistance`). `AWrapperWorld.getEntitiesWithin(BoundingBox)` exists; find how other MTS vehicles are looked up.
- If something is there, brake to a stop and hold, without ending the job. Set off again when it has gone. Count the wait as not stuck for a limited time, then fall through to the existing stuck handling.
- Keep the caller's special case as it is: arriving beside them is the goal.

**Verify.** Harness tests with a fake entity crossing and one that stays. Check `controlsSent` does not rise in the normal case.

**Done (2026-12-10), unverified in game.** Every 5 ticks the drive asks the world (`ISummonWorld.getObstaclesWithin`) for what's in a box round the route ahead, as far as it looks to give way plus how far it goes by the next look, grown by the vehicle's radius: every living thing but the caller (`AWrapperWorld.getEntitiesWithin`, so other players and mobs), and every MTS vehicle but the driven one and anything it's towing (looked through as MTS does, with `getEntitiesOfType(EntityVehicleF_Physics.class)` and their `encompassingBox`). Every tick it checks what it last found against the route with `GiveWay.findBlocked`, which now also takes a box. A second `GiveWay` waits for them as for the caller, stopping short of the nearest, and the caller's handling is as it was. Something that hasn't moved in 10 seconds is treated as being stuck: the existing stuck handling plans again (which can't know about it), then brings it to the player, or for a nearby vehicle parks it and says `INTERACT_PHONE_STUCK`, so no new message. Tested in `VehicleSummonJobTest`: something crossing (waited for, never touched, asked the world at most once every 5 ticks), something staying (from afar and nearby, never touched), and another player in the road. The scorecard doesn't run the job, so `controlsSent` there can't move; in the job nothing is sent differently while the road is clear. In game, the real lookups (`WrapperSummonWorld.getObstaclesWithin`) are untested.

### 3.3 Notice blocks that changed

**Problem.** A block placed on the route after planning is only noticed by the five-second stuck check.

**Change.** Every second or so, re-check the next few blocks of the route ahead with `PoseChecker.canDrive` against a fresh `TerrainMap`, bounded to a fixed number of poses. If one no longer fits, replan as in 3.1. Measure the world calls this adds and keep it small.

**Done (2026-12-10), unverified in game.** Once a second of driving, the job checks every other pose of the route ahead (a block apart, at most 32 of them) with `PoseChecker.canDrive` on a fresh `TerrainMap`, as far as it goes before the next check, plus 3.1's 1.5-second lead and its stopping distance and 4 blocks. If one no longer fits, it plans a way round as 3.1 does, from before there, forward only, while it drives on, and joins it on when it's done. Meanwhile it stops short of the last pose that fits once that's within its stopping distance and 4 blocks; if it comes to a stop there with no way round planned, it's treated as stuck: parked, planned again from where it is (now knowing of the block, and allowed to back up), then brought to the player. On a 60-block drive in on open ground the checks ask the world 189 times each, 1,704 times over the drive, against 14,000 or more for planning any route. Tested in `VehicleSummonJobTest`: the checks on a clear drive (cost, and never a false alarm), a pillar put on the route 30 blocks ahead (driven round without stopping or replanning) and 18 blocks ahead (stopped short of, then replanned and arrived), never overlapping it. The scorecard doesn't run the job, so doesn't move.

---

## Phase 4: Stop in the right place with weak brakes

**Problem.** `SpeedProfile` plans to brake at 2.5 m/s². `DriveControls` learns the real braking, but only once it first brakes, so a vehicle with weaker brakes than planned is already too fast when it finds out. The `stop/weakbrakes` scorecard rows overshoot by about 4.9 blocks at 4.6 m/s.

**Change, in order of preference.** Try each against the scorecard and keep what helps without slowing normal vehicles.
1. Remember what `DriveControls` learnt (braking and coasting) per vehicle definition in a small in-memory cache, and seed the next drive and its `SpeedProfile` braking from it. The first summon of a vehicle type is as now; later ones are right from the start.
2. For the first drive, use the natural slow-downs: the speed profile already brakes before turns, so make sure learning from light braking there feeds the final stop. Check `LEARN_BRAKE` and the weighting.
3. Only if those are not enough, estimate braking from the vehicle before the drive. Look at `getBrakingForce()` in `AEntityVehicleD_Moving` and work out whether an estimate in m/s² is cheap and accurate.

Do not add a visible test dab of the brakes: it looks wrong.

**Verify.** Add a scorecard stop that drives the weak-brakes car a second time with what the first drive learnt. `stopError` and `parkSpeed` for weak brakes should fall well under a block; `seconds` for the other stops should not rise by more than the scorecard's slack.

**Done (2026-12-10), unverified in game.** In the order of preference:
1. Done. The new general `navigation/DriveMemory` keeps what each drive's `DriveControls` learnt of braking and coasting (once it's measured enough: 2 ticks' worth of full brake, half a second of rolling) by a name for the kind of vehicle (`IDrivenVehicle.getKind`, the definition's `packID:systemName`), in memory only, at most 256 kinds. The job plans each route's braking (`SpeedProfile`, `PathTracker` and `DriveControls`) no harder than 80% of what's been learnt, this call or earlier, or the usual 2.5 m/s² if that's less. It's remembered whenever the job parks or lets go of the vehicle and before each new route. Seeding the controls' own estimate from it as well was tried: it made no stop better and made the second stop of the bus, truck and tank up to half a second slower, creeping in, so the controls still learn each drive afresh.
2. Checked, no change. What's learnt braking before turns already feeds the final stop, through `DriveControls.getStoppingSpeed`, and now the next route's plan too. Turns are mostly slowed for by coasting, with braking under `BRAKE_THRESHOLD` rare, so there's little to learn from before the final stop; lowering `LEARN_BRAKE` or the prior would only make the first estimate noisier. On the straight stop there is nothing before it to learn from.
3. Not done: 1 is enough for every call after the first of a kind. The first call of a weak-braked kind after a server start still overshoots as before (`stop/weakbrakes/placed`: 4.98 blocks). Estimating from `getBrakingForce()` needs real braking numbers to check it against: do it with Phase 9 if that first call matters.

The scorecard has new `stop/<name>/again` rows, each stop placed a second time with what the first drive learnt. `stop/weakbrakes/again` stops 0.065 blocks off at 0.77 m/s (the first drive: 4.98 blocks at 4.61 m/s), taking 5.85 s; every other `again` row is identical to its `placed` row, as their brakes are strong enough for the plan. Tested in `VehicleSummonJobTest.weakBrakesStopInTheRightPlaceTheSecondTime`.

---

## Phase 5: Cost

### 5.1 Cut allocation in planning

**Done (2026-12-10).** Profiled the scorecard with JFR allocation sampling. Biggest first: `TerrainMap`'s boxed caches (about 40% of all allocation, much of it capturing lambdas in `computeIfAbsent` and `HashMap` bins turned into trees by colliding `blockKey`s), then `VehicleShape.getFootprint` and `getSupports`, then `PoseChecker`'s and `FlowField`'s boxed caches. Each is fixed and measured in its own commit:
- New general `LongIntMap`, `LongPairIntMap` and `LongObjectMap` in `baseclasses`: open addressing in plain arrays, nothing allocated to get or put. They replace every boxed cache in `TerrainMap`, `PoseChecker` and `FlowField`.
- `VehicleShape.Columns` holds a footprint or the supports in arrays filled again for each pose; `PoseChecker` keeps one of each. The list-returning methods remain for tests and debugging.
- `ITerrainQuery.of` keeps one `Point3D`, offset and `BoundingBox` and sets them again for each world question. The tests use `FakeTerrain`, so this one is unverified until checked in game.
- `FlowField` still keeps its cells in a `HashMap` as well, only so `getCells` lists them in the same order: `SpawnSelector` takes tied picks in that order, so any other order would change routes.

`planMb` total over the scorecard went from 6649 to 527: the named summons average 5.0 MB (was 79.1), the worst 14.1 MB (was 287.8), and the 30 made-up places 156 and 167 MB for the car and truck (were 1477 and 1929). The `SWEEP` total fell from 2133 ms to 1112 ms, each summon from 5 to 175 ms to 4 to 91 ms. Routes found, `expansions`, `worldCalls` and every other scorecard number are identical. `planMb` is now guarded with generous slack (2 MB or half again). What is left is mostly the search's own nodes and poses, the flood's cells and the maps growing, each well under a tenth of what remains.

**Problem.** Plans allocate about 65 MB each on average and far more in cluttered places. On a server that is garbage collector pressure on the main thread.

**Confirm first.** Profile before changing anything: find which allocations dominate, with a profiler or by temporarily counting. The likely sources, from reading the code, are:
- `TerrainMap`: `HashMap<Long, Integer>` and `HashMap<Long, Map<Integer, Boolean>>` caches box every key and value.
- `PoseChecker.drivableColumns`: the same nested boxed shape.
- `VehicleShape.getFootprint` and `getSupports`: a new list per pose checked.
- `HybridSearch`: a `Node`, an `Entry` and several `double[]` per move, and `HashMap<Long, Node>`.
- `ITerrainQuery.of`: a new `Point3D` and `BoundingBox` for every world question.

**Change.** Take the biggest first and measure after each.
- Replace the boxed caches with primitive open-addressing maps written for the purpose (no new dependency; `mccore` targets Java 8), or with small per-chunk-column arrays. Write such maps as general classes in `baseclasses`.
- Reuse mutable `Point3D` and `BoundingBox` instances in the world adapter. Planning is single threaded.
- Reuse footprint storage between calls, or cache footprints by yaw bin where the result is identical.

**Verify.** The invariants must still pass, and routes found, `expansions` and `worldCalls` must be identical, since this changes no decisions. Report `planMb` and the `SWEEP` timings before and after. Once `planMb` is much lower and stable, consider guarding it with generous slack.

### 5.2 Let servers set the budget

**Done (2026-12-10), unverified in game.** The `summonSearchTime` config (milliseconds a server tick, default 10, never under 1) sits beside `summonDebug`, and the manager's comment now gives the sweep's 4 to 154 ms.

**Change.** Move `SEARCH_TIME_PER_TICK` (10 ms a server tick, shared by all calls) into the config next to `summonDebug` in `JSONConfigSettings`, with a sensible minimum. Update the comment in `VehicleSummonManager` that says a route takes about 200 ms to plan: the sweep now shows 4 to 154 ms.

### 5.3 Keep the driving tick trivial

After Phases 3 and 4, re-read `drive()` and confirm nothing new runs every tick that could run every few ticks, and that `controlsSent` on the scorecard has not grown.

**Done (2026-12-10).** Every tick the drive does only arithmetic over the route ahead: tracking, the caller check and checking the things last found in the way against the route (`GiveWay.findBlocked`, a few dozen poses each), and the controls. What asks the world or plans runs every few ticks: the lookup of what's in the way every 5, the check for the caller having moved every 10 (a plan to follow them runs in the call's search time), and the route recheck every 20. Fixed: those three fell on the same tick every second, and now fall on different ticks; a `Point3D` was allocated every tick while waiting for something in the way, and an `ArrivalPlanner.Settings` every caller check, and neither is now. Control changes still go through the same steps and the vehicle's own only-if-changed check; `controlsSent` on every existing scorecard row is unchanged since before Phase 3 (the total rose only by the new `follow` and `again` rows).

---

## Phase 6: Terrain and vehicle coverage

Each of these changes what counts as drivable, so each needs new places in `SummonScenarios` and an in-game check.

### 6.1 Surfaces that are not full blocks

**Problem.** A surface needs the block below to have a sturdy top face (`getBlockSurfaceFlags` uses `isFaceSturdy(UP)`). Bottom slabs over air are therefore not surfaces, and dirt paths and farmland probably are not either, as they are slightly short of a full block. Roads in Minecraft builds are often made of exactly these.

**Confirm first.** Ask the user to try summoning along a path-block road and across a slab bridge with `summonDebug` on.

**Change.** If confirmed, extend what a surface is. The planner works in whole-block heights, so the simplest route is to treat a block whose collision top is within a small distance of a full block as solid-topped, and to treat a bottom slab as a surface half a block up only if the height model can carry it. `getBlockSurfaceFlags` is implemented separately in all six `mcinterface*` `WrapperWorld` classes; change them all. `FakeTerrain` will need to represent partial blocks to test it.

**Done (2026-12-10), unverified in game.** Confirmed from the code rather than in game: every `WrapperWorld.getBlockSurfaceFlags` counts a solid top only if `isFaceSturdy(UP)` (`isSideSolid(UP)` on 1.12.2), which needs the block's top face to fill the whole square at full height, so dirt paths, farmland and bottom slabs all fail, and a path or farmland road was a wall to planning, not a road. Now a block that isn't sturdy on top but collides as one box over its whole square from its bottom is judged by that box's top (`AWrapperWorld.getPartialTopFlags`, the same rule in all six): within 1/8 of a full block (paths, farmland) it's `BLOCK_SOLID_TOP`; up to half a block (bottom slabs) it's the new `BLOCK_LOW_TOP`. Stairs, pressure plates and anything else not one whole box are as before.

The height model carries slabs cleanly as it is, so a low top isn't rounded up to the next whole height. A surface at height y already means a wheel anywhere from y to half a block above it (slabs and carpets on the ground are rolled over, being under `STEP_CLEARANCE`), so a bottom slab in block y with nothing under it is ground at y too: `TerrainMap.isGround`, used by `isSurface`, `PoseChecker.canDrive` and the walk check. A slab bridge laid at road height is level with the road, as one laid on the ground already was. To cost no world lookups where there are no slabs, a low top only counts over liquid or over a drop at least 3 blocks deep (`LOW_TOP_DROP`); a slab deck with less than 3 blocks of air between it and dry ground isn't driven on. Parking stays strict, so a vehicle never sets off from or pulls up on slabs, only drives over them. The player's height is taken allowing for standing a sixteenth down on a path (`TerrainMap.getRestingY`). Aircraft land on a slab deck too, by the same rule (a slab in block y that `isLandGround` counts is ground at y): the job's landing ground search stops at such a slab, `PoseChecker.canLand` takes its supports from `isLandGround`, and `isClearDown` only needs the column clear from just above the slab's top, so the aircraft settles onto it. Never through slabs to the ground under them. `FakeTerrain.fillPartial` makes blocks of any height in sixteenths; the scorecard gained `pathlane` (a dirt path lane between hedges, the player on it) and `slabbridge` (an island joined to land only by a slab bridge over nothing).

### 6.2 Climbing ability from the vehicle

**Problem.** `maxUp = 1` and `maxDown = 2` are fixed in `RoutePlanner.Settings` for every vehicle.

**Change.** Find how MTS decides whether a ground device climbs a step, and derive `maxUp` from the vehicle if it can be done cheaply. A vehicle that cannot climb a full block should plan with `maxUp = 0`. If MTS has no clear rule, leave this and say so.

**Done (2026-12-10), unverified in game.** MTS's rule is in `VehicleGroundDeviceBox.updateCollisionStatuses`: when one of the four ground device boxes runs into something, it tries lifting the box clear by up to the devices' average `climbHeight` (a part field, 1.5 when a pack leaves it unset) plus the box's half-height, and if none of those is clear it's blocked like a wall. So the highest step a box climbs is `climbHeight` plus half its height (`getMaxStepHeight`), and the vehicle's is the least over the boxes that have devices (`VehicleGroundDeviceCollection.getMaxStepHeight`). `VehicleKinematics.of` makes that `maxUp`: 1 if it's at least a block, else 0, never more than 1, as planning can only pitch a vehicle up onto a one-block step. `RoutePlanner` lowers `Settings.maxUp` to it and tells the `PoseChecker`, which then lets no wheel up onto a step nor the body pitch up onto one, so the job needs no change. `maxDown` is left at 2: MTS has no rule for how far a vehicle may drop, it just falls. Steps lower than `STEP_CLEARANCE` (slabs) are still rolled over by every vehicle; one whose wheels can't climb even that is very rare. The scorecard gained `lowcar` (the car with `maxUp` 0, summoned only where a place names it) and `kerbyard` (a one-block kerb round the player with one gap): the car drives over the kerb, `lowcar` goes round through the gap.

### 6.3 Vehicles that float

**Problem.** Liquid columns are always blocked, and nothing in summoning knows about boats. A boat called to the shore would most likely be teleported onto land.

**Decided (2026-12-10):** support boats and amphibious vehicles now. If yes, the smallest useful version is to recognise a vehicle that floats, treat water as its surface and land as blocked, and pull up at the nearest water to the player. This is a sizeable change; plan it separately before starting.

**Design (2026-12-10).** How MTS floats, from the code:
- A vehicle floats on a liquid if it has a ground device with `canFloat` (pontoons, floating wheels), or a block collision box with `collidesWithLiquids` (a hull). `VehicleGroundDeviceBox` collides those with any liquid block as if it were a full block, so a floating vehicle rests on the top of the liquid block, whatever its level, as a car rests on the top of a solid one. Only a floating ground device lets it do "ground operations" (wheel drive, braking) on water.
- On water it's pushed by a propeller (`PartPropeller` thrust is 50 times as strong in liquid), or by floating wheels and treads. It steers with the same `getTurningForce` maths as on land; with no grounded wheels, `getTurningWheelbase` uses the propellers ("If there is a propeller, we know we are a boat that can turn"). On land it needs wheels or treads.
- So, derived from the parts and never the name (`WrapperDrivenVehicle.getMedium`): it **moves on water** if it floats and has a non-rotor propeller or a floating wheel or tread; it **moves on land** if it has a wheel or tread. Both is **amphibious**, water only is a **boat**, anything else drives on land as now. Aircraft keep landing on land: seaplanes are out of scope. A car whose wreck-hull floats but has no propeller is still a car.

The design:
- **General (`navigation`).** A new `Medium` (`LAND`, `WATER`, `AMPHIBIOUS`) given to `TerrainMap`; `LAND` is the default and changes nothing. A water surface at height y is a liquid block at y - 1 with no liquid at y, which is where MTS floats a vehicle. For `WATER` only water surfaces are ground; for `AMPHIBIOUS` both. Parking (`canPark`) is on a solid top or a water surface as the medium allows. Liquid at the height itself is still blocked for all, so nothing plans to be under water. A boat climbs nothing (`maxUp` 0): out of the water it's aground. `IDrivenVehicle.getMedium` says which a vehicle is, and `VehicleKinematics.of` takes a boat's wheelbase as MTS would on water if it's measured out of it. A new `ShoreFinder` walks out from a point, the way a person can walk, to the nearest few block columns of ground beside open water.
- **Pull-up spot (`summoning`).** A boat pulls up at the water's edge nearest the player: `RoutePlanner` first runs `ShoreFinder` (walking distance up to 24 blocks, up to 4 shores at least 6 blocks apart, the water's surface up to 2 blocks below the bank), then `ArrivalPlanner` round each shore in turn as if the player stood there, facing the water, until one has room, so the boat comes up side on to the bank with the side its arrival angle says to the player. The player may step from the bank over water to it, so the walk check lets the last stretch be water for a vehicle that floats. An amphibious vehicle pulls up beside the player as a car does, on land or on water, whichever fits best.
- **Setting off.** As now, from the flood out of the goals, but over water: about `summonDistance` out, out of sight where an island, a bend or the bank hides it, and otherwise in sight as now. Hiding and the summon distance still go by the real player, the flood and the goals by the shore.
- **Speed and turning.** Turning is MTS's own maths, as now. Water brakes worse than wheels (drag, and a little per floating box), so the first drive of a boat plans braking at 1.5 m/s² rather than 2.5; `DriveMemory` takes over from the second call, as for any vehicle. Speed is the pack's `summonSpeed` as for any vehicle.
- **Fallbacks and messages.** No route: teleported to the best spot on the water by the shore (`INTERACT_PHONE_NOWAYTELEPORT`). Shores but no room on the water by any: the further-out spot search runs round the nearest shore. No shore within reach for a boat: it isn't moved, is parked where it is, and the player is told there's no water near them (new `INTERACT_PHONE_NOWATER`). Stuck, following the player, rechecking the route and giving way all work as for cars, on the vehicle's medium.
- **Out of scope.** Lava (MTS floats on it too; telling it from water needs a new world flag in all six interfaces), flowing-water currents, waterfalls (water surfaces at different heights are planned like steps, which only amphibious vehicles take), submarines and ballast, seaplanes, and boats on trailers.

Steps, each one commit: (1) `Medium`, water surfaces in `TerrainMap` and `PoseChecker`, and `IDrivenVehicle.getMedium` from MTS's parts; (2) `ShoreFinder` and the shore stage in `RoutePlanner`; (3) the job: medium everywhere it plans, no-water message, boat braking; (4) the places (lake shore, river, harbour with a jetty, island) and the boat and amphibious test vehicles in `SummonScenarios`, job tests, and the baseline's new rows.

**Done (2026-12-10), unverified in game.** As designed, with these differences:
- The shore stage is `summoning/ArrivalSearch`, which both `RoutePlanner` and the job's spot search (no room, stuck) use, so a boat's fallback spot is looked for round a shore too. If the player has gone somewhere with no water near by the time a spot is looked for, the boat is parked where it is with `INTERACT_PHONE_NOWATER`.
- A water surface also needs nothing solid or low-topped in the block on it, as a hull doesn't roll over a slab as wheels do.
- The first drive of a kind of boat plans braking at 1 m/s², not 1.5: with the stand-in boat, 1.5 left it parking at about 2 m/s at the lake shore and river; at 1 it parks at 0.6 to 1.2 m/s, about a second slower.
- `VehicleKinematics.of` takes a boat out of the water's wheelbase as MTS would on it (propellers and ground devices), as `getTurningWheelbase` only counts propellers in the water.

The scorecard has new places `lakeshore` (boat, amphib, car), `river` (the same), `harbour` (a jetty, boat and amphib) and `island` (boat and amphib); every one finds a route and arrives, none clips, and the car never leaves land. Boats plan for 7,500 to 26,000 world calls, as cars do; an amphibious vehicle costs up to 38,000, as there's more it can drive on. Tested in `ShoreFinderTest`, `TerrainMapTest`, `PoseCheckerTest`, `RoutePlannerTest` and `VehicleSummonJobTest` (a boat from afar and nearby, no water near the player from afar and nearby, an amphibious vehicle crossing to an island, cancelling a boat). In game, nothing is checked: the real `getMedium` and wheelbase, where a real boat floats when placed (`groundOffset` from its lowest box or pontoon), and how its real braking and turning compare with the stand-ins.

---

## Phase 7: Flight

Flight has no tests until Phase 2 covers it. Do this phase after Phase 2.

### 7.1 Clear the whole flight path

**Problem.** `getCruiseHeight()` samples columns every 4 blocks within about 12 blocks of the player and of the spawn point only. A thin tower between samples, or anything in the gap between the two areas when `summonDistance` is large, is not seen. The aircraft then pushes against it until the 90-second `FLIGHT_TIMEOUT`.

**Change.** Sample the corridor along the straight line from the spawn point to the player, as wide as the aircraft, at a stride no larger than the aircraft's width, and raise `cruiseY` to clear it. Spread the work over ticks if it is more than a few hundred lookups. Do the same when flying on to the landing spot.

**Done (2026-12-10), with 11.7, unverified in game.** The new general `navigation/FlightCorridor` finds the lowest floor with a band clear above it (the cruise clearance plus the aircraft's height) in every block column within a radius of a path of straight legs, sampled a stride apart. A column costs one `isClear` while it's clear above the floor so far; one that isn't raises the floor a block at a time; passes repeat until one raises nothing, and the `TerrainMap` cache makes a repeat ask only about columns checked against an older floor. It's time-sliced in a new `PLAN_FLIGHT` phase within the job's search budget, and gives the same answer however it's sliced. The job scans from where the aircraft is placed (or, nearby, from where it is) to the player, as wide as the aircraft at any heading plus 2 blocks, at a stride of its width but at most 2 blocks, so nothing 2 blocks across is missed. Each landing spot is only taken if the leg over to it at cruise height is clear too (`FlightCorridor.isLegClear`). A 1-block pole can still slip between samples for an aircraft wider than 1 block; 7.2's progress check is the backstop. Tested in `FlightCorridorTest` and in `VehicleSummonJobTest` with towers the old sampling missed, from afar and nearby, and that slicing doesn't change the plan.

### 7.2 Notice a blocked flight sooner

**Change.** Add a progress check like the ground drive's: if the aircraft has not got closer to its target for a few seconds, climb and try again once, then fall back, instead of waiting out the full timeout.

**Done (2026-12-10), unverified in game.** Every 3 seconds of climbing or flying across, the job checks the aircraft has got at least a block closer to where it's headed (not counting within 1.5 blocks of it, where it eases in or waits to finish turning, nor coming down, which has its own stall check). The first time it hasn't, it climbs the cruise clearance (10 blocks) higher from where it is and carries on over the player from there, looking for somewhere to land again. The second time, it gives up as the timeout does: from afar it's put on the ground by the player, nearby it's left where it is. Tested in `VehicleSummonJobTest`: a wall put up across the way in after planning is climbed over, and a jammed aircraft gives up within about 6 seconds, from afar and nearby.

### 7.3 Indoors check

**Problem.** `isIndoors()` treats any non-air block above the player as a roof, so standing under a tree refuses a fly-in.

**Change.** Count only blocks that would stop the aircraft, using a collision check, and consider requiring more than a single block. Keep it conservative: landing on a roof the player is under is worse than refusing.

**Done (2026-12-10), unverified in game.** The check is a collision check (`isClear`) of the column above head height, up to the top of the world, in the player's block column and the eight round it, and the player is indoors if at least two of those nine are covered. So things with no collision (torches, vines, flowers, signs on recent versions) no longer count, and nor does a lone block overhead, like a hanging lamp; anything more, even two blocks or a roof whose edge is over them, still refuses. Leaves do collide, so standing under a tree's canopy still refuses: they'd stop the aircraft, and telling leaves from a roof would need more than collisions. Tested in `VehicleSummonJobTest`: a lone block overhead lets it come, and a roof over them, a roof edge beside them and two blocks overhead don't.

---

## Phase 8: Server controls

**Decided (2026-12-10):** add all three, with defaults that keep today's behaviour (on, no cooldown, no distance limit). Add each as a config entry beside `summonDebug`, checked in `VehicleSummonManager.handleAction`, with a chat message when it refuses:
- a switch to turn summoning off;
- a cooldown per player between calls;
- a maximum distance a vehicle may be summoned from, with 0 meaning unlimited.

**Done (2026-12-10), unverified in game.** Config `summonEnabled` (default true), `summonCooldown` (seconds, default 0) and `summonMaxDistance` (blocks across, default 0). The switch and the cooldown are checked in `handleAction`, with `INTERACT_PHONE_DISABLED` and `INTERACT_PHONE_COOLDOWN`; the cooldown counts server ticks and starts on every call the switch and cooldown let through. The distance is checked in `locate()`, where the vehicle's position is known, before its chunk is loaded when it isn't loaded, with `INTERACT_PHONE_TOOFAR`. Tested in `VehicleSummonJobTest` and `VehicleSummonManagerTest`; the switch has no test, as the manager reads it straight from the config.

---

## Phase 9: Calibrate the simulator

**Problem.** `SimVehicle`'s numbers are stand-ins, so the scorecard measures the controls against invented vehicles.

**Change.** Ask the user to drive a few vehicles from the official pack in the repo (a car, a truck or bus, a tracked vehicle) with `summonDebug` on and send the `SummonDriveReport` output. Set `SimVehicle.Spec` values to match, add them as named vehicles in `SummonScenarios`, and record the new baseline. From then on, a mismatch between the scorecard and what the user sees in game is a simulator bug worth fixing.

---

## Phase 10: Bring trailers along

The user wants a vehicle summoned from afar to bring what it is towing (decided 2026-11-17), and asked for everything to go ahead without asking again (2026-12-10), so the open choices below were made here and are explained. A vehicle that is nearby already drives over with its trailer and is unchanged.

### What the code says

- **How MTS saves a towing chain.** Both ends save it. The towing vehicle saves each of its `towingConnections` (`towingConnection0`, ...) and the trailer saves its `towedByConnection`, each as a `TowingConnection`: the `uniqueUUID` of the hitch entity and of the hookup entity (the vehicle, or the part the hitch or hookup is on) and the group and connection indices. Loading, `AEntityG_Towable.update` tries once a second, from tick 20 to tick 100, to find both entities by `uniqueUUID` (`initConnection`, which wants the other one to have ticked 5 times) and joins them with `connectTrailer(connection, false)`; whichever end loads first, the other's saved copy is cleared, so it's only joined once. Clients do the same from their own copy of the save, and keep trying past tick 100. This is how a car and its trailer come back together when a chunk loads.
- **Moving both together.** A teleported copy keeps its `uniqueUUID`, and so do its parts, as `remove()` stops tracking the old ones at once (see Phase 0). So both can be saved with the connection in, both removed on the same tick, both spawned on the next at their new poses, and MTS joins them again by itself a second later, on the server and on every client, as it does loading a chunk. Joining them on the spawn tick ourselves instead would need `PacketEntityTowingChange` to reach clients after they have both entities, which nothing guarantees; letting MTS do it avoids that. The cost is that the pair stands for a second before setting off, which is out of sight.
- **A bug in how trailers are left today.** `remove()` calls `disconnectAllConnections()`, which only clears the towing vehicle's side. The trailer keeps a `towedByConnection` to the removed vehicle, and `blockMainUpdateCall()` then stops it ever ticking: it's frozen where it is, with its parking brake off, until its chunk unloads, and on loading it tries to join the old vehicle for 5 seconds and logs an error. Leaving a trailer must go through `disconnectTrailer(i)`, which clears both sides, puts a trailer's parking brake on and tells clients.
- **How a trailer follows.** `EntityVehicleF_Physics` turns an unmounted trailer each tick by the angle its hitch point swept as seen from the trailer's origin (offset sideways by the hookup's x), then moves it so its hookup is on the hitch. So the trailer pivots about its origin, wherever its wheels are, and its hookup-to-origin distance is what matters. A `mounted` or `restricted` hitch turns the trailer with the towing vehicle, as one rigid body. A towed vehicle's own brakes don't count (`brakingFactor` 0) and its mass adds to the towing vehicle's.
- **Real towing vehicles.** The official pack in the repo is only textures. BrickRacers has semi tractors (`roadhero`, `crazyhauler`: fifth wheel 0.5 to 1 block behind the origin) and trailers (`crazyhaulertrailer`: hookup 9.5 blocks ahead of its origin), and tow trucks with a `mounted` flatbed. So hookup distances run from about 3 blocks (a car trailer) to about 10 (a semi-trailer).

### Design

**General, in `navigation`:**

- **`Trailer`**: what a vehicle tows, as planning needs it: the trailer's own `VehicleShape`, the hitch point in the towing vehicle's local space, the hookup point in the trailer's, and whether it's held rigid (mounted or restricted, with the yaw it's held at). It says where the trailer is lined up behind a pose, follows the towing vehicle as MTS moves it (a `Follower` stepped with the towing vehicle's pose), gives the turn radius at which a steady turn has the trailer cut in no more than a given amount (for hitch path radius `R` and hookup distance `L`, the cut-in is `R - sqrt(R^2 - L^2)`), and checks a route: it runs the follower along the route in quarter-block steps and returns the first pose where the trailer doesn't fit (`PoseChecker.canDrive` with the trailer's shape, on the surface found near the route's height) or turns further from the towing vehicle than a given hitch angle.
- **`VehicleShape.withTrailer(Trailer)`**: the towing vehicle and its trailer lined up behind it, as one shape, for places where both stand still and straight: where it sets off from, where it pulls up and its run-in, and where it's put by the player.

**Summoning policy, in `summoning`:**

- **Who brings a trailer.** A ground vehicle on land, called from afar, towing exactly one vehicle that tows nothing itself. Anything else that's towing (a chain of two or more, an aircraft, a boat or amphibious vehicle) comes alone and leaves what it was towing where it was, properly unhitched with the trailers' parking brakes on, and says so (`INTERACT_PHONE_TRAILERSLEFT`). For a chain, bringing only the first trailer would split the chain somewhere the player didn't choose, and bringing the whole chain needs planning for every link, so the vehicle comes alone: the player gets their vehicle, and the chain is left together and safe. A nearby vehicle drives over with whatever it tows, as before.
- **A vehicle that is itself towed** is refused with `INTERACT_PHONE_TOWED`, nearby or not: it can't drive itself while hitched, and moving it would tear it off what tows it.
- **Planning.** The route is searched for the towing vehicle's own shape, with turns no tighter than leave the trailer cutting in by `TRAILER_MAX_CUT_IN` (1.5 blocks), then checked afterwards by following the trailer along it (`Trailer` above). Where it sets off and pulls up, the run-in and the spot searches use the shape with the trailer lined up behind, so both are out of sight at the start and both have room by the player; the run-in is at least the length of both, so the trailer is straight when it stops. A route the trailer doesn't follow cleanly is no route. This keeps the search state as it is (no trailer angle in it): with gentle turns the trailer stays near the path the towing vehicle swept, and the check after catches the rest. The cost is that a long trailer only gets gentle routes, so in tight places it is brought by teleport instead.
- **Placing.** The towing vehicle is placed standing, not moving, at the start of the route, the trailer lined up behind it; both are saved with their connection, removed on the same tick and spawned on the next (`ISummonVehicle.removeWithTrailer`), with the trailer's parking brake on. A new phase, `HITCH`, holds the towing vehicle parked until MTS has joined them (normally 20 ticks), then the call carries on as it would have. If they're not joined in 120 ticks (MTS gives up at 100), it carries on alone, and the trailer stays where it was put, parked, and the player is told (`INTERACT_PHONE_TRAILERUNHITCHED`).
- **Driving.** No reversing or turning on the spot while towing (`canReverse()` and `canPivot()` already refuse). The speed profile needs no margin: the trailer slows nothing in the planned turns, which are gentler than the vehicle's own. The towing vehicle brakes worse with a trailer's mass on it, so drives remember braking under the kind of the pair (`kind+trailerKind`), not the vehicle's alone.
- **Failures.** No route with the trailer: teleport both to the best place by the player where both fit lined up (`INTERACT_PHONE_NOWAYTELEPORT`, as without a trailer). No room for both there: look further out for both (as `PARKEDCLOSEST` does); if there's still none, leave the trailer where it was, unhitched and parked, and put the vehicle alone in the nearest place it fits, saying so (`INTERACT_PHONE_TRAILERLEFT`). If there's no room even for the vehicle alone, nothing is moved (`INTERACT_PHONE_NOROOM`). Stuck while driving with the trailer: the re-plan is from where it is, as for a nearby vehicle, and the teleport after it brings both, or the vehicle alone with `TRAILERLEFT` as above.
- **Riders.** Someone in the trailer counts as someone in the vehicle while the trailer is being brought: the call stops with `INTERACT_PHONE_INUSE` rather than move them.
- **Exits.** Cancel, logout and failure in `TELEPORT_SPAWN` spawn both first, as for one vehicle; in `HITCH` they park the towing vehicle, and the trailer is already parked and joins it by itself. A vehicle unloaded in `HITCH` is `LOSTCONTACT`, with both saved with their connection. A world unloading in `TELEPORT_SPAWN` can still lose what's being moved, as for one vehicle (1.4's open gap), now both.

### Steps

1. **Done (2026-12-10).** This design.
2. **Done (2026-12-10).** `navigation/Trailer` and `VehicleShape.withTrailer`, with tests in `navigation`: the follower matches MTS's turn in a steady circle and settles behind on a straight, the turn radius keeps the cut-in in bounds, and the route check finds a trailer cutting a corner.
3. **Done (2026-12-10).** Planning: `RoutePlanner.Settings.trailer`, the shapes above and the check after smoothing. A car with a trailer in `SummonScenarios` (summoned everywhere the car is, and in the made-up places), scored with the trailer followed in `SimDrive` (clipping and nearness to the player count the trailer), and checked in `SummonInvariantsTest` (the trailer fits and keeps off the player at every pose). New baseline rows only. The new `cartrailer` rows: a route at 7 of the 8 places (not over the narrow slab bridge) and 26 of the 30 made-up ones, all arriving; one made-up route thrown out by the trailer check. `forest/cartrailer` clips 57 ticks because its goal is right against a tree, as the car's is, and its slower drive drifts 0.005 of a block over the line on the run-in: a goal with no margin, not a trailer problem.

  **Looked into in the final review (2026-12-10), left open.** Confirmed with `TraceDriveMain forest cartrailer`: it's the car that clips, not the trailer. The goal and the whole straight run-in are at x = 6.19999, and the car only fits beside the trunks at (7, 0) and (7, 6) up to x = 6.200; the heavier car drifts to 6.20 on the run-in. `ArrivalPlanner` checks goals (`canPark`) and run-ins (`measureRunIn`, `canDrive`) with no margin, while the search keeps `RoutePlanner.DEFAULT_MARGIN` as a soft cost. Tried: a hard margin on the goal and run-in (`canDrive(..., margin)`) of 0.1 and of 0.03 blocks. Either takes clipping from 60 ticks to 2 to 4 and helps `passage`, `pathlane` (the truck finds a route) and `cramped`, but `forest/cartrailer` and `town/tank` then find no route at all (so would be teleported), `town/car` clips 1 tick where it didn't, and `yard/truck`, `river/boat` and `pathlane/car` drive worse. That's a tuning trade, not a fix, so it wasn't made. What it would take: a soft margin on goals, as the search has (a goal only just clear costs more, so one with room is taken when there is one), or nudging a goal sideways off what it's only just clear of before measuring its run-in; then re-baseline and say what moved. Until then the scorecard keeps the 57 ticks, and the baseline guards it from getting worse.
4. **Done (2026-12-10), unverified in game.** The job: `isTowed`, `getTowedCount`, `getTrailer`, `getTowedRiderID` and `removeWithTrailer` on `ISummonVehicle`, the leave-trailer fix in `remove`, the `HITCH` phase, the policy above, the messages, and a towed trailer in `FakeSummonVehicle` and `FakeSummonWorld`. Tests in `VehicleSummonJobTest`: a towing vehicle from afar arrives with its trailer joined; no route with the trailer brings both by teleport; no room for both leaves the trailer and says so; cancel, logout and failure in the two-vehicle teleport and in `HITCH`; a towed vehicle is refused; a chain is left and says so. Also done: a vehicle only just loaded waits (`isSettled`) until MTS has joined it to what it was saved towing or towed by (`AEntityG_Towable.isLinkingSavedConnections`, new), so the call sees what it really tows; `remove` lets go properly of a vehicle towing it too. Tested besides: a nearby vehicle drives over with its trailer, the trailer not hitching again in time, someone in the trailer before and during the drive, and unloading in `HITCH`. Found while testing: in a yard 23 blocks across the car and trailer get no goal with a full run-in, so they are put at the nearest spot (`PARKEDCLOSEST`) rather than by the player.

Not covered by tests: the real save, spawn and join in `WrapperSummonVehicle`, where the hitch and hookup really are, and how the trailer really moves. These need the in-game check below.

Fixed in the final review: a call cancelled or failed in the one tick a vehicle's being moved without what it was towing (a chain, or no room for both) now still tells the player it was left (`TRAILERSLEFT` or `TRAILERLEFT`) before `CANCELLED` or `FAILED`.

Left open, each needing a design choice rather than a small fix:
- **A nearby vehicle with a trailer** is planned as before, for its own shape: the trailer isn't checked along the route, so it can cut a corner, and it may not be straight when it stops. To fix: give `ISummonVehicle` the trailer's real pose, start `Trailer.findMisfit`'s follower from it (`Trailer.follow` already takes one) rather than lined up, and plan with `Settings.trailer`. The cost is gentler turns for nearby vehicles too, so some that drive over today would get `NOWAYFROMHERE`; decide whether that's wanted.
- **`GiveWay` looks only at the towing vehicle's shape**, so something standing where the trailer will cut a corner isn't waited for. Checking the shape with the trailer lined up behind each pose ahead (`placeShape`) is wrong on turns (lined up swings outside the turn while the real trailer cuts inside), so it would wait for things the trailer misses and miss things it hits. To fix: step a `Trailer.Follower` along the route ahead from the trailer's real pose and check those poses too, a few dozen a tick.
- **Replans and follow plans for a vehicle bringing a trailer assume it's lined up behind** where they set off. A follow plan sets off from a pose ahead on the current route, where the trailer is close to lined up after the gentle turns these routes have; a stuck replan from where it stands may not be. To fix: as for nearby vehicles, start the follower from the trailer's real (or, for a follow plan, followed-to) pose.
- **A nearby fly-in aircraft that's towing something** climbs with it still hitched, as before trailers were planned for. Calls from afar leave what it tows (`TRAILERSLEFT`). To fix: refuse a nearby aircraft that's towing, with its own message, or unhitch what it tows first, as from afar.
- A trailer whose chunk isn't loaded when its towing vehicle is called from afar isn't found in the 5 seconds MTS looks, so the vehicle comes alone, and the trailer, when its chunk loads, can still find the vehicle by its `uniqueUUID` and hitch to it wherever it is now. MTS does the same to any vehicle moved away from its trailer.

**In-game check.** With BrickRacers (`BrickRacers-1.16.5-8.0`):
1. Hitch `crazyhaulertrailer` to `crazyhauler` (or `roadhero`) on open flat ground, register the tractor on a phone, walk 100 blocks away and call it. Both appear together out of sight, stand a second, then come in with the trailer following, no sharper turns than the trailer takes, and stop with both straight beside you. Get out and back in: the trailer is still hitched. Check on a second client that it sees the trailer hitched too.
2. Call it again from inside a walled yard with no way in: both are put by you, hitched (`NOWAYTELEPORT`).
3. Call it from a small room with room for the tractor but not the trailer: the tractor comes alone, the trailer stays where it was with its parking brake on and moves normally when hitched again by hand (`TRAILERLEFT`).
4. Hitch a second trailer behind the first and call: the tractor comes alone and both trailers stay hitched to each other, parked (`TRAILERSLEFT`).
5. Call the trailer itself, or a car on a tow truck's flatbed: refused (`TOWED`).
6. Sit in the trailer and have someone else call the tractor: refused (`INUSE`).
7. Call it and log out while it's standing waiting to hitch: on logging back in, both are where they were put, hitched, parked.
8. Leave the tractor and trailer, go far enough for their chunks to unload, and call: both come, hitched.

## Phase 11: Findings from the 2026-12-09 review

Found by reading the code; none was reproduced in game. Do 11.1 to 11.3 first: they are about not hurting the player.

### 11.1 Stop for the caller in time

`isPlayerInTheWay()` looks a fixed `STOP_FRONT_DISTANCE` (1.5 blocks) ahead, but at 30 km/h a car needs 5 to 7 blocks to stop, and MTS wheels damage entities (`PartGroundDevice`, `wheelDamage*` config). When it does trigger, the job parks mid-route and says `INTERACT_PHONE_ARRIVED`. Look ahead by `DriveControls.getStoppingDistance(speed)` plus a margin, brake and wait while the player is in the way (not stuck meanwhile, for a limited time), then carry on. If it gives up, say so with a message of its own. Share the waiting logic with 3.2.

**Done (2026-12-10), unverified in game.** The drive looks along the route ahead, as far as `DriveControls.getStoppingDistance(speed)` plus a stop gap of 1 block and a margin of 3, for any pose where the vehicle's boxes would come within the player's half width of them. While they're there it brakes to stop a block short (`DriveControls.stopWithin`) and holds, not counted as stuck and with the drive timeout extended, and carries on once the way has been clear for half a second. After 20 seconds of waiting in all it parks and says `INTERACT_PHONE_BLOCKED`. The waiting and the route check are `navigation/GiveWay`, for 3.2 to reuse with other entities. `SummonInvariantsTest` now also checks no planned route finds the player in its way where they stand. Not on the scorecard, which doesn't run the job: `VehicleSummonJobTest` covers stepping in and out, staying, and stepping in closer than it can stop.

### 11.2 Do not land on the player

During `DESCEND` nothing checks whether a player has walked under the landing spot. Hold the aircraft above the ground while any player is inside its footprint at the landing spot, and carry on when they move.

**Done (2026-12-10), unverified in game.** While coming down (and while held just above the ground to finish turning), the job asks the world each tick for players in a box round the landing spot, from the ground up to the aircraft (`ISummonWorld.getPlayersWithin`), and checks whether any block column they stand in is under the aircraft there, turned either the way it's facing or the way it'll land, with half a player's width to spare. If so it holds two blocks above their head (or where it is, if higher), and carries on down once they've been out from under it for half a second. The flight's timeout still runs, so someone who stays put gets it put on the ground beside them from afar, or held where it is if it was nearby. Tested in `VehicleSummonJobTest`: stepping under and out again, and staying under.

### 11.3 Nearby aircraft under a roof

A nearby (`driveOnly`) fly-in aircraft climbs straight up from where it is without checking above it, pushes into any roof until `FLIGHT_TIMEOUT`, and is then teleported by the `FLIGHT_TIMEOUT` spot search, breaking the rule that a nearby vehicle is never teleported. Check the column above its footprint before climbing; if blocked, refuse with a new message. Make the `FLIGHT_TIMEOUT` path respect `driveOnly`.

**Done (2026-12-10), unverified in game.** Before a nearby aircraft climbs, `hasRoomToClimb()` asks the flight's `TerrainMap` whether each block column of its footprint is clear from just above the ground to where its top will be at cruise height: one `isClear` per column. If not, it stays parked and says `INTERACT_PHONE_NOROOMABOVE`. A nearby aircraft whose flight times out is no longer teleported: it's parked if its wheels are down, else held in the air where it is, and says `INTERACT_PHONE_FLIGHTSTOPPED`; the `FLIGHT_TIMEOUT` spot search also refuses to teleport one. Tested in `VehicleSummonJobTest` with the made-up vehicle, which doesn't really fly: flight itself is still untested. Left open then, done since with 7.1: the cruise height was worked out round the player only, so a nearby aircraft's path over from where it is wasn't checked for taller things on the way.

### 11.4 Tell a caller whose call was taken over

**Done (2026-12-10), unverified in game.** `VehicleSummonManager.endCall` tells the first caller `INTERACT_PHONE_OTHERCALLER` when another player calls, stops or removes the vehicle; the same player calling again stays silent. Tested in `VehicleSummonManagerTest`.

`VehicleSummonManager.handleAction` cancels an existing job silently when another player calls, stops or removes the same vehicle. Tell the first caller, with a new message, when it is someone else.

### 11.5 Calls across dimensions

**Done (2026-12-10), unverified in game.** When the vehicle isn't loaded in the player's world, `locate()` asks `ISummonWorld.isInOtherWorld`, which looks for it loaded in, or last saved in, every other server world the manager has ticked, without loading anything there. If it's there the player gets `INTERACT_PHONE_OTHERDIMENSION` instead of `INTERACT_PHONE_NOTFOUND`, or instead of `INTERACT_PHONE_NOANSWER` when it was last seen here but has since been placed in another dimension. Tested in `VehicleSummonJobTest`; the real lookup in `VehicleSummonManager.isInOtherWorld` is not.

A vehicle in another dimension is reported as not found. Look the vehicle up in the trackers of the other loaded worlds, and if it is in one, tell the player it is in another dimension (new message) instead of `INTERACT_PHONE_NOTFOUND`.

### 11.6 Hold a stuck vehicle while it replans

`onStuck()` calls `stopControls()`, which lets go of the brakes, then plans for several ticks; on a slope it rolls away from the start the plan uses. Hold the brake while replanning.

**Done (2026-12-10), unverified in game.** `onStuck()` now parks the vehicle (controls let go and parking brake on) rather than only letting go, so it's held while the re-plan runs and safe if the job goes meanwhile. The parking brake doesn't upset the re-plan's start: setting off along the new route (`beginDriving`) lets go of it, as it does for every drive. Tested in `VehicleSummonJobTest.stuckVehicleIsHeldWhileItReplans`.

### 11.7 Flight world lookups

`getCruiseHeight`, `getLandingGround` and `isIndoors` ask the world directly, about 25,000 lookups in the tick a flight starts. Go through `ITerrainQuery`/`TerrainMap` and spread the work over ticks within the search budget. Do with 7.1.

**Done (2026-12-10), with 7.1, unverified in game.** All three go through the flight's `TerrainMap`, and `ISummonWorld` no longer has `isAir`, `isLiquid` or `isSolidTop`. The cruise height is 7.1's sliced `FlightCorridor`. The landing ground is the first block down from cruise height with a solid top (one cached lookup a block), liquid first meaning none; anything not solid on top above it, like a fence, is for `findLandingYaw`'s clearance check to turn down. The indoors check is one collision check of the column above the player's head, so it now only counts blocks that would stop the aircraft (see 7.3). A fly-in from afar over a town-like tower asks the world 858 times in all, planning to landing (`VehicleSummonJobTest.flightAsksTheWorldLittle`).

### 11.8 Share search time across worlds

**Done (2026-12-10), unverified in game.** `VehicleSummonManager.tickCalls` shares the time left in the server tick evenly between every call still to tick in it, in this world and the worlds still to come, and gives each call at least `MIN_SEARCH_TIME` (0.5 ms) however much is left. Tested in `VehicleSummonManagerTest`: calls in two worlds both arrive with no search time to share.

`VehicleSummonManager.tickWorld` rotates the budget between calls in one world only, so the first world ticked can use it all and calls in other worlds make no progress. Share it fairly across worlds and give every planning call a small minimum each tick so none starves.

---

## In-game check list

Nothing on this branch has been run in Minecraft. These are the checks, by feature, that the tests can't make. Turn `summonDebug` on for all of them, so each call shows its plan and reports how it drove. Note anything that doesn't happen as described.

**Ground vehicles, the basics.**
1. Call a car from about 100 blocks away on open ground. It should:
   - appear out of sight;
   - drive in already moving;
   - pull up beside you with the side its arrival angle says facing you;
   - park with the parking brake on and say it's arrived.
2. Call one that's about 15 blocks away. It should drive over from where it is, never teleported.
3. Call one from inside a walled yard with no way in. It should be put beside you (`NOWAYTELEPORT`).
4. While a car is driving in, teleport several hundred blocks away, then come back. It should be parked with its parking brake on (1.1).
5. Unload a car's chunk, then call it. It should be loaded and come.

**Things in the road (11.1, 3.2, 3.3, 11.6).**
1. Call a car from about 60 blocks away and step onto its path 10 to 15 blocks ahead. It should:
   - stop about a block short of you without hurting you;
   - carry on when you step aside;
   - if you stay put for 20 seconds, park and say it waited (`BLOCKED`).
2. Have another player, a cow or another vehicle stand in its road. It should wait, and carry on once they've gone. Something that stays 10 seconds should be treated as being stuck.
3. While it drives in, put a block on its route:
   - 30 or more blocks ahead, it should drive round without stopping;
   - nearer, it should stop short, then find another way.
4. Block a car's path on a hill. It should stay on its parking brake while it works out a new way, then drive off.

**Following the caller (3.1).** Call a car from afar, then walk 15 blocks to the side while it drives in. It should turn towards where you are now without stopping, and pull up beside you there.

**Weak brakes (Phase 4).** Call a vehicle with weak brakes twice. The first time it may overshoot; the second time it should stop where it means to.

**Terrain (6.1, 6.2).**
1. Call a car along a dirt path or farmland road. It should drive on the road, not treat it as a wall.
2. Call one across a bridge of bottom slabs over a drop. It should drive over it.
3. Call a vehicle whose wheels can't climb a full block, past a one-block kerb with a gap. It should go round through the gap.

**Boats and amphibious vehicles (6.3).**
1. Call a boat from a lake shore. It should come over the water to the edge nearest you and pull up side on to the bank. Check:
   - where it floats when placed;
   - how it turns and brakes.
2. Call a boat from somewhere with no water near. It should stay where it is and say so (`NOWATER`).
3. Call an amphibious vehicle across water to land. It should come over both and pull up beside you.

**Aircraft (Phase 7, 11.2, 11.3, Phase 0).**
1. Call a fly-in aircraft from afar. It should:
   - appear in the air out of sight;
   - fly over everything on the way, including a tall thin tower;
   - land in the nearest clear spot.
2. Call one that's within about 30 blocks. It should climb, fly over and land.
3. Call one standing in a roofed hangar within about 30 blocks. It should refuse and say why (`NOROOMABOVE`).
4. Stand under where it's landing. It should wait above your head until you move.
5. Stand under a lone hanging block. It should still come.
6. Stand under a roof. It should refuse (`INDOORS`).
7. Block a flight's way after it sets off. It should climb and try again, then within a few seconds:
   - from afar, be put on the ground by you;
   - nearby, stop where it is (`FLIGHTSTOPPED`), and never be teleported.
8. Leave an aircraft hovering from a call made on a build before the flight autopilot change, then load it on this build. It should be held in the air from its first tick.

**Trailers (Phase 10).** Follow the eight steps under **In-game check** in Phase 10, with BrickRacers.

**The server and the phone (Phase 8, 11.4, 11.5).**
1. Set `summonEnabled` false. Calling should be refused (`DISABLED`).
2. Set `summonCooldown`. A second call too soon should be refused, saying how long to wait.
3. Set `summonMaxDistance`. A vehicle further away should be refused (`TOOFAR`) without its chunk being loaded.
4. Set `summonSearchTime` to 1. Calls should still come, just a little later.
5. Have a second player call, stop or remove a vehicle you called. You should be told (`OTHERCALLER`).
6. Call a vehicle that's in another dimension. You should be told so (`OTHERDIMENSION`).
7. Restart the server. Vehicles should still be found where they were last saved (`mtsvehiclelocations.txt`).

**Debug markers (Phase 0).** With `summonDebug` on and hitboxes shown (F3+B), the route, start, goal and candidates should be drawn on a called vehicle. With it off, nothing should be drawn.

**Arrival modes.** Use a pack car with `summonArrivalModes` allowing skid and scripted, on open flat ground unless said otherwise.
1. Press the phone's mode button: it should cycle Normal, Skid, Scripted (only those the pack allows), and the choice should stay after closing and reopening the phone.
2. Call it in Skid mode from about 60 blocks. It should drive in fast with the controls, skid the last few blocks with the tail out away from you, wheels not turning and the skid effect showing, and stop by you with the parking brake on. Check on a second client that it looks the same there.
3. Call it in Scripted mode. It should drive the whole way smoothly, drift in corners, skid to the stop, and park. Check on a second client too.
4. In each mode, step into its path just before it starts to skid. It should stop short of you in a straight line, wait, and pull up once you step aside.
5. In Scripted mode, put a block on its route while it drives. It should stop against it rather than drive through, then replan or be put beside you (`STUCKTELEPORT`).
6. Log out, or walk far enough to unload it, while it's skidding or driving scripted. It should be parked where it was with its parking brake on, and on a client that saw it, not keep sliding.
7. Call a car towing a trailer, a boat and an aircraft with Skid set. Each should arrive normally.

**Still to investigate (1.4).** Find out what goes wrong if a teleported vehicle is spawned again on the same tick it's removed. Until that's known, a server stopping in that one tick can lose the vehicle.

---

## Not in this plan

- Summoning across dimensions. **Decided (2026-12-10):** it stays unsupported, but the player must be told: see 11.5.
- Saving vehicle locations more often than on world unload. Periodic saving was removed on purpose in commit `375b29354`. **Decided (2026-12-10):** keep saving on unload only, autosave included.
