# Summoning work: progress and how to resume

Snapshot taken 2026-12-10 while the work was running. [SUMMONING_PLAN.md](SUMMONING_PLAN.md) is the plan; each finished step there is marked **Done**. This file records where the work stands across branches and what to do next.

## What the user asked for

Do every step in SUMMONING_PLAN.md, including Phase 11 (the review findings), using subagents in waves so no two edit the same files at once. The user's decisions, also recorded in the plan:

- Support boats and amphibious vehicles (6.3).
- Calls between dimensions stay unsupported, but the player is told so with a message of its own (11.5).
- Vehicle locations keep saving on world unload only.
- Server controls (Phase 8): an on/off switch, a per-player cooldown and a maximum distance, with defaults that keep today's behaviour (on, no cooldown, unlimited).

Each step is one commit on `summon2` with the tests passing. Nothing is pushed.

## Done, on `summon2`

- `6c752d8af` Plan updated with Phase 11 and the decisions.
- `53d424115` 11.1: the vehicle stops in time for the caller (new `navigation/GiveWay`, `DriveControls.stopWithin`, message `INTERACT_PHONE_BLOCKED`).
- `43f98dbff` 11.6: a stuck vehicle is parked while it replans.
- `6b57f4bb1` 11.3: a nearby aircraft under a roof refuses (`INTERACT_PHONE_NOROOMABOVE`); a nearby aircraft whose flight times out is not teleported (`INTERACT_PHONE_FLIGHTSTOPPED`).

## Merged into `summon2` (2026-12-10)

- **Allocation (5.1):** `5346ebb30` merges branch `worktree-agent-aea3e5f8d6cc0531a`. `planMb` fell from 6649 to 524 in total; routes are unchanged.
- **Manager and config (11.4, 11.8, 5.2, Phase 8, 11.5):** `36ec8c1d0` merges branch `worktree-agent-ae548c916e60b93cb`. New config entries are `summonEnabled`, `summonSearchTime`, `summonCooldown` and `summonMaxDistance`.
- **Flight (wave 2), committed straight onto `summon2`:**
  - `322f41de6` flight tests. They found and fixed an aircraft placed in the air not being held on the tick it spawned.
  - `931c78b35` 11.2: don't land on a player under the landing spot.
  - `b9b058c5d` 7.1 + 11.7: the new `navigation/FlightCorridor` with a `PLAN_FLIGHT` phase.
  - `d0346862b` 7.2: notice a blocked flight sooner.
  - `178a48e03` 7.3: the indoors check.
  - `f3a59b113` `VehicleSummonFlight` became `navigation/FlightAutopilot`, with saved variables `autopilot_fly*`. Old `phone_fly` saves are still held. That agent also updated CLAUDE.md's Flying row.
- **Known small gap:** an aircraft saved hovering under the old variable names may dip for up to a second after loading, until the once-a-second guard holds it. Fix it in the next wave by running the old-name check on the vehicle's first tick.

Git note: `core.autocrlf=true` is set globally on this machine. A file with mixed line endings must be staged with `git -c core.autocrlf=false add`, or its whole diff turns into a line-ending change.

## Driving and terrain (merged 2026-12-10)

- **Driving, on `summon2`:**
  - `01e505583` first-tick guard.
  - `572ec371b` 3.1: follow a player who moves.
  - `33a643c4b` 3.2: give way to other entities.
  - `4a796ff72` 3.3: notice changed blocks.
  - `eff366a35` Phase 4: new `navigation/DriveMemory` remembers learnt braking per vehicle kind. A weak-brakes vehicle's second call stops 0.07 blocks off instead of 4.98.
  - `49452b859` 5.3: the driving tick stays trivial.
- **Terrain:**
  - `e79dcf076` merges 6.1 and 6.2.
  - `766c1c473` adds the `follow/lowcar` baseline rows that appear when they meet.
- **Tests:** all pass; 112 found, `planMb` 643 (new scenarios added).

## Boats and generalisation (merged 2026-12-10)

- **Boats, on `summon2`:**
  - `fad53ef08` design.
  - `91ab90c6c` `navigation/Medium`.
  - `fa825dc53` `navigation/ShoreFinder`.
  - `c1238867e` summon policy, `summoning/ArrivalSearch` and `INTERACT_PHONE_NOWATER`.
  - `3384def5f` scenarios: lakeshore, river, harbour, island.
  - `d618b9a66` aircraft land on slab decks.
- **Generalisation:** `368efbb1e` merges the general `navigation/VehicleLocationTracker` (the phones' tracker is `VehiclePhone.LOCATIONS`), `navigation/VehicleDebugMarkers` and `PacketVehicleDebugMarkerChange`.
- **Tests:** all pass; 123 found, 162 arrived, `planMb` 691.
- **Worktrees:** all removed, and their branches deleted after merging.

## Trailers (done 2026-12-10)

- Commits on `summon2`:
  - `c10aabb1d` design.
  - `4aa2d391a` `navigation/Trailer`.
  - `b4177fd69` planning with a trailer and the `cartrailer` scenario.
  - `afa81345c` the job's `HITCH` phase, with messages `TOWED`, `TRAILERLEFT`, `TRAILERSLEFT` and `TRAILERUNHITCHED`.
- Tests pass.

## Final review (done 2026-12-10). All waves complete.

- **Commits:**
  - `4f566ab2e` and `4844d821b`: a cancel during a teleport that leaves a trailer behind now says so.
  - `559f8aa3c`: cut-off tests for every new phase and waiting state.
  - `56f5da972`: SUMMONING_PLAN.md now has a Status section (done and open) and an In-game check list.
- **Results:**
  - All 225 `:mccore` tests pass.
  - mccore and the 1.12.2 to 1.20.1 interfaces compile; 1.21.1 was not compiled (needs JDK 21).
  - Scorecard: 157 found, 199 arrived, 60 ticks clipped, `planMb` 900.
- **Open items (details in SUMMONING_PLAN.md Status):**
  - `forest/cartrailer` clips about 57 ticks. A fix needs a soft goal margin, not a hard one.
  - Trailer gaps: a nearby vehicle's trailer isn't checked along its route; `GiveWay` ignores the trailer; replans assume the trailer is lined up.
  - 1.4's in-game question.
  - Phase 9 drive reports.
  - Generalisation leftovers.
- **CLAUDE.md:** the review agent drafted the edits; ask the session or see its final report. The table needs new or moved classes:
  - `navigation`: `GiveWay`, `DriveMemory`, `FlightAutopilot`, `FlightCorridor`, `Medium`, `ShoreFinder`, `Trailer`, `VehicleLocationTracker`, `VehicleDebugMarkers`.
  - `summoning`: `ArrivalSearch`.
  - `baseclasses`: the primitive maps.
  - It also needs the new config entries, messages and wiring, and the test command with `baseclasses.*`.

## To resume

1. Check what was left behind:
   - `git status` in the main checkout and each worktree (`git worktree list`).
   - `git log --oneline 6c752d8af..<branch>` for each branch.
   - Uncommitted work in a worktree may be half done: finish it or discard it.
2. Finish any step that was cut off, in its worktree, or start it again.
3. (Done: both worktree branches are merged; skip this step.) Merge into `summon2`, one at a time:
   - `refs/heads/worktree-agent-aea3e5f8d6cc0531a` (5.1), then `refs/heads/worktree-agent-ae548c916e60b93cb` (manager).
   - Expect conflicts in `LanguageSystem`, where every branch appends `INTERACT_PHONE_*` entries at the end of the group: keep them all.
   - Expect a possible conflict in `VehicleSummonJob.locate()`, and possibly in the scorecard baseline: rerun the scorecard and copy it over the baseline only if the movement is the intended `planMb` drop.
   - After each merge, run the tests:
     `./gradlew :mccore:test --tests 'minecrafttransportsimulator.systems.summoning.*' --tests 'minecrafttransportsimulator.systems.navigation.*' -i`
4. Then remove the worktrees: `git worktree remove --force <path>` and `git branch -d <branch>`.
5. Carry on with the waves still to run. Run each in the main checkout after the merges, as they all touch `VehicleSummonJob`:
   - **Wave 3: driving.**
     - Phase 3: 3.1 follow a player who moves; 3.2 give way to other entities, reusing `navigation/GiveWay`; 3.3 notice changed blocks.
     - Then Phase 4: weak brakes, with what was learnt cached per vehicle definition.
     - Then 5.3: keep the driving tick trivial.
   - **Wave 4: terrain.**
     - 6.1: slabs and path blocks as surfaces (all six `mcinterface*` `WrapperWorld` classes, plus `FakeTerrain`).
     - 6.2: `maxUp` from the vehicle.
     - Then 6.3: boats and amphibious vehicles. Plan this first: recognise a vehicle that floats, treat water as its surface and land as blocked, and pull up at the water nearest the player.
   - **Wave 5: the rest.**
     - Phase 10: trailers. Write the detailed plan into SUMMONING_PLAN.md first, as Phase 10 asks.
     - The remaining Phase 0 generalisation: `VehicleLocationTracker` keyed by any ID, and the debug marker classes.
     - Then a final review of the whole branch against CLAUDE.md.

## Needs the user, not code

- **In-game checks:** every step is marked unverified in game. The steps for 11.1, 11.3 and 11.6 are below; ask for the others when each wave reports.
  - **11.1:** call a car from about 60 blocks away and step onto its path 10 to 15 blocks ahead. It should stop about a block short without hurting you, carry on when you step aside, and park saying it waited if you stay for 20 seconds.
  - **11.6:** block a car's path on a hill. It should stay on its parking brake while it replans, then drive off.
  - **11.3:** a fly-in aircraft in a roofed hangar within about 30 blocks should refuse to take off and say why. One whose flight is blocked for 90 seconds should stop where it is, not be teleported.
- **Phase 9:** drive reports (`summonDebug` on) from a car, a truck or bus, and a tracked vehicle.
- **1.4 open gap:** a vehicle can be lost if the server stops during the one tick of `TELEPORT_SPAWN`. This needs investigating in game.
- **`CLAUDE.md`:** add `GiveWay` to the Driving row of the table, and any other new classes once merged (the user's file to edit).
