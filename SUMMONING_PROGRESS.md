# Summoning work: progress and how to resume

Snapshot taken 2026-12-21. [SUMMONING_PLAN.md](SUMMONING_PLAN.md) is the plan, and its **Status** section is the full list of what's done and open. This file says where the work stands and what to do next.

## Where it stands

All work is on `summon2`, nothing is pushed, and there are no worktrees or side branches left.

- **Phases 0 to 8, 10 and 11:** done in code and tests, all before 2026-12-10. The details are in the plan's Status section, and the commit history from `6c752d8af` onward.
- **After the final review (2026-12-10):** seven fixes and a refactor, from `a62e55032` to `2f82d8415`. These include Phase 10 trailer gaps 2 and 4.
- **Arrival modes:** committed as `2ba8fedaf` (normal, skid and scripted, the pack fields, and the phone's mode button).
- **Brought up to CLAUDE.md's rules (2026-12-21, not committed yet):**
  - Line endings restored on 11 files.
  - The skid stops for a caller who steps in, a held-back scripted drive counts as stuck, and scripted drives get a stuck check.
  - A skid starts only where its straight line to the goal fits (`TerminalSkid`).
  - The client's autopilot state is dropped when a vehicle is removed.
  - Exit tests for both modes.
  - Scorecard rows `<place>/car@skid` and `<place>/car@scripted`.
  - CLAUDE.md and the plan updated.
- **Tests:** all 245 pass. The scorecard reads 191 found, 233 arrived, 60 ticks clipped, `planMb` 1100, and 3 skid checks clipped (all at `forest`).

Git note: `core.autocrlf=true` is set globally on this machine. A file with mixed line endings must be staged with `git -c core.autocrlf=false add`, or its whole diff turns into a line-ending change. Before committing, check `git diff --cached --stat` shows only real changes.

## Next steps

In this order:

1. **Trailer gaps 1 and 3** (Phase 10, left open): plan a nearby vehicle with a trailer, and replan with one, starting the trailer follower from the trailer's real pose instead of lined up behind. Decide whether gentler turns for nearby vehicles are worth some getting `NOWAYFROMHERE`.
2. **A soft margin on goals**, so `forest/cartrailer`'s 57 clipped ticks, and the `forest` skid clipping, go away without losing routes. Trying a hard margin lost routes; see Phase 10 step 3.
3. **Arrival modes, open items:**
   - The skid starts late and slow on routes that turn just before the run-in.
   - Scripted mode doesn't follow the caller (3.1) or recheck blocks (3.3).
   - A cut-short scripted skid finishes with the real controls.

## Needs the user, not code

- **In-game checks:** every step is unverified in game. Work through the plan's **In-game check list**, including its new **Arrival modes** part.
- **Phase 9:** drive reports (`summonDebug` on) from a car, a truck or bus, and a tracked vehicle.
- **1.4 open gap:** a vehicle can be lost if the server stops during the one tick of `TELEPORT_SPAWN`. This needs investigating in game.
- **1.21.1:** `mcinterfaceneoforge1211` isn't compiled here; it needs JDK 21.
