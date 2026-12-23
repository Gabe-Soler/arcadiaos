# Changelog

All notable changes to ArcadiaOS. Versions follow semver.

## [Unreleased]

## [1.1.1] - 2026-12-22

The results published for 1.1.0 stand as 1.1.0's. Over the same 900 runs 1.1.1 finishes every one, and no scenario's headline moves by more than 0.0012. On the fleet design track it finishes 599 of 600: in one `cascading_faults` run (seed 31) the crew's only hauler and only excavator break down within two minutes of each other. On 400 other seeds of that scenario 1.1.1 finishes 398 and 1.1.0 finishes 397.

### Fixed

- **A robot ran flat beside robots that were charging.** With the site bank in its last quarter, new station charging waits for Earth's approval (`commit_energy_reserve`), which can take most of a sol. A robot at its low-water mark waited too, and could go flat where nothing could reach it. It now takes the slot of a robot that is above its own low-water mark and still had at least as much to draw, so the reserve gives no more than it was already committed to. A crew of 2 scouts, 1 excavator, no hauler and 10 compactor-sinterers finishes 51 of 60 runs where it finished 27. In the other 9 its excavator, the only robot that can tow, breaks down with a fault that only a depot can clear.

### Changed

- **CI** runs the integration tests against ArcadiaBench's release 1.1.0 instead of a commit just before it.

### Added

- **A Dockerfile.** ArcadiaOS builds into an image whose entrypoint is the coordinator, which is how ArcadiaBench's leaderboard builds and runs an entry. It needs no network, no writable files and no privileges at run time. CI builds it and checks that a run in the container is byte for byte the run of the binary.

## [1.1.0] - 2026-11-16

It speaks arcadia-protocol 1.1.0, which does not work with protocol 1.0: it needs ArcadiaBench 1.1 or later. It builds on both of ArcadiaBench's catalogs: 1.0, and the default 1.1, where a build takes weeks. On catalog 1.1, seeds 1–50, it finishes all 900 runs with no policy violation and no robot lost, 9 to 15% ahead of the greedy baseline in every scenario ([ArcadiaBench's v1.1 results](https://github.com/Gabe-Soler/arcadiabench/blob/v1.1.0/results/v1.1/RESULTS.md)).

### Added

- **`arcadiaos design-crew`: a crew of its own design** for ArcadiaBench's fleet design track. Given a scenario (the `hello` and the goal, as `arcadiabench scenario --goal` prints them) and a mass budget, it prints a crew file. It plans the pad for every crew within the limits with the capacity plan, holds the build time to what the plant can deliver, charges each crew for what its robots' absence would cost, and keeps a robot to repair and one to charge in the field. On catalog 1.1 it sends 2 scouts, 1 excavator, 1 hauler and 10 compactor-sinterers. Over all six variants, seeds 1–10, that crew's headline is 0.603, against 0.409 for the Medium preset's crew.
- **Building on ArcadiaBench's catalog 1.1,** where a square metre takes hours and tens of kilowatt-hours to sinter and compaction takes most of the tolerance off a cell.
  - **Settlement.** Digging, filling and grading aim at the target raised by the compaction settlement the simulator states, so a cell settles onto the target.
  - **Measured before it is sintered.** Every scan of a cell whose surface has not moved is another sample of its height, and the estimate is their mean. A compacted cell is sintered only once its scans place it inside the tolerance and within the slope limit of every compacted neighbour, clear of the scans' noise; one too close to call is scanned again, and one that fails is regraded while that still costs minutes. Of two neighbours a step too far apart, the unsintered one gives way, or else the one further from the target.
  - **Wear from observation.** Wear is read from what a robot shows, not from assumed rates: wheel slip, motor current and dust coverage above the robot's own first readings, and for the tool the energy its work draws over the estimate. How fast it grows is what the robot, or the rest of the crew, has shown per hour since its last maintenance.
  - **Maintenance counted for as long as it pays.** Wear keeps growing, and later maintenance would take the same wear off in its turn, so a repair's benefit is counted over that time and not over all the work left. On a build of weeks the old count made every hour look like an emergency. Of a repair and a service, the one that returns more per second of downtime is chosen, and the fixed overhead charged to a stop falls from 900 s to 300 s.
  - **A decision when something happens.** While some robots work and others have nothing to do, ArcadiaOS no longer wakes every 15 minutes. It wakes when the first idle robot would be half-way to needing to park and charge, or after two hours at most, and otherwise on events. A build of 50 sols takes about 3,700 decisions where it took 7,400.
  - **A robot is worth the time the build would lose without it.** Cannibalizing was weighed against a lost robot priced at six hours of crew time, and at a sol when nothing else could bring a robot back. Now the rest of the build is planned with and without the robots involved, and the difference is the price. Parts are weighed against the slow way back even when the hands for it are busy at the moment, and a donor that is down but has its own way back counts as a robot the crew has. Over 900 runs of catalog 1.1 one robot is stripped where ten were.
  - **A donor is released when the parts are no longer needed.** A robot named as a donor stayed reserved, and unrepaired, after the robot it was meant for had come back another way. One run lost a sinterer for ten sols to this.
  - **The plant sets the pace where it is short.** The capacity plan's build time is now held to the energy the site can deliver over a sol: what the station slots carry, or fission plus the sol's mean of the sun at the dust last measured, less the essential load. On catalog 1.1's Large outposts this is the limit: the crew already uses 96 to 98% of what the plant generates, so ArcadiaOS does not try to schedule its way past it.
  - **A plan for work that appears.** The capacity plan was solved again only as work drained. Rework found at the end of a build met a plan solved for a finished pad, in which no robot had the role, so none was sent to charge for it: one run sat for six sols with four cells ready and every sinterer nearly flat. The plan is now solved again when a capability gets work it had none of, or the workload grows 15% past the one planned. That run takes 27 sols where it took 43.
  - **A recheck that measures before it redoes.** When the pad looks finished and the run goes on, a crew that sinters slowly no longer redoes its four most suspicious cells a round. It scans the pad again, up to 48 times, and redoes only cells that the averaged scans put three standard errors past a limit, or else the one most likely cell. A sintered cell is judged on the scans made since it was sintered: it was sintered because the earlier ones looked good, so their mean flatters a cell near a limit.
  - **Earth's answer has to find a pass.** On a link that works in pass windows, the expected answer time adds the wait for a pass: the gap after the window in progress when the answer would be ready within it, about half a gap otherwise, from the gaps seen so far. Earth's own response time comes from the simulator's constants.
  - **Measuring only where it pays.** A crew that sinters a cell in a minute or two, as on catalog 1.0, sinters first and reworks afterwards as before.

### Changed

- **Protocol 1.1.0.** ArcadiaOS speaks arcadia-protocol 1.1.0.
  - **Constants from the simulator.** `hello` now carries the constants of the simulator's world (`scenario.constants`), and ArcadiaOS uses them in place of the values it assumed: the grade window, compaction settlement, minimum work time, rock density, the repair, tow, service and cannibalizing numbers, the heater's threshold and draw, the relay radio power, the lost-link timeout and Earth's response time. Without them it assumes protocol 1.0's reference constants, as before.
  - **Mobile chargers' tanks.** A charger's own reading of its tank (`tank_wh`) replaces ArcadiaOS's running estimate whenever the snapshot is current.
  - **Pass windows.** The Earth link's new cause `between_passes` and the end of the window in progress (`window_end_t`) are taken in, and the expected time of Earth's answer uses them.
  - **Later minor versions.** Values this version does not know (a status, a surface, a reject reason, a fault severity, an uplink, an objective) are handled safely instead of being impossible: an unknown status is not commanded, an unknown surface is treated as unworked ground, and an unknown message is ignored.
- **Cold nights.** When heaters will run is still forecast as a window of the sol, but a temperature seen on the wrong side of the simulator's threshold now moves the window. On ArcadiaBench the assumed window already holds, so nothing changes there.
- **Integration tests.** The existing ones name ArcadiaBench's catalog 1.0, a new one builds on each outpost of catalog 1.1, and CI runs them against ArcadiaBench's `main` at the commit that added catalogs and the fleet design track.
- **The test simulator's world is a parameter.** `tests/support/minisim.rs` can be a world like catalog 1.1 (settlement, errors on graded, settled and scanned heights, constants in `hello`), and a crew test builds in it.

## [1.0.0] - 2026-11-04

The first release: a coordinator that builds ArcadiaBench's landing pad with any crew, under faults, power limits, a delayed and intermittent Earth link, and Earth's authority policy.

### Added

- **Protocol.** Speaks arcadia-protocol 1.0.0, and decides from `hello` and observations alone, never ground truth.
- **Planning.** The pad as a per-cell task graph (survey, dig, fill, grade, compact, sinter, verify), swept section by section; a cut-and-fill material ledger with stockpiles, spoil casting and borrowing; the blast berm; verification batches, rework and a recheck loop that never stalls.
- **Allocation.** A hybrid method: a linear program, solved by an in-tree simplex, splits each capability's work into roles, and a deterministic sequential auction dispatches ready tasks at every decision. A robot may take the pad step that feeds one of its roles.
- **Scheduling.** Dependency order across sections so every robot works at once, help mode, interruptible jobs and anticipation.
- **Energy.** Reserves and affordability checks before every task, charge targets sized to the remaining work, the quickest station or mobile charger, rescue of stranded robots, a forecast of the site bank that keeps optional charging off a draining grid and takes surplus solar, and parking charged for cold nights.
- **Faults and recovery.** Field repair, a tow to a depot for service, charging in place, a mobile charger brought over, and cannibalizing a redundant donor once Earth agrees, chosen by cost; wear inferred from health telemetry and usage, and predictive maintenance when it pays.
- **Authority and Earth.** Every action under the policy in effect: notifies for level-2 actions, a cost model for the level-3 fallback rule, never a level-4 action without approval, status reports, policy updates, and work that carries on through outages and the conjunction blackout.
- **Coverage.** Work kept inside the base station's coverage, scans entered from covered cells, the berm built from covered borrow cells, relays stationed when they pay, and robots out of contact never commanded.
- **Executor.** The whole command lifecycle with back-off, retries, cancellation and `wake_at`.
- **Diagnostics.** Silent by default; `ARCADIAOS_LOG=info` or `debug` writes plans, charging, faults and commands to stderr.
- **Results.** On ArcadiaBench 1.0 it completes all 900 of its runs over the catalog with no policy violation and no robot lost, and has the best headline in all 18 scenarios.
- **Documentation.** `docs/architecture.md` and the README.
- **Tests and CI.** Unit tests, synthetic crews of 3 to 20 robots on a small simulator written from the protocol's semantics, robustness and stdio session tests, and an end-to-end job against ArcadiaBench.

## [0.1.0] - 2026-11-02

The project scaffold.

- A coordinator process that speaks arcadia-protocol 0.1.0 on stdin and stdout: the version handshake, the observation and decision loop, and `end`. Its planner was a placeholder that returned empty decisions.
- Tests that drive the real binary over stdio, playing the simulator.
- CI.
