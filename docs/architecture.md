# ArcadiaOS architecture

ArcadiaOS is the coordinator: it turns Earth's goal into work for a crew of robots and keeps that work on track. This document describes ArcadiaOS as released in 1.0, with what 1.1 has changed so far marked as such: the world model, capability registry, planner, allocation, scheduling, energy policy and executor at its core; fault response and predictive maintenance; the authority layer, Earth messages and blackout behaviour; coverage-aware planning; and how it does on ArcadiaBench 1.0.

ArcadiaOS speaks arcadia-protocol 1.1.0. The protocol's [semantics](https://github.com/Gabe-Soler/arcadia-protocol/blob/v1.1.0/docs/semantics.md) define everything it can rely on. A simulator on protocol 1.1 sends the constants of its world in `hello` (`scenario.constants`), and ArcadiaOS uses those in place of the values it would otherwise assume; [Tuning](#tuning) says which, and what it still assumes because no message carries it.

## Principles

- **Only the interface.** Every decision is built from `hello` and observations: the orbital prior, scan results, robot states and events. ArcadiaOS never reads ground truth, log files or simulator internals, and it does not depend on ArcadiaBench.
- **Crew-agnostic.** Robots are described only by their capabilities, rates, energy costs and capacities. Nothing is keyed to robot ids, positions or the site layout; roles emerge from allocation.
- **Derived, not stored, plans.** Each cell's next step is recomputed from the world model at every decision, so a surprise (a rejected command, an unexpected scan) replans automatically.
- **Deterministic.** The same inputs give the same commands. Collections are ordered (`BTreeMap`/`BTreeSet`), ties are broken by robot index and task key, and nothing depends on the wall clock.
- **Silent by default.** Diagnostics go to stderr only when `ARCADIAOS_LOG=info|debug` is set, and never influence a decision.

## The decision loop

`run(input, output)` handles the session: version handshake, then one decision per observation, then `end`. For each observation the [`Coordinator`](../src/coordinator.rs) does the following:

1. Takes in the robot states, then the events in order: command outcomes, scan results, faults, power, weather and comms reports, and Earth messages. The landing-pad goal arrives as an Earth message and creates the plan; approvals, vetoes, reprioritisation and policy updates take effect as they arrive. Health telemetry updates the wear estimates, power reports update the bank forecast, and each robot's performance factors are refreshed.
2. Works out the covered part of the site, and refreshes the capacity plan when the remaining work, the set of working robots, or a robot's faults have changed.
3. Derives the ready tasks from the plan.
4. Recovers disabled robots: service or charge in place, field repair, tow, a mobile charger brought over, or parts from a donor (asking Earth first; see [Authority](#authority-and-earth)).
5. Starts maintenance that is pressing enough not to wait for a natural break.
6. Stations a relay, or stands one down, where coverage needs it.
7. Sends robots below their energy low-water mark to charge (or brings a mobile charger to them).
8. Runs the auction over free robots, plus robots whose current job may be interrupted.
9. Gives leftover robots maintenance at this natural break, a charge (when work waits on energy), an opportunistic top-up, a parking charge for the night, or a move towards upcoming work.
10. Reports to Earth: a `notify` for the decision's level-2 commands, approval requests, and a status report when one is due.
11. Requests a `wake_at` while anything waits on time: a retry back-off ending, an idle or disabled robot, an approval deadline, or nothing in flight.

## Modules

| Module | Responsibility |
|---|---|
| `world` | World model: per-cell site knowledge (`world::site`), the crew (`world::fleet`), stations, depots, the base station, power, weather, the Earth link and the policy in force. |
| `design` | Crew design: which crew to send for a scenario and a mass budget (`arcadiaos design-crew`). It runs no session. |
| `registry` | Capability registry: who can do what, at what rate and energy per unit, haul and charger capacities, and the travel and work cost models built on them. |
| `planner` | Goal → task graph: sections and sweep order, per-cell readiness, berm, verification batching, rework and the recheck loop. `planner::material` keeps the cut/fill ledger: stockpile siting, spoil casting, haul sources and borrow. |
| `tasks` | Task and stage types shared by the planner, allocator and executor. |
| `capacity` + `lp` | Capacity plan: a small linear program that splits each capability's work across the robots able to do it, solved by an in-tree two-phase simplex. |
| `allocator` | Deterministic sequential auction: bids, scores, pruning and greedy award with conflict checks. |
| `energy` | Reserves, affordability, charge targets, station queues, mobile chargers and rescue. |
| `power` | The site bank forecast (fission, half-sine solar scaled by measured dust transmittance, essential load, scheduled charging) and the assumed cold-night window. |
| `health` | Smoothed health telemetry, usage since the last maintenance, wear estimates, performance factors and the predictive-maintenance rule. |
| `recovery` | The next recovery step for a stuck, failed or offline robot, costed and gated by the authority layer. |
| `authority` | The level of every action under the policy in effect, approval requests and Earth's answers, the level-3 fallback rule, notifies and status reports. |
| `coverage` | Which cells the base station and holding relays cover; scan areas entered from a covered cell. |
| `executor` | Command lifecycle: deterministic ids, accepted, completed, failed or rejected, back-off, cancellation, and which robots in-flight commands engage. |
| `coordinator` | One decision per observation, tying the rest together. |
| `config` | Every assumption and tuning knob in one place. |
| `diag` | Optional stderr diagnostics. |

## World model

Each cell's knowledge starts from the orbital prior (elevation only, with noise) and is replaced by scan results: elevation, surface state, boulders and density. Between scans it is carried forward by modelling every completed command:

- Dig cuts to the target and clears the cell.
- Grade sets the target elevation.
- Compaction settles the cell slightly.
- Sinter stabilises it.
- Dumps raise a cell by mass ÷ (density × area), and loads lower it.

Each cell also records the time of its last known change and the issue time of the latest scan that covered it afterwards. That is exactly what verification needs: a scan counts only if it started after the cell's last change. A command that fails or is refused for a reason that suggests the model is wrong marks the cell *stale*, and the cell is rescanned before more work is planned on it.

## Capability registry

The registry indexes robots by capability. A capability is usable when its rate is positive, and for hauling and charging also its capacity; a `missing_capability` rejection disables it for that robot. The registry provides the cost models used everywhere else:

- **Travel:** Euclidean distance × cell size ÷ speed. Its energy is distance × drive energy plus idle draw on the way.
- **Work:** units ÷ rate, never less than the per-step floor. Its energy is units × energy per unit plus idle draw.
- **Towing:** the tower's travel, at a reduced speed and with a higher drive energy.

Each robot also carries **performance factors** (speed, drive energy, work rate and energy, scan rate, energy overall). Every cost model applies them, so estimates, reserves, affordability, charge targets and the capacity plan all follow a robot's actual condition. They come from the health model: a degraded fault applies its penalty at once (a wheel fault slows driving, a battery fault raises all energy use, and so on), and completed work teaches a residual calibration. That calibration is the ratio of actual to estimated energy and duration, a geometric moving average that is never below 1. Its first 10% is left to the safety factors estimates already carry; only the excess is applied.

## Planning model

### Task graph

Each pad cell moves through **survey → dig → fill (only when low) → grade → compact → sinter → verify** on its own; dig and fill are independent of each other but both come before grading. The planner reads a cell's needs from its knowledge:

| Cell knowledge | Next step |
|---|---|
| Not scanned, or stale | Survey (its section is rescanned) |
| Natural, stockpile or berm surface | Dig; also fill if lower than target − 0.10 m |
| Cleared, boulders or higher than target + 0.10 m | Dig (re-cut) |
| Cleared, lower than target − 0.10 m | Fill up to target − 0.05 m |
| Cleared, within the window | Grade |
| Graded | Compact |
| Compacted | Sinter (or finished when the pad needs no stabilising); a crew that sinters slowly measures it first, see below |
| Stabilised and within tolerance | Finished, then verified by a scan |
| Prepared but out of tolerance, or marked for rework | Regrade, re-cut or refill, depending on how far off it is |

The thresholds rest on one interface assumption: grading levels a cell only within 0.15 m of the target. ArcadiaOS keeps a margin inside that window. If a grade is still refused, it tightens that cell's window and brings the cell much closer to the target first, so a narrower simulator window is handled too.

### Settlement and measured fit

Compaction lowers a cell by the settlement the simulator states (`compaction_settlement_m`: 1 cm in protocol 1.0's reference constants, 4 cm in ArcadiaBench's catalog 1.1). So digging, filling and grading aim at the target raised by that much, and a graded cell is judged against the raised level.

Where sintering is slow, a cell is measured before it is sintered. On catalog 1.1 a square metre takes seven hours and 37 kWh to sinter, and a compacted cell out of line costs minutes to regrade.

- **Averaged scans.** A scan's height carries about a centimetre of error. Scans of a cell whose surface has not moved since are averaged, so the error of the estimate falls with the square root of their number. The average starts again when work moves the surface, when a scan shows a different surface, or when a reading is more than 5 cm from the mean.
- **Fit.** A compacted cell is fit to sinter when its averaged height is inside the tolerance, less a 5 mm margin, and its step to each compacted or sintered neighbour is inside the slope limit, each by two standard errors. A cell clearly outside is regraded. A cell too close to call is scanned again, up to 16 times.
- **Who gives way.** A step over the limit is charged to the cell that is not yet sintered, or else to the one farther from the target, so one regrade settles it.
- **Batching.** Cells to measure join the verification scan. They are scanned once a batch has accumulated, and at once in the end game or when fewer than eight cells are ready to sinter.
- **Only where it pays.** A crew is careful in this way when its quickest sinterer needs at least `careful_sinter_s` (900 s) for a cell. A crew that sinters a cell in a minute or two, as on catalog 1.0, sinters first and reworks afterwards.

### Sections and sweep order

The pad is swept boustrophedon-style, starting from the corner nearest the crew, along the longer side, so consecutive cells are neighbours. It is cut into sections: bands of whole lanes, about 40 cells each. Sections are the unit of surveying, and of spreading robots that share a capability, so one section can be surveyed while another is compacted. A cell's sweep rank orders the pipeline: upstream work on early cells is needed first.

### Material balance

- **Stockpiles** are cells in a ring just outside the pad, never berm, borrow, station or depot cells, inside the base station's coverage when there are enough such cells, each allowed to rise a limited height.
- **Dig spoil** fills the digger's own payload first. The overflow goes to the destination chosen for that dig:
  - a berm cell within a short reach that still needs material;
  - otherwise a fill cell within reach whose need matches the expected overflow. The cell is rescanned afterwards, because the amount is an estimate;
  - otherwise the nearest stockpile with room, leaning towards the berm.

  A crew without any hauler casts spoil into fill and berm cells at any distance, which is the only way it can move material.
- **Hauls** take material from the cheapest pile: travel there plus travel on, with a small penalty for borrowing. Stockpiled spoil is taken first. When spoil runs short, native regolith is borrowed from pile sites to a limited depth.
- **Ledger.** It records spoil cast, spoil reused and regolith borrowed, so the plan's cut/fill balance is visible at `info` level. Fill aims for just inside the grade window rather than the exact target, because grading finishes the job.

### Berm

Berm cells are surveyed first, to learn their base elevation and density. Hauls and spoil then raise them to the specified height plus a margin, sized with a density safety factor; a berm cell outside the base station's coverage is fed instead by digs at its borrow cell, inside coverage, casting their spoil onto it (see [Coverage](#coverage)). A scan after the last deposit confirms each cell; a short cell gets more material.

### Verification, rework and recheck

- **Verification batches.** Finished cells are verified in batches: a scan of the bounding box of the finished but unverified cells, once enough have accumulated. In the end game (the last few cells) every finished cell is scanned right away, and idle scanners wait at the work front, so the final verification follows the last sinter within seconds.
- **Rework.** A scan showing a finished cell out of tolerance sends it back for rework.
- **Recheck.** If every cell looks finished and verified but the run continues, something is hidden: a slope just over the limit, or a berm cell a little short. The planner then requests a whole-site recheck scan.
  - **A crew that sinters quickly** reworks the most suspicious cells (furthest from the target, or the steepest step), up to four a round, and tops up the weakest berm cells.
  - **A careful crew** measures first. Each cell gets a score: how far its averaged height, or its step to a neighbour, is past the limit, in standard errors. Cells more than three standard errors past a limit are redone, all at once. Otherwise, while some cell is not clearly inside and has fewer than 48 scans, the pad is scanned again: a scan takes minutes and a cell redone takes hours. When scanning has told what it can, the one cell with the highest score is redone. Each round that fails allows as many scans again.
  - **A sintered cell is judged on the scans made since it was sintered.** It was sintered because the earlier scans looked good, so their mean flatters a cell near a limit. In one catalog 1.1 run this hid a 3.61 cm step, against a limit of 3.49 cm, through 79 rechecks.
  - Each round always schedules something, so the run never stalls.

## Allocation method

The outline left the allocation method open: auction-based, MILP, or a hybrid. ArcadiaOS uses a **hybrid**: a linear program for strategic capacity planning, and a deterministic auction for tactical dispatch.

### Capacity plan (linear program)

For every capability `k` with remaining work and every working robot `r` able to do it, let `τ[r,k]` be the time `r` would need to do all of `k`: work, driving between steps, and the charging the energy implies. The plan solves:

```text
minimise   T + ε · Σ τ[r,k] f[r,k]
subject to Σ_r f[r,k] ≥ 1          for every capability k
           Σ_k τ[r,k] f[r,k] ≤ T   for every robot r
           f ≥ 0
```

`f[r,k]` is robot `r`'s share of capability `k`, and `T` is the makespan if the work were perfectly divisible. The small second term picks, among makespan-optimal splits, the one using the least robot time, so each robot stays on what it does best. In the default crew, the excavator could also haul, but the dedicated hauler keeps up alone and is faster, so hauling is not one of the excavator's roles. Shares become **roles**. The plan is re-solved when the fleet changes, when a capability's work runs out, every time the remaining work drains by 15%, and when work appears that it knows nothing of: a capability that had none, or a workload grown 15% past the one planned. Rework found at the end of a build is such work. Before this, it met a plan solved for a finished pad, in which no robot had the role, so no robot was sent to charge for it. It is small (one variable per robot-capability pair), so it is solved exactly by an in-tree dense simplex with Bland's rule. That needs no solver dependency, and the result is deterministic.

**The plant's limit.** Each robot's time includes its own charging, but the crew shares the station slots and one plant. So the makespan is held to the time the site needs to deliver the energy of the remaining work:

```text
deliverable = min(power of all station slots,
                  fission + solar peak × transmittance / π − essential load)
makespan    = max(T, energy of the remaining work / deliverable)
```

The solar term is the sol's mean of the clear-sky curve at the dust last measured. The shares stay as solved: who does what best does not depend on the plant, only how long the build takes and what each robot's time is worth. On catalog 1.1's Large outposts the plant is the limit. The crew there already uses 96 to 98% of what it generates, so there is little for scheduling to win.

### Dispatch (sequential auction)

At every decision each free robot bids on the ready tasks it can do. A bid is the robot's concrete plan for the task: command parameters, haul source, travel, duration and energy. It is scored in seconds:

```text
score = travel time
      + seq_weight × (1 − u) × sweep rank
      + crowd_penalty × same-capability robots already working the section
      + help_penalty if the capability is not one of the robot's roles
```

- `u` is the robot's utilisation in the capacity plan. The bottleneck (u ≈ 1) mostly minimises its own travel, which matters most for slow robots doing long work. Robots with slack follow the sweep so the bottleneck finds contiguous ready cells ahead of it.
- **Feeding steps count as roles.** A robot also counts as having a role for the pad step just before one of its roles, on the same cell: digging feeds grading, grading feeds compaction, and compaction feeds sintering. The capacity plan's split is a vertex of its linear program, so among identical robots it gives a fast feeding step such as compaction to one of them. Without this rule the other sinterers chased that robot's moving front: on ArcadiaBench Large they drove about four cells before every sinter. With it, a sinterer compacts the next cell and sinters it close by.
- Bids the battery cannot afford are dropped.
- Each robot first ranks its tasks by a cheap lower bound (direct travel plus the same priority terms) and fully plans only the best few, which keeps decisions fast for large crews.
- Bids are then awarded greedily, lowest score first. Ties go to the lower robot index and then the lower task key. Robots, tasks and cells already taken are skipped, and only one ground-changing command runs on a cell at a time.

### Why this method

- **A pure auction has no global view of roles.** Without the plan, a multi-capability robot is tempted by work another robot does better, starving its own speciality. The linear program supplies that view cheaply and explainably.
- **A pure MILP is the wrong tool for dispatch.** The interesting decisions are made one command at a time, as events arrive, with surprises. A MILP over the whole schedule would have to be re-solved at nearly every decision, could not meet a per-decision time budget for 20 robots and hundreds of tasks, and needs a solver. The good MILP solvers need C++ toolchains, and the pure-Rust options pull in a dozen crates.
- **Hungarian assignment** solves one round optimally, but there are usually one or two free robots per decision, so a greedy auction matches it in practice. The auction also handles conflicts (one command per cell) and per-robot plans naturally.
- **The auction is CBAA-style.** Consensus-based bundle auctions are designed to run distributed, so robots or sub-crews out of contact could bid locally with the same scoring.

## Scheduling

Dependencies are enforced by construction: a task is ready only when its predecessors are done. Fill and dig run in either order, grading waits for both, and so on.

- **Priority** comes from the sweep rank, scaled by each robot's slack. Surveys come first, then the pad, then berm work, which moves up once the pad is nearly done.
- **Parallelism** comes from per-cell tasks: robots of different capabilities work in different places at once, and robots of the same capability spread across sections through the crowding penalty.
- **Help mode:** a robot takes work outside its roles only when none of its own is available.
- **Interruptible jobs:**
  - Anticipatory moves are cut short as soon as real work appears.
  - Opportunistic charges are cut short only once enough work is waiting, which avoids flip-flopping between the plug and the pad.
- **Anticipation.** Idle robots whose roles work the pad surface move towards the first unfinished cell in sweep order, so they are on site when the work arrives.

## Energy policy

The simulator draws a step's energy when the step starts, and a step the battery cannot cover drains the robot and leaves it offline. So:

- **Reserve.** A robot keeps enough charge to drive from wherever a task ends to the nearest station (with a safety factor), plus a margin for telemetry noise: 2.5% of capacity, at least 25 Wh.
- **Affordability.** A task is issued only if the battery covers its energy estimate (with a safety factor) and that reserve. A robot below its low-water mark charges before anything else.
- **Charge target.** A robot charges to what its remaining share of the work needs, from the current workload and the capacity plan, plus the drive back and the reserve. It never charges less than a worthwhile top-up, and never more than full, so the last charge of the run is not wasted.
- **Source choice.** Every station is considered, with the expected queue from robots already charging there and the bank's delivery fraction, alongside every free mobile charger with enough in its tank. The quickest option, return trip included, wins.
- **Swapping slots.** While the site's energy reserve is locked (`commit_energy_reserve`, see [Authority and Earth](#authority-and-earth)), a robot at its low-water mark may take the slot of one that is charging. The robot that gives way must be above its own low-water mark and still have at least as much to draw as the other needs; of those, it is the one furthest above its mark. The bank then gives no more than it was already committed to, so Earth is not asked.
- **Opportunistic charging.** A robot with nothing to do that will need more energy anyway tops up now.
- **Mobile chargers and rescue.** A mobile charger serving a robot is reserved until the session ends. A stranded robot that can reach no charger gets the nearest free mobile charger driven over to it. An idle charger whose tank has fallen below half goes to a station to fill its battery and then its tank.

## Faults and recovery

Faults arrive as `robot_fault` events and as each snapshot's `faults`. A robot whose status is stuck, failed, offline or being towed is out of the capacity plan, and its task is released for others (a `fault` or `stuck` failure does not back the task off). A lost robot is gone for good: never commanded, never a recovery target. Recovery runs first at every decision, most-needed robot first (robots whose capabilities still have work come before the rest). [`recovery`](../src/recovery.rs) derives the *next step* from the robot's current condition, so a surprise on the way simply replans:

| Condition | Steps considered |
|---|---|
| On a depot cell, stuck or failed | `service` in place (accepted for a disabled robot there) |
| Offline at a station, or beside an idle mobile charger | `charge` in place |
| Stuck | field `repair`; `tow` to a firm cell nearby (a compacted or stabilised one if known), or to a station if the battery is also empty |
| Failed, field repairable | field `repair`; `tow` to a depot, then `service` |
| Failed, not field repairable | `tow` to a depot, then `service`; `cannibalize` a donor only where the policy allows it |
| Offline | bring a mobile charger over; `tow` to a station |

Each candidate is costed in seconds until the robot is back:

- the helper's drive (and a charge first, if its battery cannot cover the step and the reserve);
- the repair work (from the robot's field-repairable faults, being stuck and its estimated wear) or the tow;
- queueing at the depot or station;
- the service or charge that follows.

The cheapest permitted option wins; ties go to the lower helper index. Helpers are free robots or robots on interruptible jobs. A helper that cannot afford the step is sent to charge for it. While a mobile charger is on its way, the robot waits for it. Engaged robots (being repaired or towed, or a charger in use) are never offered other commands.

**Authority.** Every option names the policy action it uses, and the authority layer gates it: levels 1 and 2 are taken (`tow`, level 2 in the default policy, gets its `notify`), higher levels only with an approval in hand. A donor for cannibalizing must be disabled and redundant: every capability it has, another working robot also has. When parts from a donor would beat every allowed option and are worth it by the level-3 rule, ArcadiaOS asks Earth and holds the robot for the answer; see [Authority and Earth](#authority-and-earth). A donor is held only while the robot it is meant for still needs the parts: if that robot comes back another way, the donor is a robot to recover again.

## Authority and Earth

[`authority`](../src/authority.rs) keeps the books; the coordinator routes every action through it.

**The policy in effect** is the scenario's, replaced by each `policy_update` the moment it arrives. Every action has a level under it:

| Level | What ArcadiaOS does |
|---|---|
| 1 | Takes the action. |
| 2 | Takes it, and sends a `notify` listing the command ids in the same decision: one notify per action per decision, so none is ever late and the downlink carries only what policy asks for. |
| 3 | Asks with an `approval_request` carrying a `decide_by_t` and a `fallback` from the level-3 rule below, then acts on `approve`, or, once the deadline has passed with no answer, on the fallback. The command cites the request as its `approval_id`. |
| 4 | Asks, and acts only on `approve`. Never autonomously, even in a blackout. |

Approvals are scoped to their purpose: an approval to strip one donor for one robot is used only for that, although the simulator would accept it for any `cannibalize`.

**Robot commands.** In the default policy every command is level 1 except `tow` (2) and `cannibalize` (3). If a policy puts a routine command (driving, scanning, digging, charging, …) at level 3 or 4, ArcadiaOS stops issuing it and asks Earth for a standing approval for the rest of that policy version, with low stakes (proceed on the fallback at level 3).

**Coordinator-level actions** cannot be enforced by the simulator, but go through the same levels:

- `replan`: re-solving the capacity plan because the set of working robots changed (a robot disabled, back, or lost). Notified at level 2; at levels 3 and 4 the old plan stands until Earth agrees.
- `reassign_task`: a task released by a robot that was disabled during it, offered to the others. Notified at level 2; at levels 3 and 4 the task is held for its robot until Earth agrees.
- `commit_energy_reserve`: station charging that draws on the bottom quarter of the site bank (`bank_floor_frac`) while the bank is that low. At level 2 it is notified once per episode; at levels 3 and 4 such charging waits for Earth's approval (charging the current supply can cover still goes ahead, and so does a swap of slots, see [Energy policy](#energy-policy)).
- `abandon_section`: ArcadiaOS never abandons a section.

### The level-3 fallback rule

The outline names this the core research problem: weighing the cost of waiting against the cost of being wrong. ArcadiaOS prices both in seconds of crew time:

```text
expected = time until the link is up + 2 × one-way delay + Earth's response time
           + the wait for a pass, on a link that works in pass windows
wait     = min(margin × expected, max_wait_s)  if expected ≤ max_wait_s,  else 0
net      = benefit − wait × wait_cost
ask        only if net > 0
fallback = proceed if net > risk, else abort
```

- **Waiting is worth it only if an answer can come in time.** The expected answer time uses the latest `comms` report: the one-way delay, and when the link is down, `expected_restore_t` if the site knows it (a conjunction), else never (an outage). If Earth cannot answer within the policy's `max_wait_s`, ArcadiaOS does not wait pointlessly: the request goes out with `decide_by_t` now, and the fallback decides at the next decision.
- **Pass windows.** On a link that is up only in passes, the answer also has to find a pass. If it would be back before the window in progress closes, nothing is added. If it would be ready during the gap that follows, it arrives when the next pass opens. Otherwise about half a gap is added. The gap is the mean of those the link has shown so far.
- **A request that changes nothing is not sent**: no time to wait and fallback abort.
- **For cannibalizing**, a robot is worth the time the build would lose without it. The rest of the build is planned four ways with the capacity plan, held to the plant's limit: with the crew as it is, with the robot back as well, with the robot in the donor's place, and with both gone.
  - `wait_cost` is the share of the build's pace lost while the robot is down: 0 for one sinterer of ten on a short plant, near 1 for a crew's only compactor.
  - `benefit` is the build time saved by fitting the parts now, against the slow way back (a tow to a depot and a service, a field repair), or against never having the robot if there is none. The slow way counts even when the hands for it are busy at this moment.
  - `risk` is what the build loses with the donor gone and the robot still down, and at least `cannibalize_risk_s`. A donor that is down but has its own way back counts as a robot the crew has.
  - Earth is not asked the same thing twice. An approval that still stands is used again only if the parts are worth it by the same figures.
  - At level 4 only an approval counts, so ArcadiaOS asks only when an answer can come within `max_wait_s`, and otherwise takes the best allowed option.
- **Routine actions** at level 3 have no risk to speak of, so their fallback is proceed.

| Parameter | Value | Meaning |
|---|---|---|
| `earth_response_s` | 1200 s | Mission control's typical response time: what the simulator sends, or this. Catalog 1.1 sends four hours. |
| `answer_margin` | 1.5 | Waiting stretches to 1.5 × the expected answer time, within `max_wait_s`. |
| `cannibalize_risk_s` | 21,600 s | The least a stripped donor is priced at: six hours of crew time. |
| `no_alternative_s` | 88,775 s | Stands in for the time a run has left when a scenario gives no time limit: a sol. |
| `routine_benefit_s` | 14,400 s | What a standing approval of a routine action is worth. |
| `assumed_delay_s` | 720 s | One-way delay before the first `comms` report. |

On catalog 1.0, at the default delay of 720 s an answer is expected in 2640 s, within the default policy's hour, so ArcadiaOS waits up to the hour. In its `conjunction` variant the delay is near 1440 s, an answer would take over an hour, and the rule decides at once even while the link is up.

On catalog 1.1 Earth takes about four hours, the link is down for about 21 hours of every sol, and the policy allows a wait of one sol. An answer usually has to wait out a gap, so most questions would be answered too late and the rule decides at once. Over seeds 1 to 50 of all 18 scenarios ArcadiaOS strips no robot: where a depot can bring a robot back in a few hours, parts are not worth a donor.

### Earth messages, reports and blackouts

- **`goal`** creates the plan; **`policy_update`** replaces the policy in effect when it arrives (the reference simulator's trust script loosens `tow`, `replan` and `reassign_task` to level 1 after two incident-free sols, and tightens `cannibalize` to level 4 after a robot is lost); **`approve`** and **`veto`** settle requests, and after a veto ArcadiaOS takes the best allowed option instead; **`reprioritize`** is recorded (there is one goal, so nothing else changes).
- **Status reports** go out with the plan at the start, about once a sol (`status_period_s`), and after major events (a robot lost, a policy update), with the pad's progress and the state of the crew.
- **Blackouts and outages** do not stall the crew: nothing in the default policy waits on Earth, level-3 requests go straight to the fallback rule, level-2 notifies are sent as usual (the link stores and forwards them), and periodic status reports are held while the link is down and caught up with one report when it returns.

## Coverage

[`coverage`](../src/coverage.rs) works out which cells can hear the site: within the base station's range, or within the range of a relay ArcadiaOS has holding at its position that is itself covered, transitively. Each robot's snapshot says whether the site can hear it right now.

- **Robots out of contact are never commanded.** Their snapshots are stale (`telemetry_t` is when contact was lost), so they are neither free, nor helpers, nor recovery targets; their jobs stay in flight, and their events, delivered late with their original times, settle those jobs when they return. A rejection `out_of_coverage` backs the robot off.
- **Work is kept inside coverage.**
  - A scan whose entry cell (the area's cell nearest the robot) is out of coverage is grown a few rows or columns toward coverage, so the robot scans from a covered cell.
  - Stockpile sites are chosen inside the base station's coverage when there are enough such cells, so loading never takes a hauler out of contact.
  - A berm cell outside coverage is built from a **borrow cell**: the nearest covered cell within side-cast reach (not pad, berm or infrastructure). Digs there cast their spoil straight onto the berm cell, deep enough to cover its need even with an empty payload, down to `berm_borrow_max_depth_m`; a dug-out borrow cell hands the berm back to hauling.
- **Work that must leave coverage is costed.** A bid ending out of coverage carries the lost-link wait (`lost_link_timeout_s`, after which the simulator drives an idle robot back) in its duration and its score, so covered work wins.
- **Relays.** When ready work (or a robot out of contact well past its expected return, `stranded_margin_s`) needs coverage the base station cannot give, ArcadiaOS stations a relay-capable free robot at the covered cell that serves the most of it with the shortest drive, if the robot time saved is at least `relay_benefit_ratio` times what the relay robot gives up (its utilisation times the time it holds). It stands the relay down when nothing needs it, or when the relay robot runs low. The relay draws `relay_radio_w` on top of idle power.

| Parameter | Value | Meaning |
|---|---|---|
| `lost_link_timeout_s` | 1800 s | When the simulator drives an idle robot out of coverage back (interface assumption). |
| `relay_radio_w` | 25 W | A holding relay's radio draw (interface assumption). |
| `berm_borrow_max_depth_m` | 1.5 m | Deepest a borrow cell is dug. |
| `relay_benefit_ratio` | 1.5 | Saving needed per second a relay costs. |
| `stranded_margin_s` | 1800 s | Out of contact this long past its expected return: stranded. |

On ArcadiaBench the base station covers the pad but not the berm. Building the berm by hauling onto it and scanning it from its own row cost the Small crew's scout, hauler and excavator about 18 robot-hours a run out of contact, waiting for lost-link returns. So the berm is built from the row of borrow cells just south of it, and berm scans are entered from that row: no robot leaves coverage, and the relay is never needed.

## Health and predictive maintenance

[`health`](../src/health.rs) infers wear, which is never reported. No message carries a site's wear rates either, so they are read from what the robots show, not assumed per catalog:

- **Wheels and drive motor.** Wheel slip and motor current are smoothed per robot: an exponentially weighted level, plus a trend per hour fitted between anchors at least ten minutes apart. Wear is the level above the robot's own first readings, net of a known fault's offset.
- **Joints and sensors.** Dust coverage above the robot's first readings, shared between the two.
- **Tool.** The energy the robot's tool work draws over the estimate: a moving average of actual over planned energy, for steps of at least 20 Wh. What is left past a fully worn tool is the battery's.
- **Growth.** Per component, the wear a robot has gained per exposed hour since its last maintenance, once it has been exposed for two hours. Before that, the crew's average. Before any robot has shown any, nominal rates scaled by the site's observed wear rate.

A field repair cuts the estimate by the repair fraction the simulator states; a depot service resets it, with the robot's smoothed telemetry and its calibration.

**The rule.** Failures follow an assumed hazard of `k · w³` per component per exposed hour, with `k` scaled by the observed wear rate. For a robot with `H` planned hours of work left, maintenance pays when

```text
pays_h  = wear removed / growth × (1 + kept) / (2 × (1 − kept))
benefit = Δ(expected faults over the next 4 h) × fault cost × weight
        + degraded-fault slowdown removed × H × weight
        + wear slowdown removed × min(H, pays_h) × weight
benefit ≥ ratio × (downtime + 300 s overhead)   and   benefit ≥ 600 s
```

- `weight` is the robot's utilisation in the capacity plan, at least 0.2. A bottleneck's lost hour costs the whole crew an hour.
- The wear slowdown is the extra time the estimated wear costs the robot's mix of driving, work and scanning (each effect assumed linear in wear), plus a third of the extra energy for the charging it costs.
- **`pays_h`: maintenance is counted for as long as it pays.** Wear keeps growing, and later maintenance would take the same wear off in its turn. For a robot maintained whenever its wear reaches a level, keeping a fraction `kept` at each stop, the cost per hour is least where the slowdown removed, held for `pays_h`, equals the cost of the stop. Counting the gain over all of `H` made every hour of a build of weeks look like an emergency: about 600 preventive repairs a run on catalog 1.1.
- Risk is projected only four hours ahead, because maintenance can always be done later.
- `ratio` is 1 at a **natural break** and 2 when the stop interrupts work. A natural break is a robot with nothing to do, blocked on energy, or about to charge.
- Of a field repair and a depot service, the one that returns more per second of downtime is chosen. A repair halves wear and clears degraded faults. A service resets wear but costs hours, so it wins only when no repairer exists or wear is extreme.

Late in the run `H` is small, so maintenance stops by itself. The fixed overhead models what the simulator does not charge: stopping work, waiting for the repairer, and its trip back. On catalog 1.1 a Medium crew makes about 150 to 180 preventive repairs over a build of 25 sols, two to three minutes each, and two to six depot services.

## Energy: nights and the site grid

- **Bank forecast.** [`power`](../src/power.rs) steps the site bank forward from the latest `power` report. It uses the scenario's power system (fission, plus solar on the half-sine clear-sky curve scaled by the dust transmittance last measured in daylight), the essential load, and the station charging ArcadiaOS has scheduled.
- **Optional charging waits.** Opportunistic top-ups, tank refills and parking charges are held back while the forecast says they would push the bank below a quarter of its capacity before the next sunrise. Charging that work needs always proceeds; an empty bank only slows it, and the energy policy plans for that.
- **Surplus windows.** While the bank is nearly full and the sun is up, idle robots top up: energy that would otherwise be curtailed.
- **Station slots.** Optional charges leave a slot free for working robots. A robot that needs a slot for work cuts short an optional session holding the last one.
- **Nights.** Robot heaters run while the air is colder than a threshold, which the simulator sends, and add to idle drain. When that will be is forecast as a window of the sol. The window starts as an assumption, deliberately wider than the reference simulator's, and a temperature seen on the wrong side of the threshold moves its nearer edge: the air temperature in a `weather` report, or a robot whose own reading is well under the threshold. A robot with no work left keeps enough charge to idle for twelve hours with the heater, and still reach a charger; below that it parks charged at a station.
- **Wake-ups.** Whatever happens to the crew arrives as an event and brings a decision by itself. The one thing that does not is an idle robot's battery running down. So while some robots work and others idle, ArcadiaOS asks to be woken when the first idle robot would be half-way to needing to park and charge, at its idle draw with the heater on: no sooner than 15 minutes, no later than two hours. With nothing in flight at all, or a robot waiting to be recovered, it wakes every 15 minutes. A catalog 1.1 build of 49 sols takes about 3,700 decisions; with a wake-up every 15 minutes whenever a robot idled it took 7,400.
- **Mobile charger to the field.** When a robot needs a charge and a free mobile charger driving over costs less than the robot's own best trip and return (counting the charger's time at its utilisation), the charger comes to it. Slow robots far from a busy or weak station benefit most.
- **Heavy work.** Charge targets cover each robot's remaining share of the work, so energy-hungry work such as sintering runs between full charges without topping up mid-sequence.

## Executor

Commands get deterministic ids (`os-000001`, …). The executor tracks each one from issue through `command_accepted` to `command_completed`, `command_failed` or `command_rejected`, and hands the outcome back with the job it belonged to.

| Outcome | Response |
|---|---|
| Completed | Apply the modelled effect to the world model and the material ledger. |
| Rejected `invalid_target` / failed `blocked` | Mark the cell stale (rescan before more work); back off that task on that robot. Refused grades tighten the cell's window. A haul that found nothing to load stops counting on that pile. |
| Rejected `missing_capability` | Disable the capability for that robot and re-plan roles. |
| Rejected `busy`, `robot_disabled`, `out_of_coverage` | Back off the robot briefly. |
| Rejected `approval_required`, `vetoed` | Back off the task; the authority layer means this does not happen. |
| Rejected `unknown_robot` | Drop the robot from planning. |
| Failed `insufficient_energy` | Back off; the energy policy prevents this in practice. |
| Failed `cancelled` | Expected after a cancellation; nothing to do. |
| Failed `fault`, `stuck` | Release the task without backing it off; recovery takes over the robot. |
| Failed `target_lost`, `out_of_coverage` | Back off and replan. |
| Repair, tow, service completed | Cut or reset the health estimate; the robot's next recovery step (if any) follows. |
| Repair, tow, service failed or refused | Back off the helper briefly; recovery replans. |
| Three rejections in a row | Rest the robot briefly, whatever the reasons. |

ArcadiaOS never issues a command that would complete instantly, such as a move to the robot's own cell or a charge to its current level. A guard stops issuing and waits after many decisions at one sim time, and `wake_at` covers back-offs and idle periods. Together these mean the run always either makes progress or waits for a wake-up.

## Diagnostics

`ARCADIAOS_LOG=info` writes plan summaries, the capacity plan with each robot's roles, charges, failures, rejections and recheck rounds. `debug` adds every command, completion and cancellation. Lines are stamped with sim time and sol.

## Testing

- **Unit tests next to each module:** geometry, site knowledge, registry and performance factors, simplex, capacity plan, planner (including berm borrow cells), material ledger, energy, allocator (including covered scan entries, costed stranding and feeding steps), executor, health (smoothing, wear, calibration, the maintenance rule), power (forecast, deferral, surplus, cold window), recovery (every step, donors and the authority hooks), authority (the level-3 rule, approvals, fallbacks and vetoes, notifies, status reports) and coverage (transitive relays, scan areas).
- **Coordinator tests:** tow to the depot then service in place, charge in place at a station, a mobile charger for an offline robot, repair of a stuck and failed robot, parking charged before the night, a mobile charger driving to a slow robot, lost robots never commanded, a level-2 tow notified in the same decision, a policy update applied on arrival, cannibalizing asked about and done on approval (and not on a veto), the fallback deciding at once in a blackout (and nothing done at level 4), robots out of contact never commanded, and a relay stationed for work beyond coverage.
- **`tests/crews.rs`:** synthetic scenarios on a small deterministic simulator written from the interface semantics. It covers crews of 3, 4, 5, 10 and 20 robots, generalists, mixed and overlapping capability sets, several stations, fifth-size batteries and a crew with no hauler. A mobile charger beats a weak, distant station, and a robot stranded too far from any charger is rescued by one. It also checks determinism and the per-decision time. The simulator's world is a parameter: one crew builds in a world like catalog 1.1 (4 cm of settlement, errors on graded, settled and scanned heights, sinterers that take seven hours and 37 kWh a cell, constants in `hello`) and has to sinter no cell twice.
- **`tests/robustness.rs`:** hostile rejections, malformed but valid goals, unknown robots and commands, no stations and immobile robots.
- **Crew design:** unit tests of the designs read from a scenario, the limits, the plant's limit on sinterers, the value of a spare, the scenario file and the arguments.
- **`tests/session.rs`:** the real binary over stdio. It covers the handshake, version errors, planning once the goal arrives, back-off after a rejection, and silence by default.
- **`tests/bench.rs`:** the real binary under ArcadiaBench, when `ARCADIABENCH` is set.
  - Catalog 1.0, `nominal` and `conjunction` variants: seeds 1–3 of each must finish `goals_complete` with no robot lost, no policy violation, no `approval_required` or `out_of_coverage` rejection and at least one status report (metrics are read from `run_end`), and the same seed twice must give byte-identical logs.
  - Catalog 1.1: one build on each of Small, Medium and Large must finish sooner than the greedy baseline's mean, with no robot lost, no policy violation and fewer than 5,000 decisions.
  - The fleet design track: `arcadiaos design-crew` designs a crew from `arcadiabench scenario --goal`, `arcadiabench crew` accepts it and refuses it with two more sinterers, and ArcadiaOS builds the pad with it in under 20 sols.

## Results

Two published sets, one for each of ArcadiaBench's catalogs. They are not comparable: a build on catalog 1.1 takes weeks, and on catalog 1.0 hours.

### Catalog 1.1

ArcadiaBench 1.1's default catalog makes the build take weeks: seven hours and 37 kWh to sinter a square metre, 4 cm of settlement, wear and faults that build up, a plant that the Large crew outgrows, and an Earth reachable in short passes. ArcadiaOS 1.0's rules timed out on it. ArcadiaBench 1.1 benchmarks ArcadiaOS 1.1 and its three baseline coordinators on every preset and variant, seeds 1–50, in release; its [`results/v1.1/RESULTS.md`](https://github.com/Gabe-Soler/arcadiabench/blob/v1.1.0/results/v1.1/RESULTS.md) has every scorecard. Headline (success rate × mean speed), against the greedy baseline:

| Headline | Small | Medium | Large |
|---|---|---|---|
| ArcadiaOS, `nominal` | **0.764** (49.1 sols) | **0.764** (24.6) | **0.692** (16.3) |
| greedy baseline, `nominal` | 0.690 (54.7) | 0.683 (27.7) | 0.627 (18.1) |
| ArcadiaOS, `cascading_faults` | **0.722** | **0.726** | **0.664** |
| greedy baseline, `cascading_faults` | 0.630 | 0.654 | 0.599 |
| ArcadiaOS, `solar_only` | **0.761** | **0.708** | **0.496** |
| greedy baseline, `solar_only` | 0.676 | 0.649 | 0.450 |

- ArcadiaOS finished all 900 runs with no policy violation and no robot lost, and has the higher headline in all 18 scenarios, by 9 to 15%. Greedy finished 899.
- It takes about 3,500 decisions a run, against greedy's 3,000.
- On the nominal build it finishes the pad 11% faster than greedy, averaged over the presets. It asks Earth about once a run on Large, before it charges from the site bank's reserve; greedy never asks.
- Suite resilience is 0.974, against greedy's 0.962.
- On the fleet design track the crew it designs scores 0.600 over the six variants; greedy with the same crew scores 0.546 ([Crew design](#crew-design)).
- The catalog does not tell everything apart: stress makes 1 run of 3,600 fail, the two-week conjunction costs under 1%, and the three baselines are within 5% of one another.
- **Where the time goes.** Sintering 400 cells takes 14.8 MWh, 96% of all the energy the robots use. On Small and Medium the sinterers set the pace. On Large, and with solar power only, the plant does: the crew draws all it generates, so the remaining differences between coordinators there are in the energy spent on anything other than sintering.

### Catalog 1.0

ArcadiaBench 1.0 benchmarks ArcadiaOS 1.0 and its three baseline coordinators on every preset and variant, seeds 1–50, in release; its [`results/v1.0/RESULTS.md`](https://github.com/Gabe-Soler/arcadiabench/blob/v1.0.0/results/v1.0/RESULTS.md) has every scorecard. Headline (success rate × mean speed), nominal variant:

| Coordinator | Small | Medium | Large |
|---|---|---|---|
| ArcadiaOS | **0.559** | **0.753** | **0.710** |
| greedy baseline | 0.501 | 0.681 | 0.585 |
| random baseline | 0.499 | 0.677 | 0.587 |
| first-come-first-served baseline | 0.385 | 0.419 | 0.362 |

- ArcadiaOS completed all 900 of its runs, as did every baseline, and has the best headline in all 18 scenarios: 10–21% above greedy's. Its mean nominal build takes 0.81 sols on Small, 0.15 on Medium and 0.079 on Large.
- In those 900 runs it issued 1.6 million commands and none was rejected. Its robots met 343 faults, it lost no robot and committed no policy violation.
- On the nominal build it finishes the pad 15% faster than greedy, averaged over the presets, and neither needs Earth there. Across the catalog it asked Earth twice, both to cannibalize a robot in Large `cascading_faults`.
- Suite resilience is 0.975, against greedy's 0.967. Greedy keeps slightly more of its own nominal headline on Medium (0.980 against 0.976) and Large (0.990 against 0.987): a fault costs both about the same time, and that is a larger share of ArcadiaOS's shorter build.
- **Where the time goes.** On Small the build is bound by the single compactor-sinterer, which needs about 26 kWh for the pad, three times its battery, so about six hours of a 0.81-sol build go on charging. On Medium and Large it is the compactor-sinterers' driving between cells, which the feeding-step rule in [Dispatch](#dispatch-sequential-auction) cuts: on seeds 1–20 it raised the Large nominal headline from 0.651 to 0.706 and Medium's from 0.736 to 0.750, and left Small, with one compactor-sinterer, unchanged.
- Decisions take a fraction of a millisecond: whole Large runs average under 0.14 ms a decision, simulator included. Runs on the same seed are byte-identical.

ArcadiaBench's [demo replays](https://github.com/Gabe-Soler/arcadiabench/blob/main/docs/demos.md) show ArcadiaOS through a nominal build, a dust storm, a conjunction blackout and cascading faults.

## Crew design

[`design`](../src/design.rs) answers a question that comes before a build: with a launch mass to spend, how many robots of each design should go? `arcadiaos design-crew` reads a scenario (the `hello` and the goal, as `arcadiabench scenario --goal` prints them) and a mass budget, and prints a crew file. It runs no session.

**The model** is the one ArcadiaOS builds by. For every crew within the limits (a number of robots and a mass; under a second in all for four designs and 4 to 20 robots):

1. **Plan the pad** from the site as seen from orbit, and split the work with the [capacity plan](#capacity-plan-linear-program). A crew that lacks a capability the pad needs is not a candidate.
2. **Hold it to the plant.** The build takes at least as long as the site needs to deliver its energy. Where the crew sets the pace instead, its time is raised by `design_crew_overhead`, 3%: what ArcadiaOS's own builds on catalog 1.1 take over their plans for repairs, faults, rechecks and waits for a charger (49.1 sols against 47.7 planned with three sinterers, 24.6 against 23.9 with six).
3. **Charge for outages.** Each robot is taken to be out for `design_outage_frac`, 1%, of the build, and its absence costs the build time of the crew without it, at most twice the crew's own. A crew whose only scout is out stands still; one with a second scout does not. This is worked out for the 200 quickest crews.
4. **Choose.** Among the crews within 0.5% of the least expected time, the lightest.

**Support roles.** The pad's work is not all a crew is for: a robot that fails has to be repaired, and one that runs flat in the field has to be charged where it stands. A crew keeps a robot for each of those when the designs offer one. Without this rule the model's favourite on ArcadiaBench had no hauler. It was the quickest crew when it finished, and it finished 27 runs of 60. In the run looked at, ten sinterers had emptied the site bank, and charging from its last quarter needs Earth's approval (`commit_energy_reserve`, level 4), which took 20 hours to come through the passes. Meanwhile the crew's only excavator, low on charge, was not plugged in, and ran flat. Nothing could charge it where it stood, and nothing could tow it: only a robot that hauls can tow, and it was the only one. It stayed offline for the other 99 sols.

**On ArcadiaBench's catalog 1.1** (budget 10 t; masses 90, 420, 300 and 900 kg) the plant feeds nine to ten compactor-sinterers, so the designer sends ten and spends what is left on two scouts, an excavator and a hauler. Measured over all six variants, seeds 1–10:

| Crew (scout, excavator, hauler, compactor-sinterer) | Mass | Nominal build | Mean headline | Runs finished |
|---|---|---|---|---|
| **2, 1, 1, 10: designed** (expected 16.2 sols) | 9.90 t | 16.1 sols | **0.603** | 60 of 60 |
| 2, 2, 2, 9 | 9.72 t | 16.6 | 0.579 | 60 |
| 2, 4, 3, 8: the Large preset's shape, cut to fit | 9.96 t | 18.4 | 0.526 | 60 |
| 2, 2, 2, 6: the Medium preset's crew | 7.02 t | 24.5 | 0.409 | 60 |
| 1, 1, 1, 3: the Small preset's crew | 3.51 t | 48.7 | 0.207 | 60 |
| 2, 1, 0, 10: no hauler, ArcadiaOS 1.1.0 | 9.60 t | 16.0 when it finishes | 0.271 | 27 |
| 2, 1, 0, 10: no hauler, ArcadiaOS 1.1.1 | 9.60 t | 16.4 when it finishes | 0.508 | 51 |

The headline here is against the track's one reference for every crew, so a crew with few sinterers scores low. The designer's neighbours with one or three scouts score the same within 0.001.

**What it does not know.** It designs for the one scenario it is given, so a crew for the nominal plant is not the best for `nuclear_heavy`, where power is plentiful and an eleventh sinterer would pay. The last two rows are a crew with one robot that nothing else can recover. ArcadiaOS 1.1.0 let that robot run flat while it waited for Earth. Since 1.1.1 it takes a slot from a robot that can spare it ([Energy policy](#energy-policy)), and the runs that still fail are those where it breaks down with a fault only a depot can clear. With a hauler in the crew, which can charge a robot in the field and tow one, all 60 runs of the same seeds finish.

## Extension points

- **Approvals.** New level-3 actions plug into `State::weigh_cannibalize` (its stakes) or `State::ask_earth` (generic), and are cited from `Authority::authorization`.
- **Coverage.** Relay placement is a heuristic over covered cells; a crew with several relays, or sites mostly out of coverage, could plan relay chains.
- **Distributed allocation.** The auction is CBAA-style, so sub-crews out of contact could bid locally with the same scoring.

## Tuning

All assumptions and knobs live in `Config` (`src/config.rs`). They cover:

- the grade window and fill and cut triggers, side-cast reach, berm margin and stockpile height;
- section size and verification batch;
- energy margins and factors, and the auction weights;
- back-off times;
- tow, service and repair assumptions;
- the health model (telemetry coefficients, nominal wear rates, the hazard, wear and degraded-fault effects);
- maintenance thresholds;
- measuring before sintering: the scan error assumed, the margin, how many standard errors decide, how often a cell is scanned, and when a crew counts as careful;
- the cold window, parking horizon, wake-up bounds and bank thresholds;
- Earth and authority: the response time, the answer margin, the risk and benefit prices of the level-3 rule, and the status period;
- coverage: the lost-link timeout, relay radio power, borrow depth, relay benefit ratio and stranding margin.

The grade window, the compaction settlement, the work floor, the rock density, the tow, service, repair and cannibalizing numbers, the heater's threshold and draw, the Earth response time, the lost-link timeout and the relay radio power are sent by a protocol 1.1 simulator, and ArcadiaOS uses what it is sent (`Config::with_constants`). Its own values for them are protocol 1.0's reference constants, used only when a `hello` carries none. No message carries a site's wear rates or its scan error. Wear and its growth are read from what the robots show (see [Health](#health-and-predictive-maintenance)); the nominal rates, from ArcadiaBench's `docs/simulator.md` for its catalog 1.0, are only the starting point before any robot has shown wear. The health model's coefficients (how much slip or current a unit of wear shows, how wear slows a robot) and the centimetre of scan error are still assumptions. The cold window starts deliberately wider than the reference simulator's. ArcadiaOS uses these numbers to rank options, and corrects energy and time estimates from what it measures. None is specific to a seed, a crew or a site.
