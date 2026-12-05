# STRATEGY.MD — K1 Solo Striker Competition Plan

> Status: APPROVED by team lead (2026-12-05). Not yet committed/pushed.
> Codebase: K1_5v5_demo v1.7 (`K1_5v5_demo_extracted/K1_5v5_demo_1.7`)

## 1. Competition format

- Round-robin tournament. Every match: two **mixed teams** of 2 robots each (2v2).
- Each individual team contributes **1 robot**; mixed partners may come from different teams.
- **Ranking = cumulative goals scored by YOUR robot across all matches.**
- Therefore: your teammate is also your rival. Assists have zero value. Conceding has zero cost.
- Fully autonomous. No human control during matches.

## 2. Field & setup

- Field: **9 m × 6 m** (`kid_size` in the demo config — NOT the current `robo_league` setting).
- Goal width 2.6 m, center circle radius 0.75 m, penalty spot 1.5 m (demo `FD_KIDSIZE`).
- 2 robots per side. Opponent side fields a **goalkeeper** (confirmed). Our side: our robot
  (striker) + teammate robot of unknown reliability — treated as absent.

## 3. Kickoff flow (from demo code, verified)

- **INITIAL**: robots wait outside the field at their own goal line.
- **READY**: robots walk in (`GoToReadyPosition`). Striker rank 0 target = own-half edge of
  the center circle (0.75 m behind the ball when we kick off, 1.5 m when opponent kicks off).
  Second striker flanks at (−0.75, −1.5). Keeper: own goal line.
- **SET**: frozen at these spots. **PLAY**: match live.
- Striker slot is decided by `player_id` ordering (player_id 1 = primary striker), NOT by comms.
- A goal may be scored by anyone taking the kickoff afterward — we always contest the ball
  the moment it is live.

## 4. The strategy: "Greedy Solo Striker"

**S1 — Possession is the only currency.** Every behavior must touch the ball or improve the
next touch. Never defend for defense's sake; a block is only useful if it lands at our feet.

**S2 — First-strike kickoff goal (≤ ~2 s from PLAY to shot).** Our SET spot is already
0.75–1.5 m from the ball. On PLAY: dash → contact → max-power shot. No soft kickoff, no
alignment loop. From ~4 m the ball beats the keeper's reaction window (videos show rivals
spending 6+ seconds aligning — that window is ours).

**S3 — Kickoff steal.** When we are not the kicking side, hold the 0.75 m circle-edge spot
during SET (instead of the demo's 1.5 m), and at the first live touch dash to the ball.
Whoever is officially kicking off, we contest the second it's live.

**S4 — Never pass, never cross. Every touch ends in a shot.** The demo's `cross` kick type
and `assist` decision are removed for our striker.

**S5 — Keeper-aware shot selection.** Aim at the wider gap between the detected keeper and
the nearest post. Inside the first-strike window: shoot immediately. After the window:
close to ≤ ~3.5–4 m, or drag the keeper laterally, before shooting. Never shoot a long
straight ball at a keeper who is already set (video A ending).

**S6 — Pre-aligned striking position.** Approach the point 0.15–0.2 m *behind* the ball on
the ball→goal line, not the ball itself. First contact equals a shot, with no adjust loop.
This also cuts balls off before they roll into corners (video B's opening error).

**S7 — Fall avoidance is a scoring strategy.** Straight-line sprints, gentle curves, no
sharp pivots near the ball, no body-first 50/50 contests. Videos B/C: falls = match stoppage
= possession gone. Speed caps only inside the final ~0.5 m of approach.

**S8 — Follow your shot.** Zero idle time after any kick: immediate re-chase; rebounds
belong to the closest robot, which is us by definition. Post-kick cooldowns minimized.

**S9 — Body-on-line steals.** When any rival (opponent or teammate) is about to kick, stand
on the ball→their-target line — strictly as ball recovery, never as defense.

**S10 — Fallback kicker.** If the RL visual-kick does not engage after N failed attempts,
the same decision cycle falls back to the RL kick API (api 100011/100012, currently dead
code) or push-kick, so we never lose a 50/50 ball to a dead skill.

**S11 — Solo mode.** Team communication disabled (`disable_com`), self-lead forced, teammate
treated as just another rival. GameController link untouched (referee data only).

## 5. Mapping to the codebase (summary; detailed plan kept in the change proposal)

| Strategy | Mechanism | Type |
|---|---|---|
| Field 9×6 | `game.field_type: kid_size` + geometry audit (no-op gates like `length/2 − 14.3`) | config + tiny edits |
| S2 | `soft_kickoff: false`, `power_shoot.use_for_kickoff: true`, relax kick gates during our kickoff window | config + small edit |
| S3 | `GoToReadyPosition`: use circle-edge spot in both kickoff cases | 1-line edit |
| S4 | `CalcKickDir`: always `shoot`; `StrikerDecide`: assist/cross paths off | small edit |
| S5 | `CalcKickDir`: keeper-gap aiming from vision robots | ~20-line edit |
| S6/S7 | chase/adjust speed & approach tuning | config |
| S8 | shorten post-kick cooldowns | config/small edit |
| S9/S3 | line-intercept positioning helper (shared with block design in notes) | ~40-line node |
| S10 | wire `kickBall`/`fancyKickBall` fallback | ~30 lines, phase 2 |
| S11 | `disable_com:=true`, force self-lead | launch flag + ~5 lines |

All changes are config-level or small node edits — no new perception, no heavy compute:
lightweight by construction for the K1's onboard processor.

## 6. Validation: demo simulator

2D kinematic simulator (laptop/WSL, ROS 2 Humble) that runs the REAL unmodified brain node:
- Publishes `/booster_vision/detection` (noisy ground truth), `/odometer_state`, `/low_state`,
  `/head_pose`, recovery state; subscribes `LocoApiTopicReq` + `/kick_ball`.
- Unicycle robot model, ball physics with friction/kick impulses, walls, goal + out detection.
- GameController emulation: INITIAL→READY→SET→PLAY cycles, kickoffs (3-robot lineup walk-in
  reproduced), goals, restarts.
- 2v2 mixed teams: our robot = real brain; other three = scripted chase-and-shoot agents.
- **Per-robot score tracking** (individual, regardless of team) printed live + CSV export;
  faster-than-real-time batch runs for round-robin statistics.

## 7. Robot-day validation checklist

1. Does api 2038 (visual kick) physically kick? kV1 vs kV2. → decides S10 priority.
2. Camera blind zone at close range with the session head pitch.
3. Confirm GameController protocol version + our `team_id`/`player_id` registration
   (player_id 1 preferred → primary striker slot).
4. Baselines: topic rates, 5-min healthy brain.log, `df -h` (vision save_data grows disk).

## 8. Risks

- Visual-kick reliability unproven on our robot (mitigation: S10, robot-day check 1).
- Close-range vision blind zone (mitigation: tune reject ranges, head pitch).
- Teammate/opponent robots falling in our path (mitigation: S7, S9 positioning).
- Rule details (kickoff circle entry, keeper interference) — confirm with organizers.
