# IL model input spec

Current input and output of the gap scorer (`il_tools/il_model.py`, the planner's `LearnedGapScorer`). The model takes three groups of direct inputs plus two masks. The label is a training target, not an input.

## Frame

Candidate endpoints and scene-link endpoints come from the same scan points, so they share one frame: the scan frame, which the model treats as the robot frame. Candidates take position from the gap point's Cartesian coordinates, scene edges from range and scan-index angle. Both describe the same point; they have not been checked numerically against each other.

Velocities come from each gap point's Kalman-filter estimator (`gap_estimation/Estimator.h`). The estimator's velocity is relative to the robot (`rel_vel`). Ground velocity is that plus the robot's velocity (`ground_vel`). The GRU is not part of the planner.

Unknown velocity (no estimate) is 0 in both frames. There is no flag for it.

## Per candidate gap

One row per feasible gap. Every gap is treated the same way. No cursor or cone data is an input.

- `left_x`, `left_y`, `right_x`, `right_y`: the gap's two endpoints in robot frame
- `width`: distance between the endpoints
- `bearing_cos`, `bearing_sin`: the gap's bearing, from the midpoint of the endpoints
- `left_gvx`, `left_gvy`, `right_gvx`, `right_gvy`: ground velocity of each endpoint's scan edge

11 values in the model's `INPUT_GROUPS` default (`edges`, `gvel`); 22 in the full feature list, which includes the DynamicGap-derived and model-estimate fields the default does not use. `edge_vel_known` was removed.

## Per tick (context)

7 values, shared by all candidates:

- `vel_x`, `vel_y`, `vel_yaw`: robot velocity
- `goal_x`, `goal_y`: goal position
- `waypoint_x`, `waypoint_y`: local waypoint

## Scene links

One row per link, variable count per tick. Each edge is the source of one link: a gap link for an even edge (right point to its paired left point), an obstacle link for an odd edge (to the next edge). Each endpoint therefore appears in two links.

- `is_obstacle`: 1 for an obstacle link, 0 for a gap link
- `a_x`, `a_y`, `b_x`, `b_y`: the two endpoints
- `a_gvx`, `a_gvy`, `b_gvx`, `b_gvy`: their ground velocities
- `a_rvx`, `a_rvy`, `b_rvx`, `b_rvy`: their relative velocities

13 values. The scene includes all raw gaps, feasible or not.

Closing speed is not an input. It is not stored in the dataset. It is noted for a later test with and without it.

## Masks

- **Candidate mask:** the feasible gaps of the tick. Batches are padded to the largest tick, and the padded rows are masked.
- **Scene mask:** which link rows are real. Padding rows are masked out of attention.
- **STOP column:** the scored output has one extra column, STOP, after the padded candidates. It is always valid. Its position is the same for every tick, so it does not depend on how many gaps a tick has.

## Output and label

The output is one score per option: each candidate, then STOP. Softmax over the options, cross-entropy against the label.

- **Label:** the index of the operator's chosen gap in the tick's candidate list.
- **STOP label:** the STOP column (the last column of the padded row). Used when the operator had a live cursor and selected nothing (the planner stood still).

STOP is not an input token. Its score comes from the context encoding alone (`stop_head`, zero-initialised, so it starts at 0).

## Not model inputs

- `dg`, `dg_avail`: DynamicGap's cost term. Only passed to a residual model (`residual: True`). With `residual: False` (the default) the batch does not contain them.
- The cone: never an input. The operator's cone is not stored as data for the model.

## Dataset (`il_tools/il_dataset.py`)

- Each edge stores `rel_vel` and `ground_vel` (`edge_motion`). Unknown velocity is stored as `null`.
- Closing speed is not stored.
- STOP ticks are kept with `label = -1` when: source `SOURCE_NONE`, cursor live, outside the reset window, `selected_idx < 0`, planner status planned, and the observation has at least one feasible gap. They skip the cursor-distance and bearing thresholds, since there is no selected gap to measure them on.
- Counts: `stop_ticks` in the build summary.

Datasets built before this change have no stored frames and no STOP examples. The model computes both frames from `model_vel` for those.

## C++ runtime (`src/learned_selection/LearnedGapScorer.cpp`, `src/Planner.cpp`)

- Format version 3: relative velocities in scene links, no `edge_vel_known`, the STOP head (`stop`). Older exports are refused, since their feature lists differ.
- `choose()` returns -1 when STOP wins, with `stop` set. The planner holds still for STOP, as it does for no usable choice, without the warning.
- The STOP score is computed from the context even when no candidate is selectable.
- The STOP score is not recorded in the `ManualGapSample` message. Adding it needs a message change.

## Status

Done:
- Python: `edge_vel_known` removed; relative velocity in scene links; STOP option in the model, labels, and batching; `dg`/`dg_avail` only with residual; dataset frames and STOP labels; training, evaluation, and export (format 3).
- C++: the same features and STOP handling in `LearnedGapScorer` and the planner. Fixtures regenerated (`il_tools/il_scorer_fixtures`: `attention`, `attention_stop`, `always_stop`, `no_attention_subset`, `linear`). The planner test holds still on `always_stop`.
- Build: `il_overlay_ws` builds `dynamic_gap` and its test target.
- Tests: C++ `dynamic_gap_test` 57 pass. Python `il_tools` 91 run; the two `test_il_goal_cursor_collect` port tests fail as they did before (environment). The C++ parity test also passes on a model trained from the new dataset (`il_train` then `il_scorer_fixtures --model`).

Not done or open:
- Closing-speed test (with and without). Not built.
- Whether the STOP option helps: the model has not been compared against the old one on closed-loop runs.
- The shared datasets: `*_stopv2` versions of the four sets are built beside the originals. Existing datasets and models were not changed.
