---
title: Performance and code quality
sidebar_label: Performance and quality
---

Use the quality runner to collect repository checks, then use a separate timing
run to investigate expensive operations. Keep the workload, source revision,
correctness checks, and execution environment with every result. The tools in
`tools/quality/`, `tools/performance/`, and `benchmarks/` are contributor tools;
they are separate from ModSim's installed runtime APIs.

## Install the investigation tools

From the repository root, install the locked development, quality, and
performance dependencies:

```bash
uv sync --locked --extra dev --extra mujoco --group quality --group perf --python 3.12
```

Add `--group docs` to that command when also building the manual. The `quality`
group supplies Radon; `perf` supplies ASV, plotting, process measurements,
py-spy, and Memray tools on supported platforms. Memray and pytest-memray are
limited by their platform markers in `pyproject.toml`. These groups do not add
profilers to the package's runtime requirements. Native Isaac Sim still needs
its [separate interpreter and engine installation](isaacsim-backend.md).

GUI work needs a desktop display or Xvfb. Use `QT_QPA_PLATFORM=offscreen` for
headless Qt widget investigations; it does not provide a native simulator
viewer or exercise a real window system.

## Collect quality evidence

Run all four quality checks and retain their original outputs:

```bash
uv run --no-sync python tools/quality/run.py --output-dir artifacts/quality-final
```

Select a smaller investigation explicitly when iterating:

```bash
uv run --no-sync python tools/quality/run.py \
  --checks lint types complexity --output-dir artifacts/quality-static
uv run --no-sync python tools/quality/run.py \
  --checks coverage --tests tests/test_core_performance.py tests/test_runtime_presenter.py \
  --output-dir artifacts/quality-focused
```

`--checks` accepts `lint`, `types`, `tests`, `coverage`, and `complexity`. With no
selection, the runner executes lint, types, coverage, and complexity. `--timeout-s` limits each check
command. `--exclude-mujoco` also excludes tests marked `mujoco`; record that
reduced scope when sharing a result. Native tests marked `isaacsim` are always
excluded from this runner. Ordinary Isaac adapter tests using mocks can run;
their coverage is not native Isaac or GPU validation.

Use `tests` for a full run without coverage instrumentation, for example when
checking a native/GUI lifetime issue without tracing overhead:

```bash
uv run --no-sync python tools/quality/run.py --checks tests \
  --output-dir artifacts/quality-tests
```

This still records JUnit, command logs, test selection, source fingerprints,
and failure status. It does not produce coverage percentages. Selecting both
`tests` and `coverage` executes one instrumented pytest run.

| Check | Evidence and interpretation |
| --- | --- |
| Lint | Ruff lint and format checks; violations fail the run. |
| Types | Core, Studio, MuJoCo, and quality-tool Pyright checks; errors fail the run. |
| Tests | Uninstrumented pytest with JUnit and logs; failures remain failures and no coverage is inferred. |
| Coverage | Pytest, branch coverage across all four Python packages, coverage JSON/XML, JUnit, and package summaries. Unexecuted source files stay visible. |
| Complexity | Radon raw metrics, cyclomatic complexity, and maintainability; ranked hotspots are advisory. Tool and parser failures fail the run. |
| Performance patterns | The complexity pass also saves advisory Ruff `PERF` findings without applying fixes. A source pattern does not establish a measured bottleneck. |

Read `report.md` beside `report.json` and each command's stdout/stderr logs.
The source fingerprints identify whether Python/configuration changed during a
run. A changed-source run retains its test outcomes and raw coverage, but its
line mappings may be stale; the review index withholds those percentages.
Use a separate focused run against frozen source to validate a correction.
Check the selected tests, marker expression, tool versions, coverage totals,
and return codes before quoting a percentage or a pass. A focused report
describes only its selected tests. Reusing an output directory replaces its
report; use separate directories when retaining a baseline.

The [Quality evidence workflow](https://github.com/modlab-upenn/ModSim/actions/workflows/quality.yml)
runs the same runner, puts its summary in the Actions job, and uploads logs,
JUnit, coverage, and complexity reports as a downloadable artifact even after
a check failure. Its ordinary test scope excludes native Isaac Sim. CI quality
artifacts currently have a 14-day retention period.

## Measure timing before profiling

Run timing without coverage, tracing, or a profiler. Avoid another benchmark,
full test suite, simulator, or build competing for the same CPU/GPU while
comparing results. Match Python and dependency versions, hardware, thread
settings, scenario, timestep, publication rate, and rendering mode. Keep
startup/compilation measurements separate from warmed stepping and display
updates.

```bash
uv run --no-sync python tools/performance/run.py bench \
  --workloads event-window event-count metrics presenter \
  --sizes 100 1000 10000 --repeats 9 --target-ms 20 \
  --output-dir artifacts/performance/after
```

The harness warms and validates each fixture, calibrates batches, then reports
median and individual batch-average samples. Fixture construction and
validation stay outside the measured operation; garbage collection remains
enabled. The report records the imported source path and hash, Git revision
and dirty state, interpreter, platform, and package versions. Dirty-checkout
measurements are useful when their actual source fingerprint is retained;
they are not measurements of the clean commit named by `HEAD` alone.

Place `--output-dir` **after the subcommand**, as in the examples. Each run
writes a JSON report and a local `index.html`; benchmarks also write
`scaling.svg`. With no explicit directory, the harness chooses a UTC timestamp
under `artifacts/performance/`. Use a fresh directory: the harness refuses to
overwrite an existing result report so earlier evidence remains reviewable.
Keep the raw samples with the chart. Observed scaling is
evidence about the chosen inputs, rather than a proof of worst-case Big-O or
per-frame tail latency.

Treat these dimensions independently:

| Dimension | Relevant fixtures | What changes |
| --- | --- | --- |
| Retained history, `H` | `event-window`, `event-count`, `metrics`, `presenter` | History grows while returned deltas or module counts stay fixed. |
| Module count, `n` | `assemblies`, `state`, `protocol` | Disconnected components, connector refresh, or complete transport payload grows. |
| Connector count and density | `broadphase-sparse`, `broadphase-dense` | Bounded cell occupancy versus every connector occupying one cell. |
| Assignment size | `assignment` | A square cost matrix grows; the supplied easy fixture does not establish Hungarian worst-case behavior. |
| Prediction length | `reservation` | The path grows while eight queries remain in its final segment. Immutable path-index construction happens outside timing. |
| Clearance query size | `routing-sweep`, `routing-blocked` | Static obstacles grow around three members: a fixed clear sweep versus rejection at the first obstacle. Query preparation is included. |
| Resource lifecycles | `session-cycle`, `gui-cycle` | Create, use, and destroy a session or event widget repeatedly. `gui-cycle` size is not a module-count dimension. |

Run dense broad-phase and assignment cases at suitable smaller sizes:

```bash
uv run --no-sync python tools/performance/run.py bench \
  --workloads broadphase-sparse broadphase-dense assignment --sizes 10 50 100 \
  --output-dir artifacts/performance/density
```

Dense candidate output can contain `n(n-1)/2` pairs. Complete frame encoding
must visit the payload, deterministic ordering can require sorting, and the
assignment algorithm has cubic worst-case work. Do not promise universal
logarithmic behavior or remove required results to improve a graph.

Measure transport and routing independently:

```bash
uv run --no-sync python tools/performance/run.py bench \
  --workloads protocol reservation routing-sweep routing-blocked --sizes 10 100 1000 \
  --repeats 9 --target-ms 20 --output-dir artifacts/performance/routing-and-transport
```

A reservation lazily indexes its immutable interval endpoints on first use.
The benchmark's correctness warmup builds that index before timing. Monotone paths
use binary search; arbitrary endpoint order retains the original first-matching
interval scan. This improves a lookup, rather than making an entire planner
logarithmic. Swept clearance lazily prepares only the examined obstacle prefix
and its departure allowances for one query or route, and shares reservation
occupancy across moving members at each sample. A first-obstacle rejection
does not prepare the unvisited remainder. It retains the four separating axes, touching rules, sampling,
axle interpolation, and escape policy. Query-owned geometry is released with
the query; it is not a global cache of mutable runtime state.

Runtime frame decoding dispatches a declared model-view type to its concrete
validator. This avoids validating the same graph against both topology and
lattice schemas. Both concrete schemas, frame source/cursor checks, and strict
field validation still run. Omitted or malformed view tags retain the original
union fallback, and version-3 telemetry still passes through its explicit unit
migration. A full frame still has work proportional to its payload size.

Capture the same workload before and after a change in separate source
checkouts or preserved source snapshots, using the same environment. Compare
their benchmark reports:

```bash
uv run --no-sync python tools/performance/run.py compare \
  artifacts/performance/before/benchmark.json \
  artifacts/performance/after/benchmark.json \
  --output-dir artifacts/performance/comparison
```

`comparison.json` matches workload names and sizes and retains both metadata
records. Review those records yourself: matching labels alone do not establish
that environments, setup, or correctness requirements were equivalent.

## Explain hotspots with profiles

After establishing timing, capture a diagnostic profile of the relevant
operation:

```bash
uv run --no-sync python tools/performance/run.py profile \
  --profiler cprofile --workload state --size 100 --iterations 1000 \
  --output-dir artifacts/performance/cpu
uv run --no-sync python tools/performance/run.py profile \
  --profiler memray --workload protocol --size 100 --iterations 100 \
  --output-dir artifacts/performance/allocations
uv run --no-sync python tools/performance/run.py profile \
  --profiler py-spy --workload state --size 100 --iterations 100000 \
  --output-dir artifacts/performance/sampling
```

cProfile writes `cpu.pstats` and cumulative-time text. Memray writes a native
allocation capture and a temporal HTML flamegraph; use a fresh output directory
for each capture. py-spy launches the workload under sampling with subprocess
tracking and writes Speedscope JSON. OS process-inspection permissions can
prevent sampling; retain that error and use an available diagnostic method.

Profiles explain where time or allocations occur. Their instrumented timings
are not comparable to the uninstrumented benchmark. The generic profiles cover
their selected fixture and process boundary; they do not automatically profile
an already running Studio application or an external engine interpreter.

## Investigate retained memory and teardown

Warm the workload before observing repeated batches, then compare retained
memory and resource counts at consistent lifecycle boundaries:

```bash
uv run --no-sync python tools/performance/run.py soak \
  --workload session-cycle --size 10 --iterations 100 --batch-size 10 \
  --output-dir artifacts/performance/session-retention
QT_QPA_PLATFORM=offscreen uv run --no-sync python tools/performance/run.py soak \
  --workload gui-cycle --size 1 --iterations 100 --batch-size 10 \
  --output-dir artifacts/performance/qt-retention
```

The soak writes `memory.jsonl`, `retention.json`, `memory.svg`, and an HTML
index. It reports process RSS and available USS/PSS, thread counts, and ModSim
Python allocation differences after warm-up. Python allocation snapshots omit
untracked native and GPU memory. RSS also contains allocator and library caches;
a larger RSS value after one run does not identify a leak.

Separate these three questions when interpreting a result:

1. **Does deliberately retained data grow?** Canonical events remain available
   for replay, and the Inspector retains its complete event history for review.
   A longer history consumes memory by design. Measure rows/bytes and history
   length together; do not truncate events or planner results as a performance fix.
2. **Does fixed-state work accumulate references?** Keep `H`, module count, and
   output stable across repeated updates. Examine retained allocation locations
   after warm-up and collection, rather than counting temporary allocation churn
   as a leak. The Inspector shares one immutable history tuple until events change.
3. **Are resources released when their owner ends?** Test normal completion,
   interruption, and failed startup. Stop/join workers, reap children, release
   backend sessions, process Qt deferred deletion, and verify object reachability.
   A hidden widget or a completed scenario can intentionally retain reviewable
   results until its owner is destroyed.

`tests/test_runtime_events.py` checks repeated event-widget deletion and event
row reachability. `tests/test_runtime_resource_lifetime.py` exercises repeated
embedded Inspector worker/backend teardown and cooperative protocol-child
shutdown, including child reaping and Qt timer/object destruction. These bounded
tests establish those lifecycles; they do not prove that every application path
or native engine is free of leaks.

## Include native engine and viewer scope

Use the dedicated `tools/performance/native.py` command for native runtime
investigations. It has no subcommand:

```bash
uv run --no-sync python tools/performance/native.py \
  --backend mujoco --pack examples/robot_packs/generic_cube --demo dock \
  --steps 1000 --warmup-steps 10 --dt 0.002 --profiler none \
  --output-dir artifacts/performance/native-mujoco
uv run --no-sync python tools/performance/native.py \
  --backend isaacsim --isaacsim-python /absolute/path/to/isaac/python \
  --pack examples/robot_packs/generic_cube --demo dock \
  --steps 1000 --warmup-steps 10 --dt 0.002 --profiler cprofile \
  --output-dir artifacts/performance/native-isaac-profile
```

`--backend` accepts `mock`, `mujoco`, or `isaacsim`. `--profiler none` disables
cProfile; `cprofile` is the default and produces diagnostic timings. Other
controls include `--timeout`, `--publish-hz`, `--gravity`, `--ground`, and
`--height`. Select a scenario with compatible pack and physics settings, using
the [runtime launch guide](../how-to/run-robot-pack.md).
Use a new output directory for each run.

The ordinary project interpreter samples an isolated execution child; Isaac
uses its existing SDK interpreter with staged ModSim namespaces, without
installing profilers in that environment. The steady loop excludes startup,
warm-up, and cleanup, and includes configured immutable-frame encoding. Reports
retain their separate phases, worker/descendant process CPU and memory samples,
system-wide GPU observations, and frame records. Read `native.json`,
`worker.json`, `memory.jsonl`, `frames.jsonl`, `worker-state.json`, and the
stdout/stderr logs; cProfile also writes `cpu.pstats` and `cpu.txt`.

Check `profile_status` and `profile_warning` before interpreting native CPU
attribution. Measured Isaac/Kit runs can omit confirmed `RuntimeInspectorRunner.step`
calls from cProfile. The harness marks that profile as partial and adds a warning
to `cpu.txt`, while reporting runtime verification separately. Preserve the
warning; use external sampling such as py-spy or an appropriate Nsight capture
for fuller attribution when available. A verified runtime does not make a
partial profile complete.

For the SDK, the verified py-spy recipe launches the normal harness with
**25 Hz nonblocking sampling**, following its child processes:

```bash
mkdir -p artifacts/performance/sdk-sampling
.venv/bin/py-spy record --nonblocking --rate 25 --subprocesses --format speedscope \
  -o artifacts/performance/sdk-sampling/cpu.speedscope.json -- \
  .venv/bin/python tools/performance/native.py \
  --backend isaacsim --isaacsim-python /absolute/path/to/isaac/python \
  --pack examples/robot_packs/smores_ep --demo smores_online_assembly \
  --steps 8000 --warmup-steps 10 --dt 0.002 --timeout 120 \
  --gravity --ground --height 0.05 --profiler none \
  --output-dir artifacts/performance/sdk-sampling
```

The measured run verified 8,000 steps plus ten warm-up steps, reached 16.02
simulated seconds, and exited successfully. Its 1,198 samples included 904
inside `RuntimeInspectorRunner.step`; this is a bounded online-assembly prefix,
not full goal completion. The sampler also reported 1,518 errors around
short-lived processes and nonblocking inspection races. Keep those diagnostics
with the capture: the result is best-effort evidence, not complete CPU
attribution. Sampling includes startup as well as steady execution.

Only that low-rate nonblocking launch recipe was verified in this environment.
A blocking 100 Hz launch attempt stalled Kit startup until the 180 s timeout;
post-start PID attachment was denied by the OS ptrace policy. Both failed
attempts remain part of the evidence. No OS security settings were changed.
The native harness itself passed real SDK runs without those sampling modes;
its separate cProfile completeness warning still applies.

A separately installed Nsight Systems 2025.6.3 also produced a verified real
SDK trace with CPU stack sampling and context-switch collection disabled:

```bash
mkdir -p artifacts/performance/sdk-nsight
nsys profile --sample=none --cpuctxsw=none --trace=cuda,nvtx,osrt \
  --cuda-memory-usage=true -o artifacts/performance/sdk-nsight/timeline \
  .venv/bin/python tools/performance/native.py \
  --backend isaacsim --isaacsim-python /absolute/path/to/isaac/python \
  --pack examples/robot_packs/generic_cube --demo dock \
  --steps 1000 --warmup-steps 10 --dt 0.002 --timeout 120 \
  --gravity --ground --height 0.15 --profiler none \
  --output-dir artifacts/performance/sdk-nsight
```

This captures CUDA, NVTX, and OS runtime traces and CUDA memory observations;
it does not replace a complete CPU call profile. Keep the `.nsys-rep` capture,
exported summaries, and native runtime report together. Nsight is optional and
is not installed by the Python performance dependency group. A CUDA trace does
not establish that ModSim's CPU PhysX stepping uses GPU physics.

This command runs headless engine execution without a Qt Inspector parent or
native viewer. Keep Mock, MuJoCo, and external Isaac measurements separate.
Its output does not establish interactive Studio or viewer performance.

For a live Studio/native-viewer investigation, identify the Qt parent,
execution worker or engine child, and native viewer. Record startup, steady
stepping, paused/final hold, and
shutdown separately. Preserve the configured scenario, timestep, publication
rate, playback factor, headless/viewer setting, process tree, and GPU identity.
Measure parent and child CPU time and memory, threads, child exit, and available
GPU utilization/memory. The headless harness's process samples cover its worker
and descendants; include the real Qt parent separately when testing the desktop.
Summing RSS can double-count pages shared by processes; retain per-PID and
available USS/PSS observations.

ModSim's current Isaac execution uses explicit CPU PhysX stepping; a GPU used
for Kit or native-viewer rendering does not imply GPU physics. GPU observations
can also include another application's rendering. Mark unavailable process or
GPU measurements as unavailable, and retain the precise probe scope. Native
viewer checks need a working display and engine installation; mocked protocol
or offscreen Qt tests do not establish native-renderer cleanup.

See [the runtime execution boundary](../explanation/studio-and-inspector.md#selecting-a-live-execution-owner)
and [Isaac backend checks](isaacsim-backend.md) for execution ownership and the
separate-engine prerequisites.

## Build a benchmark history with ASV

The root `asv.conf.json` configures Python 3.12 virtual environments, the shared
`benchmarks/` fixtures, results under `artifacts/asv/results/`, and a static
dashboard under `artifacts/asv/html/`. Its default branch selection is `HEAD`:
this begins a history at the current source commit and does not imply a
pre-existing historical performance baseline.

Use clean, committed source that includes the benchmark suite and can be built
in the configured environment:

```bash
uv run --no-sync asv machine --yes
uv run --no-sync asv run --no-pull --record-samples 'HEAD^!'
uv run --no-sync asv publish --no-pull
uv run --no-sync asv preview
```

The explicit `HEAD^!` selects one commit. Later, choose a reviewed commit range
to extend the history on the same named machine. The ASV suite covers core CPU
and peak-memory fixtures; it does not launch native viewers or Isaac Sim.
ASV builds committed revisions in isolated environments. For uncommitted work,
use the direct harness and its source fingerprint rather than labelling an
editable environment's result as a clean historical commit.

`asv publish` assembles local static files; it does not deploy a website.
Preview them locally or retain them as an optional downloadable dashboard.
Any hosted publication needs its own explicit deployment setup and review.

## Turn findings into maintainable changes

The full audit includes all source packages and the selected tests; it keeps
remaining complexity debt and failures visible. Runtime CLI preparation now
separates default resolution, general field checks, and scenario restrictions.
The runner's configuration validator likewise delegates cohesive scenario
checks. Their shared `RuntimeInspectorConfig` remains the launch value object;
there is no separate validation framework. Error precedence, exact diagnostics,
explicit units, backend restrictions, and physical limits have differential and
boundary regression tests.

Remaining production hotspots include `check_isaacsim_process`,
`RuntimeInspectorRunner.create`,
`RobotPackValidator.validate`,
`IsaacSimBackendAdapter.load`, and online-planning state transitions. Regenerate
the ranked report before selecting follow-up work; names and rankings can change.

Cyclomatic complexity of 11 or more and maintainability index below 20 are
investigation thresholds in the quality report, not automatic refactoring
requirements. Review the behavior, coupling, change frequency, test gaps, and
measured cost. A large CLI dispatcher or diagnostic test may need a different
response from a frequently executed state transition. Preserve exception and
cleanup boundaries when evaluating Ruff performance suggestions, especially
`PERF203` on supported Python versions.

Keep a follow-up backlog for deferred hotspots: name the owner, affected
behavior, missing tests, proposed responsibility boundary, and acceptance
checks. Prioritize recurring defects, difficult changes, and measured costs.
Reassess the ranked report after each focused pull request; one cleanup does
not retire the broader maintenance debt.

Follow this contribution sequence:

1. Read the relevant [architecture contracts](index.md#current-architecture-contracts)
   and reproduce a concrete correctness, performance, or maintenance problem.
2. Save the baseline, selected workload dimensions, environment, and original
   failure output. Retain unresolved failures in the report; resolve them with
   focused implementation changes and matching regression checks. Preserve
   assertions, physics settings, and performance thresholds during comparison.
3. Capture uninstrumented timing, then inspect CPU/allocation profiles or
   retention evidence that can explain the cost. Check whether work is required
   output or an avoidable repeated scan, sort, copy, or resource lifetime.
4. Make a focused change with a clear ownership boundary. Existing examples
   include event suffix/count indexes, one-pass connector metrics and indexed
   connector-spec lookup, deterministic assembly rebuilding, Inspector history
   reuse, and component-indexed planner dependencies. Preserve canonical events,
   deterministic ordering, source stamps, units, public DTOs, and physical behavior.
5. Add meaningful equivalence or lifecycle tests, then rerun the same workload
   and appropriate repository checks. For public APIs, follow
   [API documentation](api-documentation.md) and build the manual.
6. Review the diff and record the before/after result, residual failures,
   measurement scope, and remaining debt in the pull request. Plan broader
   extraction or decomposition as separately reviewable work with its own tests;
   reducing a complexity number alone is not sufficient evidence of improvement.

The authored physical Driver-to-Snake regression provides a concrete recovery
check:
`tests/test_mujoco_physical_reconfiguration.py::test_smores_driver_to_snake_completes_through_wheel_and_contact_physics`.
A nearly closed connector approach could stall with persistent lateral error.
The controller now retries through its existing final staging waypoint, within
four recoveries per action and the original action deadline. The regression
retains its 270 s budget, exact dock/undock event order, six final connector
bonds, bounded efforts, prohibition on runtime root control, and stable final
hold. Historical failure logs remain evidence of the original issue; current
quality reports should reflect the rerun's actual result. See the
[authored controller contract](../explanation/planning-and-scenarios.md#authored-connector-approach-recovery)
for the approach behavior.

All reports, captures, charts, and ASV output belong under the ignored
`artifacts/` directory. Local audit runs use `artifacts/quality-final/` and
`artifacts/performance/`; those paths are output locations, not checked-in
baselines. Share the relevant HTML, JSON, SVG, raw logs, and CI artifacts with
reviewers. Commit tool configuration, fixtures, tests, and authored documentation;
keep generated reports and generated API pages out of the source change.

Build a local review index after collecting reports:

```bash
uv run --no-sync python tools/performance/summary.py \
  --artifacts artifacts --output-dir artifacts/review
```

Open `artifacts/review/index.html` and its linked reports. The index also writes
`report.md` and `report.json`, preserving unsuccessful profiler attempts and
remaining validation failures. To review through HTTP with working links to
sibling artifact directories, optionally serve the artifact root locally:

```bash
uv run --no-sync python -m http.server 8000 --bind 127.0.0.1 --directory artifacts
```

Visit [the local review index](http://127.0.0.1:8000/review/) while that server is
running; stop it with Ctrl+C. This serves local files and does not publish or
deploy a report.
