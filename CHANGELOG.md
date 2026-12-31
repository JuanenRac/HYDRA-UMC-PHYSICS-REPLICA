# Changelog

All notable changes to this project are documented here.

## [Unreleased]

### Changed

- The README files in the eight languages state the current number of automated tests, 253.

### Added

- A screenshot in the README, in the eight languages, from a real run with made-up sample data.

- READMEs: the safety note says which real machines motion commands have moved (a 3D printer and a pick and place machine, not a CNC or a laser).

## [0.1.8] - Current project tools and file headers

### Changed

- The lock of the shared tools records the current text of `tools/status_lights.py` and `tools/universal_readme_check.py`.
- The name and e-mail of the author are now in the file headers.

- **The shared project tool is refreshed:** `doctor` counts a CHANGELOG note written right under the version heading, and the ecosystem release check reports a clear problem when `repositories` is not a list.
- **The README is regenerated from its source:** the iOS app is listed as SwiftUI in the related repositories, in the eight languages.

## [0.1.7] - Hardening and fixes

- **The shared tool lock no longer names the removed workflow:** `tools/shared_tools.lock.json` drops `dashboard-dispatch.yml`, which is not part of the repository any more.

- **No workflow runs on a timer any more:** the scheduled triggers (and the notice sent to the central dashboard, where there was one) are removed, so GitHub Actions only works on the software of this repository when it changes or when a person starts it.

- **A web page can no longer use this service through the browser of its own machine:** with no token configured, a page opened on the same computer could point its domain at 127.0.0.1 (DNS rebinding) and read from and post to the API. While the service listens on loopback with no token, a request whose `Host` or `Origin` header does not name this machine now gets `421`; `HYDRA_UMC_PHYSICS_REPLICA_ALLOWED_HOSTS` lists other names to accept (comma separated). A service with a token is not affected.
- **A position that is not a number is a limit violation:** `NaN` compared false with both limits, so it passed as inside them.
- **A continuous joint passing pi need not look like a jump:** with `wrap_continuous` in the `trajectory` configuration (off by default) the step between two positions of a `continuous` joint reported between -pi and pi is the shortest way round, so 3.1 to -3.1 rad is no longer rejected as an enormous speed.

## [0.1.6] - Rest at the ends of a trajectory and stricter robot files

- **The acceleration at the start and the stop of a trajectory can be checked:** with `assume_rest_at_ends` in the `trajectory` section (off by default) the first and the last sample are checked as leaving and reaching rest, so a step of two samples has its acceleration compared. Without it, fewer than three samples now say in a note that the acceleration was not checked.
- **A file whose root element is not `<robot>` is refused:** the joints inside another kind of XML were read as a robot.
- **The two readers of joint limits are tested on one set of questionable files:** `tests/urdf_invalid/`, the same bytes as in HYDRA-UMC-HIL-BRIDGE, with a table that says what each reader does and where they differ on purpose.
- **`check-trajectory` no longer reports `complete: true` for magnitudes it compared with nothing:** a moving joint with no position range (continuous joints excepted), no `velocity` limit or no acceleration limit in the configuration, and a trajectory of fewer than three samples when an acceleration limit is set, now make `complete` false and are listed in the new `unchecked` field and in the notes. 2 new tests. Callers that gate motion on `ok` and `complete` need the limits declared or configured.

- **Comments describe what the code does, not what it used to do:** the notes in the source and the tests say the present behaviour and the reason for it. Comments only: no behaviour changes.
- **The SDK pin and the shared tools are up to date:** the SDK dependency names the newest release tag, and the shared tools are the canonical copies again.
- **A simulation bench and a coverage floor on CI:** the workflow `Simulation bench` runs the tests of `src/simulation_bench.rs` over scenarios drawn from a fixed seed: a pendulum let go from 12 states keeps its energy within 1e-5 J over two seconds and a coarser step loses more of it than a finer one, and 40 balls dropped and thrown with random mass, restitution and friction never go below the ground, never gain mechanical energy, come to rest, hit the ground at the instant the height says and bounce back the fraction of the speed the restitution says. The workflow `Coverage` measures the line coverage with `cargo llvm-cov` and fails under a floor. The tests of `tests/cli_refusals.rs` cover what the 14 commands say and do without a model, with a model that does not exist or is not a robot, and the options `serve` refuses before it listens. 11 new tests.

## [0.1.5] - Shared pose shape, a motor law in simulate and more tests

- **README: the platform statement:** a note says that where the README speaks of the CM5 it means the pilot bench that runs today, and that the target platform of HYDRA-UMC, an NVIDIA Jetson Orin NX 16 GB, is a design that has not been built or tested.
- **The pose of every joint has one shared shape (the `JointPoses` contract of the SDK):** `POST /fk` now answers `schema_version` (`1.0`) and `frame` (`base`, the root link of the model) next to `poses`, `checked` and `note` (nothing was taken away), and `fk` and `fk-checked` take `--envelope` (it implies `--json`) to print the same object on one line, from the root to the tip with the tool centre point of `--tcp-offset` last. Without the flag the output is what it was, an array. A consumer such as the digital twin, the path planner or the safety zones can now validate the answer against one schema. 1 test, and the test of `POST /fk` checks the two new fields.

- **`fk` and `fk-checked` take `--precision` and `--tcp-offset`:** `--precision N` (0 to 12) sets the decimals of the text and of the JSON output (6 and 9 by default, as before), and `--tcp-offset X,Y,Z` (metres, in the frame of the last joint) appends a pose called `tcp`, the tool centre point, after the last joint. Poses are in the frame of the root link of the URDF. A precision outside 0 to 12 and an offset that is not three finite numbers exit with 2. Simulation only, tried against no real robot.

- **`simulate` can close the loop with a motor law:** `--targets` (`name=value` pairs or one number) with `--kp`, `--kd` and `--max-torque` (one number for all the joints or `name=value` pairs) add to each joint with a target the saturated proportional-derivative torque `clamp(kp * (target - q) - kd * speed, -max_torque, max_torque)`, worked out at the start of each step and held over it, the same law the twin gives a rigid joint, so the twin can hand the coupled dynamics of its joints to this engine. A critically damped motor settles on its target, a distant target gives the top torque all along, and a motor flag without `--targets`, a target without stiffness or top torque, or a negative or non-finite number exits with 2. Without `--targets` the command is the open-loop one it was. Simulation only, tried against no real robot.

- **More tests for the `serve` command, the service configuration and the sentences of the errors:** the options of `serve` (each option that needs a value, an unknown one, an empty token, the flag over the environment), the test of a loopback address (the forms `127.0.0.1`, `[::1]`, `localhost` and the names that only look like them), the comparison of tokens (with a fixed-seed sweep), the files of the operator (missing, too large, not text), every wrong field of the configuration with its sentence and the configuration that is right taken as written are checked, the command is run in the same process for each way it refuses to start (a bad option, an open listener without a token, a file that is not there, a port in use) and for two real listeners on a free port; the sentences of every error of the URDF, the kinematics and the inverse are checked, and the quaternion of a rotation is checked against the matrix over a sweep of axes and angles that takes each branch of the conversion. The line coverage goes from 93.9 % to 95.9 % (the server module from 71 % to 97 % of regions, the transform module to 100 %).

- **A `simulate` command moves the robot forward in time:** `simulate --urdf ROBOT.urdf [--joints ...] [--velocities ...] [--torques ...] [--duration S] [--dt S] [--every N] [--json]` integrates the forward dynamics of the rigid-body module with the fourth-order Runge-Kutta rule under the torques given and gravity, and prints the position of each free joint in time (a table, or JSON with positions and speeds). A constant torque gives the closed-form motion in the tests; bad input (unknown or following joints, a step that does not fit the duration, a state that stops being finite) exits with 2. It is a model of the `<inertial>` blocks and gravity, tried against no real robot.

- **A rigid-body engine for the hardware-in-the-loop bench:** the new module `rigidbody` gives the forward dynamics of a robot (the joint accelerations for given torques, from the same Newton-Euler pass as the inverse dynamics) with a fourth-order Runge-Kutta step, and a sphere under gravity that falls, bounces and rests on a ground plane (the step is split at the exact instant of impact; restitution and a Coulomb impulse act on the impact; a slow bounce comes to rest and slides to a stop). It is checked against closed forms: the period and the energy of a pendulum, the equations of the planar two-link arm, free fall, the height and the instant of the bounces, the loss of sideways speed of a frictional impact and the stopping distance of a slide. It models no contact between bodies or with a link of the robot, no spin of the ball, no joint friction or motor dynamics; every number is the output of a model, not a measurement of a robot.

## [0.1.4] - The build test of the repository compiles only on CI or when allowed: for the stacks that compile (rust, go, android, flutter, firmware-c), tools/buildtest.py prints BUILDTEST=SKIPPED with exit status 2 on a plain PC, never a... (and 2 more changes)

- **The build test of the repository compiles only on CI or when allowed:** for the stacks that compile (`rust`, `go`, `android`, `flutter`, `firmware-c`), `tools/build_test.py` prints `BUILD_TEST=SKIPPED` with exit status 2 on a plain PC, never a pass; `ALLOW_LOCAL_BUILD=1` allows it and a CI runner always may. The `python` and `node` stacks are not locked.

- **`POST /ik` is off by default and bounded in time:** the `ik` section of the configuration file gains `enabled` (`false` by default; closed, the route answers `404` with `code: ik_off`, in the eight languages) and `max_millis` (the longest an inverse-kinematics request may iterate, default 2000 ms). The answer now says through `timed_out` whether the time ended the iteration, so a program that checks a trajectory with it can tell a goal out of reach from a request that ran out of time.

- **`GET /metrics` is off by default and loopback-only:** the new `metrics` section of the configuration file (`{"metrics": {"enabled": true}}`, given with `serve --config`) opens it. Closed, the route answers `404`; open, it answers a caller on this machine, or any caller with the bearer token when the service has one.

## [0.1.3] - An HTTP service for forward and inverse kinematics and trajectory checks, self-collision with capsules, inverse dynamics from the inertial data and an optional MuJoCo bridge

- **The computing routes of `serve`:** with `serve --urdf PATH` the listener also answers `POST /fk`, `POST /ik`, `POST /check-trajectory`, `POST /inverse-dynamics` and `GET|POST /capsules` for that robot, behind the token when one is set; without a URDF they answer `404` and `GET /health` and `GET /metrics` are as before. The size of a body, the number of samples and the iterations of an inverse-kinematics request are bounded by a configuration file (`--config`), a URDF inside a request is refused unless the configuration allows it, and the limits and tolerances live in that file and not in the code. See `docs/SERVICE_API.md`.
- **A trajectory check before the hardware bridge:** `POST /check-trajectory` and `check-trajectory --urdf --samples [--config]` check a sampled trajectory against the position limits (and the soft limits), the speed of `<limit velocity>`, an acceleration limit from the configuration, optionally the joint torques against `<limit effort>` and the contact between links, and say through `complete` when a check was switched off or could not run, so that an unchecked trajectory is never read as a clear one.
- **Self-collision with capsules from `<collision>`:** `<collision>` shapes are read, and `capsules` and `self-collision` replace each sphere, cylinder and box by a capsule that contains it and compare the capsules of the links between the states of a trajectory, with a bound on the motion between samples added to the margin. A mesh needs a declared `mesh_radius_m`, a shape that cannot be read is an error, and neighbouring links and listed pairs are not compared. `capsules` prints the capsules in the frame of each link for a consumer that masks the robot out of what a sensor sees. See `docs/DYNAMICS_AND_COLLISION.md`.
- **Inverse dynamics by the recursive Newton-Euler algorithm:** `inverse-dynamics` and `POST /inverse-dynamics` give the torque of each revolute joint and the force of each prismatic one for a position, a velocity and an acceleration, from the `<inertial>` blocks and gravity (configurable), fold the `<mimic>` followers into their master and compare the result with `<limit effort>`. A link without `<inertial>` is an error unless allowed, and is always listed. Tested against the closed forms of a pendulum, a vertical slide and the planar two-link arm, and against the energy balance on a three-dimensional arm with tilted axes, offset and rotated inertia, a prismatic joint and a follower.
- **The URDF written as MJCF, and an optional MuJoCo bridge:** `mjcf` writes the tree, the joint ranges, the shapes, the inertial data and the `<mimic>` constraints in the model format of MuJoCo. Behind the Cargo features `mujoco` and `mujoco-download` (off by default; without them nothing of MuJoCo is built or needed), `mujoco-check` prints the torques of this program next to those of MuJoCo's own inverse dynamics, and the two agree on a three-dimensional arm to the sixth digit; `mujoco-step` plays the robot under gravity.
- **The fixed sentences of the service in eight languages:** every answer carries a stable `code`, the English `error` or `summary` and a `message` in the language of `?lang=` or `Accept-Language` (English, Spanish, German, French, Italian, Japanese, Chinese and European Portuguese), or of the configuration.

## [0.1.2] - A golden URDF set shared with the URDF and STL editors, an optional HTTP listener with GET /health and GET /metrics and no frame rate claimed for the twin

- **A golden URDF set shared with the URDF editor and the STL editor:** `tests/golden/` and `tests/golden_urdf.rs` run `fk` over every case (rpy probes, a 3-joint arm, a branching tree, a continuous joint with a tilted axis) and compare each joint frame with the position worked out by a plain-math reference, so the three programs read `origin`, `rpy`, `axis` and the joint types the same way. The files are copies, kept identical by `tools/golden_sync.py` in HYDRA-UMC-EDITOR-URDF.

- **An optional HTTP listener with `GET /health` and `GET /metrics`:** `serve [--addr HOST:PORT] [--token TOKEN] [--allow-anonymous]` (the token can also come from `PHYSICS_REPLICA_TOKEN`). It is off unless the command is given, listens on `127.0.0.1:8118` by default, refuses another address without a token (unless `--allow-anonymous`) and answers only those two routes: liveness, open, and the numbers of the service in the text format of Prometheus (the version, the uptime, the responses by class of status and the health), behind the token when one is set (`401` without it). It computes nothing and never publishes a URDF, a pose or a token. The metrics code is the canonical `service_metrics.rs` of HYDRA-UMC-SDK, copied byte for byte; the only new dependency is `tiny_http`.

- **The documentation no longer gives the twin a frame rate.** The twin draws nothing; the paragraph on why this module is a sibling now speaks of the requests the twin answers.
## [0.1.1] - Collision prediction by forward kinematics

- **Collision prediction by forward kinematics.** `predict-collision --urdf PATH --zones PATH --config PATH --trajectory PATH [--base PATH] [--json]` says whether a short list of joint states brings the robot into a protected zone (the zones file of HYDRA-UMC-SAFETY-ZONES: boxes, and oriented boxes, cylinders and capsules when the file switches them on) or into itself. The robot is the segments between its joint frames with the radii the configuration declares (there are no defaults for the sizes of the robot), cut into pieces and replaced by spheres that contain them; the joints are interpolated between the states and sampled with a bound on how far a point can move between samples, added to the margin; the distances are reduced by a nanometre. Everything over-estimates, nothing under-estimates: two seeded property tests check that a zone around a point that really lies inside a link is never reported clear, also between two coarse samples. Exit `0` clear, `1` contact predicted, `2` bad input. Not tried with a real robot; see `docs/COLLISION_PREDICTION.md` for the model, the assumptions and the limits. `serde_json` is now a dependency.

## [0.1.0] - Jacobian and inverse kinematics tested against two real arms, the test count out of the manifest notes and the universal README

- **Jacobian and inverse kinematics.** New subcommands `jacobian --urdf PATH --target JOINT --joints "..."` (the 6 x N geometric Jacobian of a joint frame in the world frame, text or `--json`; a joint that follows another adds its share to the column of its master) and `ik --urdf PATH --target JOINT --goal X,Y,Z` (damped least squares on the position, steps limited, positions kept inside the joint limits; `--tolerance`, `--damping`, `--max-step` and `--max-iterations` are flags with defaults). The Jacobian is tested against finite differences of forward kinematics, with a follower and a prismatic joint; a goal out of reach is an error, not a pose.
- **Tested against two real arms.** `tests/robot_arms.rs` builds the URDF of a UR5e and of a Franka Emika Panda from the Denavit-Hartenberg parameters that the manufacturers publish (no file of theirs is copied; the standard convention for the UR5e, Craig's modified one for the Panda) and compares the tool position that the binary computes with the one the DH chain gives by multiplying the 4x4 matrices directly, with the zero-pose positions the manufacturers document, with the reach bound of the links and with the published joint limits (`validate-limits`, `fk-checked`).
- **The notes of the project manifest no longer carry a hand-written test count:** the counts went out of date at every change; the number of tests is stated by the README, which is checked against the code.
- **README in the universal layout:** the README and its seven translations follow the layout that the four families share (22 sections in a fixed order), with an architecture picture and a repository-structure picture drawn from `docs/architecture.json` and `docs/structure.json`; the CI validator checks both pictures and the file tree.

- **The layout of the README is checked in the CI:** the validator runs `tools/universal_readme_check.py` and lists, as a warning, what differs from the universal layout of the README.

## [0.0.9] - A branching URDF is read whole and `<mimic>`

- **A branching URDF is read whole.** `parse_urdf_model` returns a `Model`: the joints in parent-before-child order, the index of each joint's parent joint and the extras of every joint; forward kinematics places each joint from the joint that carries its parent link, so the two fingers of a gripper are both placed from the palm. `parse_urdf` keeps its flat serial `Chain` and still refuses a branch with a real error. `fk`, `fk-checked` and `validate-limits` read trees.
- **`<mimic>`** (`multiplier * master + offset`, followers of followers included): a follower has no position of its own, a position given for one is refused, and its limits are checked with the position its master gives it; a mimic that names no joint, itself, a fixed joint or a circle of followers is refused when the file is read.
- **Effort, velocity and soft limits.** The `effort` and `velocity` of `<limit>` (continuous joints included) and the soft range of `<safety_controller>` (ordered and inside the hard limit) are read; `validate-limits --soft --velocities ... --efforts ...` checks them, by magnitude, and a joint without such a limit is an error, not a pass.
- Building no longer changes the version; raising it is the explicit `bump` command (`python tools/hydra_project_tool.py bump`). The build scripts only report the version they built, and CI fails if a build script runs a bump.
- The banner follows the animated style of the ecosystem banners, with the name, the kind and the technologies of the project.
- **The licence declared in the package metadata is GPL-3.0-or-later,** like the headers of the code and the rest of the ecosystem (it said GPL-3.0-only).
- Added `tools/hydra_project_tool.py`: the same `validate`, `test`, `version`, `status` and `bump` commands in every repository. The checks run with `HYDRA_UMC_CI=1` and fail if the version changes; only `bump` changes it.

## [0.0.8]

- Maturity is functional: nothing here has been verified on real hardware yet.
- The READMEs say, in the eight languages, what is planned and what has only been tested against fakes, emulators or fixtures, and carry a short safety and security status note.

## [0.0.7] - A check that was not made is an error, and standard URDF files parse

- **A misspelt or missing joint is no longer a pass.** `validate-limits --joints elbw=5` answered "No limit violations." with exit status 0 because the unknown name was ignored and the limited joint it should have been checked against had no position. A name that the URDF does not have, or one given twice, is now an error (exit 2) for `fk`, `fk-checked` and `validate-limits`, and `validate-limits` needs a position for every limited joint unless `--allow-partial` says that only the joints given are to be checked.
- **A file with a link that has two parents no longer runs the process out of memory.** A cycle reachable from the root (`base->l1`, `l1->l2`, `l2->l1`) made the walk never end. A link that is the child of two joints is now an error, and the walk keeps a visited set.
- **Files with `<transmission>` parse.** Every `<joint>` anywhere in the document was read, including the ones inside `<transmission>` (the standard ros_control layout, in most real URDFs), which have no type and failed the whole file. Only the joints that are direct children of `<robot>` are read.
- **A continuous joint is no longer locked at 0.** Its `<limit effort velocity/>` has no `lower`/`upper`, which defaulted to 0; position limits now belong to revolute and prismatic joints only, and a fixed joint has none.
- **Models that cannot be checked are refused.** A moving joint with a zero-length axis (it "moved" without effect), a revolute or prismatic joint without `<limit>` in `fk-checked` and `validate-limits`, duplicate joint names and joints naming a link that no `<link>` declares are errors.
- **`fk --json` and `fk-checked --json`** print the position and the rotation as a unit quaternion (`w >= 0`) for every joint, not only the translation.
- A position within 1e-9 of a limit counts as inside it (degree-to-radian conversion noise). `Cargo.lock` is tracked, so builds resolve the same versions.
- Documentation: the title, badges, package description and manifest no longer present MuJoCo, PhysX, gravity, inertia or friction (nothing of that exists: it is forward kinematics and limit checking), the README states what the reader accepts and does not, units, and that HYDRA-UMC-TWIN does not call it yet, `docs/CLI_REFERENCE.md` is current, and the manifest `build` command has no stray dot. 64 tests.

## [0.0.6] - Poses are labelled as estimates

- `fk` and `fk-checked` now print a note on stderr saying the numbers are a kinematic
  estimate from the URDF geometry only: no dynamics, not calibrated against a physical
  robot. Standard output is unchanged, so anything reading it keeps working.

## [0.0.5] - reject malformed/non-finite URDF values instead of silently accepting them

- `parse_xyz` used `.filter_map(|s| s.parse.ok)`, silently
  DROPPING any malformed token instead of failing the parse - an
  `origin xyz="typo 1 2 3"` was accepted as if it had genuinely been
  `"1 2 3"`. Separately, joint `<limit lower="..." upper="...">` values
  went through a bare `.parse::<f64>()`, which Rust's own `f64::from_str`
  accepts "nan"/"inf"/"infinity" through as syntactically valid - a
  `lower="NaN"` limit was accepted outright, and every IEEE-754
  comparison against it in `limits.rs`'s `validate_limits` (`value <
  lower || value > upper`) is always false, silently defeating limit
  checking for that joint no matter what position was checked. Fixed:
  every numeric token must now parse AND be finite (`parse_xyz`
  fails on the first bad token; `parse_finite_attribute` checks
  `is_finite()` explicitly), a joint limit with `lower > upper` is
  rejected outright, and a PRESENT-but-malformed `origin`/`axis`
  attribute is now a real error distinct from a genuinely ABSENT one
  (which still defaults cleanly). `validate_limits` also gained a
  defense-in-depth check: a non-finite or inverted limit is always
  reported as a violation, never silently "no violation", covering a
  `Chain` built directly (bypassing the parser) since `Joint`'s fields
  are public. 8 new regression tests reproduce the finding's own exact
  scenario (a garbage token mixed with real numbers, a NaN limit, an
  inverted limit) plus the absent-vs-corrupt distinction. `cargo fmt
  --check`/`clippy --all-targets -- -D warnings`/`test --all-targets`
  (49/49): all passing.

## [0.0.4] - Real parent/child URDF tree walk

- Found on code review: `src/urdf.rs`
  used to parse `<joint>` elements in raw XML document order and treat
  that order as the serial chain - real URDF makes no such guarantee (a
  spec-valid file may declare its `<joint>` elements in any order at
  all; only each joint's own `<parent>`/`<child>` link names define the
  real tree).
- **`src/urdf.rs`** - every joint's real `<parent link="...">`/
  `<child link="...">` is now parsed (missing either is a real
  `UrdfError::MissingAttribute`, matching the URDF spec's own
  requirement) and walked from the one real root link - the link that
  is never any joint's own child - into `Chain.joints`, in genuine
  root-to-leaf order regardless of how the source file happens to list
  them. Four new real failure modes, refused rather than silently
  mishandled: `NoRootLink` (every link is someone's child - a cycle),
  `MultipleRootLinks` (two or more disconnected robots in one file),
  `Branching` (a real link with more than one child joint - `Chain` is
  still a flat `Vec<Joint>` with no way to represent two children
  faithfully), and `UnreachableJoints` (a genuinely disconnected
  sub-graph, e.g. a 2-cycle, that shares no link with the walked tree).
- 8 new tests: out-of-document-order assembly, each of the four new
  error variants (including a disconnected 2-cycle specifically chosen
  because it is invisible to the root-counting check alone), a
  zero-joint single-link URDF, and missing-`<parent>`/missing-`<child>`
  attribute errors.
- `docs/CLI_REFERENCE.md`'s own fixture and every captured command
  output re-verified for real against the rebuilt release binary - the
  numeric output is unchanged (`<parent>`/`<child>` place joints in the
  tree, they don't affect the math), only the fixture XML and the
  "Not yet wired in" honesty section were updated.
- `cargo fmt --check`/`cargo clippy --all-targets -- -D warnings`/
  `cargo test --all-targets` all pass (43 tests).
- Also folds in previously-unreleased work already on `main`: `src/main.rs`/
  `src/kinematics.rs` reject empty joint names and `NaN`/infinite joint
  positions before limit or transform math, so non-finite data can no
  longer silently bypass ordered limit comparisons and produce corrupted
  poses.

---

## [0.0.3] - Real v0: joint-limit corpus + limit-aware FK regressions

- **`src/corpus.rs`** (new) - a real, reusable fixture corpus shared by `limits.rs`'s and `kinematics.rs`'s regression tests: `revolute_with_limit()`, `prismatic_with_limit()`, `continuous_unlimited()`, `fixed()`, plus `single_joint_chain()` and a realistic 2-DOF `shoulder_elbow_chain()` - a single source of truth for "in range"/"at the boundary"/"out of range" across every joint type, instead of duplicated ad hoc literals per test module. Test-only (`#[cfg(test)]`).
- **`src/kinematics.rs`** - new `forward_kinematics_checked()`: the fail-safe counterpart to `forward_kinematics()` - checks every given joint position against its declared URDF limit FIRST (via `limits::validate_limits`), and refuses to compute a world-frame transform at all if any position is out of range, returning `CheckedKinematicsError::LimitViolation`. Closes a real gap: plain `forward_kinematics()` previously computed (and a caller could trust) a pose for a joint value arbitrarily far past its declared travel - physically meaningless for a real robot. `forward_kinematics()` itself is unchanged.
- **`main.rs`** - new `fk-checked --urdf PATH --joints "..."` subcommand alongside the existing, unchanged `fk`: prints the real pose on success, or every violating joint (with its actual value and allowed range) and exits `1` if any position is out of range.
- 9 new regression tests using the new corpus, covering both joint-limit boundaries (exactly at the limit succeeds, one unit past it is refused), a wildly out-of-range prismatic input (with a companion assertion that plain `forward_kinematics` computes it anyway, documenting exactly the gap `_checked` closes), a `continuous` joint (no limit to violate), a multi-joint chain reporting only the actually-violating joint, and limit violations taking precedence over an unrelated missing-position error. 33 tests total.
- Real verification beyond the test suite: ran the compiled binary against a real 2-joint URDF fixture - `fk-checked` computed a real pose for an in-range configuration, refused (exit 1) an out-of-range one with the exact violation reported, while plain `fk` still computed the same out-of-range pose unchanged.

## [0.0.2] - Real v0 forward kinematics and joint-limit validation
- `transform.rs` - real, dependency-free `Vec3`/`Mat4`: translation, axis-angle rotation (Rodrigues' formula), URDF `rpy` composition, matrix product, point transform.
- `urdf.rs` - a real, deliberately partial URDF reader (via the `roxmltree` crate, this project's only dependency): parses `<joint>` elements (`type`/`origin`/`axis`/`limit`) in document order as a single serial chain. Honest, documented limitation: does not walk `parent`/`child` link names, so a branching URDF tree is out of scope for v0.
- `kinematics.rs` - `forward_kinematics()`: real per-joint world-frame transforms for revolute/continuous/prismatic/fixed joints, given a joint-position map.
- `limits.rs` - `validate_limits()`: real joint-limit checking, exactly the "Kinematic Validation" feature this README already advertised before any of it existed in code. A joint with no `<limit>` is never flagged.
- `main.rs` - two new real subcommands: `fk --urdf PATH --joints "j1=0.5,..."` and `validate-limits --urdf PATH --joints "..."`. Bare invocation unchanged.
- 24 new real tests across all four new modules, covering transform math, URDF parsing (including every documented error case), kinematic chaining, and limit validation at and around the boundary.
- Real verification beyond the test suite: ran `fk` and `validate-limits` against a real 2-joint test URDF, confirming correct chained world-frame positions and a correctly detected out-of-range joint.

- `build.sh` called `bump_manifest_version.py` (no `--sync`) as its very first line, before also calling `bump_version.py` later - the same double-bump pattern found in other projects this session. Rewritten to bump the native version first, then sync the manifest.
- `build.sh`/`build.bat` now run `cargo test` before `cargo build --release`, and use the ecosystem's no-autoclose pattern (trap in `.sh`, `pause` in `.bat`) for the first time in this project. `run.sh`/`run.bat` now forward arguments.

## [0.0.1] - Initial scaffolding

- **`src/main.rs`** - minimal real entry point. No physics logic yet - the real-time rigid-body/contact simulation feeding HYDRA-UMC-TWIN's own renderer lands in a later pass.
- **`Cargo.toml`** - crate metadata, no runtime dependencies yet.
- **`build.sh` / `build.bat`**, **`run.sh` / `run.bat`** - `cargo build --release` and run the resulting binary.
