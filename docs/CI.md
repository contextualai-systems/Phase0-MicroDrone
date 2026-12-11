# Module continuous integration

The workflows in [`.github/workflows/`](../.github/workflows/) test the existing
synthetic Python modules. Each workflow runs on Ubuntu 24.04 with Python 3.12
and 3.14. Relevant pull requests and pushes to `main` trigger the checks;
`workflow_dispatch` also permits manual runs once the workflow is on the default
branch. A feature-branch push alone does not trigger a run.

| Workflow | Existing coverage |
| --- | --- |
| CV CI | CV observation interface, perception, and benchmark tests |
| Motion CI | All tests under `motion_engine/tests`, plus `tests/test_navigation.py`; command execution, failure injection, trace checks, and Navigation targets/routes |
| State Machine CI | Mission transitions, demos, and Motion/state-machine alignment |
| Safety CI | Policy, legacy decisions, concrete command checks, and the Motion adapter |
| Universal Log CI | Shared logger output, serialization, and Motion/CV logging interoperability |
| Docking CI | Alignment, phases, replay, hazard cancellation, and Safety policy/command checks |

Simulation currently contains documentation and placeholders, with no runnable
module tests. Hardware and Electronics also have no Python test
suites. Add CI jobs for those modules when they have a meaningful runnable check.
These workflows do not install PX4, ROS, Gazebo, or external submodules, and do
not change mission behavior or deploy anything.

## Dependencies and local reproduction

Docking CI installs the [CV requirements](../cv/requirements.txt) because its
Safety policy suite exercises the integrated run loop and synthetic camera.
The pytest-based jobs install [requirements-ci.txt](../requirements-ci.txt);
Motion, CV, Safety, and State Machine CI also install the CV requirements.

Docking's `test_safety_policy.py` includes `TestLaunchInTheRunLoop`, which imports
`state_machine.run_loop` and therefore `cv.computer_vision`. A clean runner needs
OpenCV and NumPy even though the docking controller tests themselves are
standard-library-only. Keep that integration test enabled; a missing `cv2` error
requires installing `cv/requirements.txt`, not skipping the test.

Run commands from the repository root in an isolated Linux/WSL environment.
If you already use `~/venvs/contextualai-cv`, activate it with
`source ~/venvs/contextualai-cv/bin/activate` instead of creating `.venv`:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-ci.txt -r cv/requirements.txt

# CV
python -B -m unittest discover -s tests -p 'test_computer_vision.py' -v
python -B -m unittest discover -s tests -p 'test_cv*.py' -v

# Motion and Navigation
python -B -m pytest motion_engine/tests -v
python -B -m pytest tests/test_navigation.py -v

# State Machine
python -B -m pytest state_machine/tests motion_engine/tests/test_state_machine_alignment.py -v

# Safety
python -B -m unittest discover -s tests -p 'test_safety*.py' -v
python -B -m unittest discover -s tests -p 'test_command_check.py' -v
python -B -m pytest motion_engine/tests/test_safety_adapter.py -v

# Universal Log
python -B -m pytest motion_engine/tests/test_universal_logging.py -v

# Docking (includes its Safety dependencies)
python -B -m unittest discover -s tests -p 'test_docking*.py' -v
python -B -m unittest discover -s tests -p 'test_command_check.py' -v
python -B -m unittest discover -s tests -p 'test_safety_policy.py' -v
```

## Viewing results

Open the repository's **Actions** tab and choose a module workflow. Each run
contains separate Python-version jobs and named test steps. Pull requests also
show the runs under **Checks**. A failure reports the test and traceback;
subsequent test steps still run unless the workflow was cancelled.

Path filters should cover imported local dependencies, test files, and
workflow/configuration changes, including transitive dependencies.
When an import dependency moves, update the filters too. These are scoped checks: unrelated changes can skip a workflow.
Do not mark a path-filtered workflow as a universally required branch-protection
check without accounting for skipped runs. No branch protection is configured
by these workflow files. See [GitHub's path-filter documentation](https://docs.github.com/en/actions/reference/workflows-and-actions/workflow-syntax#onpushpull_requestpull_request_targetpathspaths-ignore).

## Semester handoff checks

State Machine CI includes `state_machine/tests/test_run_lifecycle.py` and
`state_machine/tests/test_handoff.py`. Together they check camera cleanup on
failures, CV record forwarding/isolation, all seven demos repeated with and
without wall-clock pacing, and the actual CLI with logging enabled/disabled.
CLI tests redirect output to a temporary directory; they do not write repository
logs. Pacing tests replace sleep, so no real-time wait is needed.

From the repository root in WSL:

```bash
source ~/venvs/contextualai-cv/bin/activate
python -B -m pytest state_machine/tests/test_run_lifecycle.py state_machine/tests/test_handoff.py -v
python -B -m pytest tests motion_engine/tests state_machine/tests -q
```

Repeatability compares returned transitions, commands, vehicle feedback,
mission statuses, Safety events, and CV records. This establishes consistency
of the synthetic model, not Gazebo/PX4 integration or flight safety. Hosted CI
still checks the supported Python matrix independently of the local WSL run.
