# Module continuous integration

The workflows in [`.github/workflows/`](../.github/workflows/) test the existing
synthetic Python modules. Each workflow runs on Ubuntu 24.04 with Python 3.12
and 3.14. Relevant pull requests and pushes to `main` trigger the checks;
`workflow_dispatch` also permits manual runs once the workflow is on the default
branch. A feature-branch push alone does not trigger a run.

| Workflow | Existing coverage |
| --- | --- |
| CV CI | CV observation interface, perception, and benchmark tests |
| Motion CI | All tests under `motion_engine/tests`, including failure injection and trace checks |
| State Machine CI | Mission transitions, demos, and Motion/state-machine alignment |
| Safety CI | Policy, legacy decisions, concrete command checks, and the Motion adapter |
| Universal Log CI | Shared logger output, serialization, and Motion/CV logging interoperability |
| Docking CI | Alignment, phases, replay, hazard cancellation, and Safety policy/command checks |

Navigation has runnable tests in `tests/test_navigation.py`, but no current
workflow invokes that file. Motion CI covers waypoint execution separately.
Simulation, Hardware, and Electronics have no corresponding Python test suites.
These workflows do not install PX4, ROS, Gazebo, or external submodules.

Known trigger gaps: Motion CI omits `navigation/**` and `cv/**`; Safety CI omits
`state_machine/**`, `docking/**`, and `cv/**`, despite cross-module dependencies.
Correcting these filters and adding Navigation coverage is follow-up CI work.
A green scoped run does not mean every repository test executed.

## Dependencies and local reproduction

Docking CI installs the [CV requirements](../cv/requirements.txt) because its
Safety policy suite exercises the integrated run loop and synthetic camera.
The pytest-based jobs install [requirements-ci.txt](../requirements-ci.txt);
CV, Safety, and State Machine CI also install the CV requirements.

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

# Navigation (local check; not yet invoked by CI)
python -B -m pytest tests/test_navigation.py -v

# Motion
python -B -m pytest motion_engine/tests -v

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
workflow/configuration changes; the known gaps above still need correction.
When an import dependency moves, update the filters too. These are scoped checks: unrelated changes can skip a workflow.
Do not mark a path-filtered workflow as a universally required branch-protection
check without accounting for skipped runs. No branch protection is configured
by this change.
