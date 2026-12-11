# Phase-0 Autonomous MicroDrone Wildlife Deterrence System

### CONTEXTUAL·AI SYSTEMS — RCOS Fall 2026

![CONTEXTUAL·AI SYSTEMS Logo](assets/banner/ContextualAI%20logo.png)

---

## Recruitment materials

- [RPI Recruitment Follow-Up Presentation (PDF)](assets/presentations/RPI_Recruitment_Follow_Up_Presentation.pdf)
- [Student Engineering Packet V3 (PDF)](docs/STUDENT%20ENGINEERING%20PACKET%20V3.pdf)
- [Student Engineering Packet V3 (DOCX)](docs/STUDENT%20ENGINEERING%20PACKET%20V3.docx)

The engineering packet and recruitment materials provide broader project
context. [START_HERE.md](START_HERE.md) is authoritative for the current
semester scope.

## Project scope

Phase 0 provides a runnable Python synthetic loop connecting prescribed CV
observations, Safety, Docking, and kinematic Motion through the state-machine
coordinator. Separately, CV implements image-based ArUco detection, pose estimation,
tracking, and benchmarks. The coordinator does not yet consume that pixel pipeline
or issue Navigation tracking targets. PX4, ROS 2, and Gazebo are not integrated.

See [START_HERE.md](START_HERE.md) for scope and handoff criteria, and
[INTEGRATION_README.md](INTEGRATION_README.md) for ownership, the architecture
diagram, shared conventions, and implementation gaps.

## Repository structure

```text
Phase0-MicroDrone/
├── assets/                 # Recruitment materials and project images
├── cv/                     # Fixtures, pixel perception, tracking, benchmarks
├── docking/                # Docking state and controller
├── docs/                   # Engineering packet and archived READMEs
├── motion_engine/          # Motion contract, stub, and synthetic data
├── navigation/             # Navigation: tracking standoff and route helpers
├── safety_layer/           # Safety policy and command checks
├── simulation/             # Simulation workstream documentation
├── state_machine/          # Mission transitions and scripted demo
├── tests/                  # Component tests
├── universal_log/          # Structured log helper
├── INTEGRATION_README.md   # Shared-loop contract and implementation status
└── START_HERE.md           # Authoritative Phase 0 scope
```

The architecture image is [Drone Centric Architecture](assets/architecture/Drone%20Centric%20Architecture.png).

## Getting started

From a Linux/WSL terminal:

```bash
git clone https://github.com/contextualai-systems/Phase0-MicroDrone.git
cd Phase0-MicroDrone
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-ci.txt -r cv/requirements.txt
python -m state_machine.run_loop full_cycle --no-log
```

If you already use the WSL CV environment, activate it with
`source ~/venvs/contextualai-cv/bin/activate` instead of creating `.venv`.
Run commands from the repository root.

The demo prints transitions and takes about ten seconds. Omit `--no-log` to write
shared logs under the Git-ignored `universal_log/logs/` directory. The demo uses
scripted world inputs and kinematic vehicle movement, not a flight simulator.

For all test commands and current CI coverage, see [docs/CI.md](docs/CI.md).
For visual perception and tracking playback, see the [CV guide](cv/README.md).
For other demos and returned records, see the [coordinator guide](state_machine/README.md#running).

## Contributing

Module test workflows and local commands: [CI guide](docs/CI.md).

Fork the repository, create a feature branch, and submit a pull request. Follow
the contribution guidance in [CONTRIBUTING.md](CONTRIBUTING.md). Run relevant
synthetic tests for changes to safety or movement behavior; simulation results
are not evidence of physical-flight safety.

## RCOS workstreams

- Computer Vision
- Motion Engine
- Navigation
- Safety Layer
- Docking
- Simulation and integration

## Contact

**Jeffrey N. Barat**
Founder — CONTEXTUAL·AI SYSTEMS

RPI RCOS Project Lead

Palm Beach Gardens, FL
