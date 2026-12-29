
# MARS AFC — Developer Getting Started Guide

Welcome to the **MARS Active Flight Control (AFC)** firmware project.

This guide will help new team members set up their development environment, understand the project structure, and contribute code.

> **Status:** Work in progress. Need to review this markdown and add screenshots.

---

## 1. Project Overview

The AFC system controls the deployment of airbrakes on the MARS competition rocket to help achieve the target apogee, reads sensor data to accomplish this task, sends signals to activate drogue deployment and parachute deployment, and logs data + telemetry.

Our firmware is being developed in **C++** using **ESP-IDF** for the ESP32-S3 microcontroller.

### Design Goals

- **Modularity:** Separate flight-control algorithms from hardware-specific code.
- **Portability:** Support alternative sensors and microcontrollers.
- **Testability:** Run core algorithms on a desktop computer without flight hardware.
- **Safety:** Design for predictable behavior and fail-neutral operation.
- **Maintainability:** Keep code understandable and well documented.

For more details, see [Software Architecture](ARCHITECTURE.md).

## 2. Development Environment

### Required Software

| Tool | Purpose |
|---|---|
| Visual Studio Code | Code editor and development environment |
| Git | Version control |
| ESP-IDF | ESP32 firmware development framework |
| ESP-IDF VS Code Extension | Build, flash, and debug integration |
| Python | ESP-IDF tooling and development scripts |
| CMake | Build configuration |

### Installation

**TODO:** Add installation and configuration instructions.

**TODO:** Confirm the team's supported ESP-IDF version.

**TODO:** Add screenshots of the VS Code setup process.

Example screenshot:

`![VS Code setup](images/vscode-setup.png)`

## 3. Clone the Repository

Open VS Code and use:

**Source Control → Clone Repository**

Enter:

`https://github.com/EricnSD/mars-afc.git`

Choose a local directory and open the cloned repository.

Alternatively, use the command line:

```bash
git clone https://github.com/EricnSD/mars-afc.git
cd mars-afc
```

## 4. Project Structure

The following structure is preliminary and may change as development progresses.

```text
mars-afc/
├── docs/               # Documentation
├── firmware/           # ESP32-S3 firmware
├── legacy_code/        # Previous development work
├── simulation/         # Desktop simulation (planned)
├── tests/              # Automated tests (planned)
├── .gitignore
└── README.md
```

See [Software Architecture](ARCHITECTURE.md) for the proposed component boundaries.

## 5. Building the Firmware

**TODO:** Add verified ESP-IDF build instructions.

The expected workflow will include:

1. Open the firmware project in VS Code.
2. Select the ESP32-S3 target.
3. Configure the ESP-IDF environment.
4. Build the firmware.
5. Flash and monitor the device when hardware is available.

> **Note:** Firmware compilation can be tested without connecting an ESP32-S3 board. Flashing and hardware testing require the actual device.

## 6. Git and GitHub Workflow

We use feature branches to keep the `main` branch stable.

### Creating a Feature Branch

In VS Code:

1. Click the current branch name in the status bar.
2. Select **Create new branch**.
3. Enter a descriptive name, such as `feature/sensor-interface`.
4. Make your changes and commit them locally.

Equivalent command:

```bash
git switch -c feature/sensor-interface
```

### Committing and Publishing Changes

Use the VS Code Source Control panel to review, stage, and commit changes.

Publish your branch to GitHub when you're ready to share your work.

### Pull Requests and Squash Merging

Our preferred workflow is:

**Feature branch → Commits → Pull request → Review → Squash and merge**

Squash merging combines a feature branch's commits into one commit on `main`, keeping the project history organized.

> Frequent commits are encouraged! You do not need to squash commits manually before opening a pull request.

**TODO:** Add screenshots demonstrating branching, commits, pull requests, and merging.

## 7. Coding Guidelines

- Prefer readable, maintainable C++.
- Keep hardware-specific functionality separate from portable control algorithms.
- Document assumptions, units, and timing requirements.
- Add tests when practical.
- Avoid committing generated build files or machine-specific settings.
- Review changes affecting flight safety carefully.

**TODO:** Establish naming conventions, formatting rules, and testing requirements.

## 8. Troubleshooting

### ESP-IDF Is Not Recognized in PowerShell

The `idf.py` command may not be available in an ordinary PowerShell session.

Use the ESP-IDF-configured terminal or the ESP-IDF VS Code extension.

### CMake Cannot Find the Project

Verify that VS Code and the ESP-IDF extension are pointing to the correct firmware directory.

### Other Issues

**TODO:** Document common installation, build, and debugging problems.

## 9. Useful Resources

- [ESP-IDF Programming Guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/)
- [ESP-IDF VS Code Extension](https://github.com/espressif/vscode-esp-idf-extension)
- [Git Documentation](https://git-scm.com/doc)
- [GitHub Pull Request Guide](https://docs.github.com/en/pull-requests)
- [C4 Architecture Model](https://c4model.com/)

---

## 10. Next Steps

**TODO:** Add a first-build checklist.

**TODO:** Add a desktop simulation walkthrough.

**TODO:** Add hardware flashing and debugging procedures.

**TODO:** Add onboarding instructions for new contributors.
