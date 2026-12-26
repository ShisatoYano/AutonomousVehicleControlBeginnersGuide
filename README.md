# AutonomousVehicleControlBeginnersGuide
[![Linux_CI](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/actions/workflows/Linux_CI.yml/badge.svg)](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/actions/workflows/Linux_CI.yml) [![Windows_CI](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/actions/workflows/Windows_CI.yml/badge.svg)](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/actions/workflows/Windows_CI.yml) [![MacOS_CI](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/actions/workflows/MacOS_CI.yml/badge.svg)](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/actions/workflows/MacOS_CI.yml) [![Book](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/actions/workflows/Book.yml/badge.svg)](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/) [![CodeFactor](https://www.codefactor.io/repository/github/shisatoyano/autonomousvehiclecontrolbeginnersguide/badge)](https://www.codefactor.io/repository/github/shisatoyano/autonomousvehiclecontrolbeginnersguide) [![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24722072.svg)](https://doi.org/10.5281/zenodo.24722072)

**Learn autonomous driving by building it.** Python simulations and an [open textbook](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/) of self-driving car algorithms (localization, mapping, path planning, path tracking, perception and control), and of the [software architecture](/doc/ARCHITECTURE.md) designed to connect them into one autonomous driving system.

[PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) shows each robotics algorithm on its own. This project builds one self-driving system and swaps the algorithms inside it. You can already see the idea in localization, where EKF, UKF and a particle filter drive the same course side by side, with the same motion model and GNSS noise settings; the other stages are moving into one shared system step by step (see the [roadmap](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/131)).

**[Read the book](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/)** · **[See all simulations](/doc/EXAMPLES.md)** · **[Quick Start](#quick-start)**

New book chapters and algorithms are listed in the [releases](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/releases). To get notified, click **Watch → Custom → Releases** at the top of this page.

<!-- The same demos as doc/banner.py, which draws the banner of the book's front page from them -->
<table>
  <tr>
    <td align="center" width="33%"><img src="src/simulations/localization/ekf_ukf_pf_comparison/ekf_ukf_pf_comparison.gif" alt="Localization: EKF vs UKF vs PF" width="260"><br><a href="https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/localization/index.html">Localization: EKF vs UKF vs PF</a></td>
    <td align="center" width="33%"><img src="src/simulations/path_tracking/mppi_path_tracking/mppi_path_tracking.gif" alt="Path tracking: MPPI" width="260"><br><a href="https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/optimal_control/mppi.html">Path tracking: MPPI</a></td>
    <td align="center" width="33%"><img src="src/simulations/path_planning/astar_hybrid_path_planning/astar_hybrid_navigate.gif" alt="Path planning: Hybrid A*" width="260"><br><a href="https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/path_planning/index.html">Path planning: Hybrid A*</a></td>
  </tr>
  <tr>
    <td align="center" width="33%"><img src="src/simulations/mapping/ndt_map_construction/ndt_map_construction.gif" alt="Mapping: NDT" width="260"><br><a href="https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/mapping/index.html">Mapping: NDT</a></td>
    <td align="center" width="33%"><img src="src/simulations/mapping/cost_grid_map_construction/cost_grid_map_construction.gif" alt="Mapping: cost map" width="260"><br><a href="https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/mapping/index.html">Mapping: cost map</a></td>
    <td align="center" width="33%"><img src="src/simulations/perception/point_cloud_rectangle_fitting/point_cloud_rectangle_fitting.gif" alt="Perception: rectangle fitting" width="260"><br><a href="https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/perception/index.html">Perception: rectangle fitting</a></td>
  </tr>
</table>

**Where to start**
- To learn control, read [3.1 Kinematic Bicycle Model](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/vehicle_model/kinematic_bicycle_model.html), then [4.2 Pure Pursuit](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/path_tracking/pure_pursuit.html) and [4.3 Stanley Controller](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/path_tracking/stanley.html).
- To learn estimation, read [3.1 Kinematic Bicycle Model](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/vehicle_model/kinematic_bicycle_model.html), then [6.2 Extended Kalman Filter (EKF)](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/localization/extended_kalman_filter.html), and compare it with UKF and a particle filter in [`ekf_ukf_pf_comparison`](/src/simulations/localization/ekf_ukf_pf_comparison).
- To just run something, follow the [Quick Start](#quick-start), then pick any simulation from [the gallery](/doc/EXAMPLES.md).


## Table of Contents
* [About This Project](#about-this-project)
* [Requirements](#requirements)
* [Quick Start](#quick-start)
* [Examples of Simulation](#examples-of-simulation)
* [The Book](#the-book)
* [License](#license)
* [Citing](#citing)
* [Use Case](#use-case)
* [Contribution](#contribution)
* [Support This Project](#support-this-project)
* [Author](#author)


## About This Project
Every algorithm is a small Python simulation with an animation, written to be easy to read rather than fast or complete. You can run each one with a single command, change its parameters and see what happens. Fork it and use it for studying, teaching or your own work.

Beyond single algorithms, the [architecture and roadmap](/doc/ARCHITECTURE.md) describe where the code is heading: stages that pass data to each other through small interfaces, so that one algorithm can be swapped for another, with the true state kept apart from the estimates. The code is moving there step by step.

### Where to Go Next
To run autonomous driving on real vehicles, look at [Autoware](https://autoware.org/), open-source autonomous driving software built on ROS 2. It has the same stages as this book, such as localization, perception, planning and control, and some of the algorithms here, such as Pure Pursuit and MPC, have counterparts there.


## Requirements
Choose one of the three setups in [Quick Start](#quick-start):

* A. Dev Container: Install [Docker](https://www.docker.com/) and [VS Code](https://code.visualstudio.com/) with the [Dev Containers extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers).
* B. Docker shell: Install [Docker](https://www.docker.com/).
* C. Local Python: Install [Python 3.14.x](https://www.python.org/) on Linux, Windows or macOS. Follow Quick Start to create a virtual environment and install the packages in [requirements.txt](/requirements.txt).

For options A and B, also set up an X server to display the animations (see the note in [Quick Start](#2-set-up-the-environment)).


## Quick Start
### 1. Clone This Repository
```bash
$ git clone https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide
$ cd AutonomousVehicleControlBeginnersGuide
```

### 2. Set Up the Environment
Choose one of the following options.

Note for options A and B: The container shows the animations through your host's X11 display.
* Linux: Allow local connections to your X server before starting the container. This setting is reset when you log out, so run it again after logging in (or run it automatically at login).
    ```bash
    $ xhost +local:
    ```
    This allows any local process on your machine to connect to your X server, so be careful on a shared machine.
* Windows / macOS: You need an X server that the container can connect to, such as [WSLg](https://github.com/microsoft/wslg) on WSL2 or [XQuartz](https://www.xquartz.org/) on macOS.

#### A. VS Code + Docker (Dev Container)
1. Install [Docker](https://www.docker.com/) and [VS Code](https://code.visualstudio.com/) with the [Dev Containers extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers)
2. Open this repository's folder in VS Code
3. Run `Dev Containers: Reopen in Container` from the Command Palette
4. All required libraries are installed automatically. Run the commands in the following steps in VS Code's terminal

#### B. Docker Only
1. Install [Docker](https://www.docker.com/)
2. Build and start the container, and then open a shell in it
    ```bash
    $ docker compose up -d --build
    $ docker compose exec simulation bash
    ```
3. Run the commands in the following steps in this shell. To stop the container, run `docker compose down` on your host


#### C. Local (Without Docker)
1. Install [Python 3.14.x](https://www.python.org/)
2. Create a virtual environment and install the required libraries
    * Linux / macOS:
        ```bash
        $ python3 -m venv .venv
        $ source .venv/bin/activate
        $ pip install -r requirements.txt
        ```
    * Windows (PowerShell):
        ```powershell
        > python -m venv .venv
        > .venv\Scripts\Activate.ps1
        > pip install -r requirements.txt
        ```

### 3. Run a Simulation
Each simulation runs with one command. For example, localization with an Extended Kalman Filter, where the vehicle estimates its position from sensor observations while following a course:
```bash
$ python src/simulations/localization/extended_kalman_filter_localization/extended_kalman_filter_localization.py
```
You can find all simulations in [doc/EXAMPLES.md](/doc/EXAMPLES.md).

To try one without installing anything, run the Pure Pursuit path tracking simulation in Google Colab: [![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/ShisatoYano/AutonomousVehicleControlBeginnersGuide/blob/main/notebooks/pure_pursuit_path_tracking.ipynb)

### 4. (Optional) Run Unit Tests
You can confirm that the environment is set up correctly by running the unit tests.
```bash
$ . run_test_suites.sh
```
On Windows without Docker, run `run_test_suites.bat` instead.

If this guide helped you understand an algorithm, consider giving the repository a star.


## Examples of Simulation
Every algorithm has a runnable simulation with an animated demo, in these categories: localization, mapping, path planning, path tracking, perception and course generation. The full list with the demo GIFs is generated from `src/simulations`: see [doc/EXAMPLES.md](/doc/EXAMPLES.md).


## The Book
The explanations are published as a free web book: **[https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/)**. Each chapter is planned to add one stage to the system and to explain the theory with equations and figures, show where each equation lives in the code, and suggest experiments to try. It is being written in the open (see the [documentation roadmap](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/165)). Comments and ideas are welcome in the [Book](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/discussions/categories/book) category of Discussions, and anyone can help write a chapter: see the [writing guide](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/WRITING_GUIDE.html).


## License
[MIT](/LICENSE)  


## Citing
If you use this project in your research or teaching, please cite it. Click "Cite this repository" on the right side of the repository page to get the citation in APA or BibTeX format, or see [CITATION.cff](/CITATION.cff). The DOI [10.5281/zenodo.24722072](https://doi.org/10.5281/zenodo.24722072) always points to the latest release; each release also has its own DOI on Zenodo, for citing the exact version you used.  


## Use Case
I started this project to teach myself how autonomous vehicles work by implementing their algorithms in Python. You can run the simulations to study an algorithm on your own, demonstrate it in class, or compare approaches for research and development.

### Used by
- [Vectioneer](https://vectioneer.com): an AGV path tracking demo by [Philippe Piatkiewitz](https://nl.linkedin.com/in/philippepiatkiewitz), built on the [Pure Pursuit code](/src/components/control/pure_pursuit/pure_pursuit_controller.py) with changes such as stopping and re-orienting at the last waypoint and driving backwards ([video](https://vimeo.com/1046921330))

If you use the project, share your paper, animation or video in [Show and tell](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/discussions/categories/show-and-tell).

### Listed in
- [Robotics Coursework](https://github.com/mithi/robotics-coursework), under "Hands-on and Blogs", tagged Fundamental Knowledge (Curated)
- [best-of-robot-simulators](https://github.com/knmcguire/best-of-robot-simulators), under "Robotic simulators in 2D"


## Contribution
Contributions are welcome, through issues or pull requests. Please read [how to contribute](/HOWTOCONTRIBUTE.md) first.  
Questions about the algorithms or the code are welcome in [Q&A](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/discussions/categories/q-a), and feedback on the book in [Book](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/discussions/categories/book).  
If you are looking for a place to start, see the [good first issues](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues?q=is%3Aissue%20state%3Aopen%20label%3A%22good%20first%20issue%22) and the [roadmap issue](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/131).  

[![Contributors to the Autonomous Vehicle Control Beginners Guide](https://contrib.rocks/image?repo=ShisatoYano/AutonomousVehicleControlBeginnersGuide)](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/graphs/contributors)


## Support This Project
This project is free and will stay free. If it helps you, you can support it through [GitHub Sponsors](https://github.com/sponsors/ShisatoYano). Your sponsorship pays for:
- Time to write the [web book](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/) ([#165](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/165))
- Time to add algorithms and grow the code into a full navigation system ([#131](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/131))
- Time to review pull requests and keep the project maintained

Sponsors are thanked by name on the book's [acknowledgments page](https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/ACKNOWLEDGMENTS.html) and, depending on the [tier](https://github.com/sponsors/ShisatoYano), also here in the README (corporate sponsors with their logo). Only public sponsors are listed; if you'd rather not be listed, just tell me. Sponsorship doesn't include individual support: questions are answered for everyone in [Q&A](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/discussions/categories/q-a).

### Sponsors
No sponsors yet. [Be the first one!](https://github.com/sponsors/ShisatoYano)

### Tools
Development tools are provided free of charge by JetBrains through their open source program.

[![JetBrains logo.](https://resources.jetbrains.com/storage/products/company/brand/logos/jetbrains.svg)](https://jb.gg/OpenSource)


## Author
[Shisato Yano](https://github.com/ShisatoYano)

[Blog](https://www.eureka-moments-blog.com/) · [X](https://x.com/4310sy) · [LinkedIn](https://www.linkedin.com/in/shisatoyano/)
