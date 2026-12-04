<div align="center">

[![CI](https://github.com/evanrock520-ciencias/Tissu/actions/workflows/ci.yml/badge.svg)](https://github.com/evanrock520-ciencias/Tissu/actions/workflows/ci.yml)
[![Release](https://github.com/evanrock520-ciencias/Tissu/actions/workflows/release.yml/badge.svg?event=release)](https://github.com/evanrock520-ciencias/Tissu/actions/workflows/release.yml)
[![PyPI version](https://img.shields.io/pypi/v/pytissu.svg)](https://pypi.org/project/pytissu/)
![Blender](https://img.shields.io/badge/-Blender-333333?style=flat&logo=blender)

</div>

# Tissu

[Documentation](https://evanrock520-ciencias.github.io/Tissu/) ·
[Quickstart](https://evanrock520-ciencias.github.io/Tissu/getting_started/)

**Tissu** is a C++ cloth simulation SDK designed to integrate seamlessly into Digital Content Creation (DCC) tools such
as Blender. It was developed to make high-fidelity cloth simulation as accessible as possible for technical artists and
developers.

By combining a high-performance **C++ core** with a flexible **Python API**, Tissu lets you script complex simulations
with the simplicity of Python and the velocity of C++.

![Hero](docs/assets/videos/blender/demo_blender_hero.webp)

## Table of Contents

- [Features](#features)
- [How To Use](#how-to-use)
- [Real-time Viewer](#real-time-viewer)
- [Requirements](#requirements)
- [Supported Operating Systems](#supported-operating-systems)
- [Build and Installation](#build-and-installation)
- [Development and Testing](#development-and-testing)
- [Technical Documentation](#technical-documentation)
- [License](#license)

---

## Features

Tissu includes the following features:

- **IO**
  - Alembic exportation (`.abc`)
  - Wavefront `.obj` importation and exportation
  - State serialization (`.tissu`)
  - Scene loader and exporter (`.json`)
  - Material presets loader (`.json`)

- **Physics (XPBD Solver)**
  - Distance constraint
  - Bending constraint
  - Volume constraint
  - Pin constraint
  - Stitch Constraint
  - Broad-phase collision detection via Spatial Hash
  - Sphere, capsule and plane colliders
  - Mesh colliders
  - Kinematic Colliders
  - Self-collision detection
  - Gravity force
  - Aerodynamic force

- **Python API**
  - Full simulation scripting via `tissu` Python package
  - Event scheduling

### Coming Soon

Features planned for future releases:

- USD exportation

The ultimate goal of **Tissu** is to become a Blender add-on.

---

## How To Use

Let's script a cloth falling onto a sphere collider. The following example demonstrates how to set up a simulation, add
constraints, schedule events, and export the result.

```python
from tissu import Simulation

# 1. Initialize the simulation environment
sim = Simulation(substeps=10, iterations=3, thickness=0.05)

# 2. Create a cloth grid
curtain = sim.create_grid(
    name="curtain",
    rows=80,
    cols=80,
    spacing=0.05,
    material="silk"
)

# Pin the top corners to initially hold the curtain in place
curtain.pin_top_corners()

# 3. Add a sphere collider
# (name, initial position, radius, friction)
ball = sim.add_sphere('ball', [2.0, 0.0, 0.0], 1.0, 0.5)


# 4. Schedule an event: Unpin the curtain at frame 40 so it falls
@sim.on_frame(40)
def unpin(sim):
    curtain.unpin()


# 5. Run the simulation and export the result directly to Alembic
output = "data/animations/cloth_on_sphere.abc"
sim.bake_alembic(
    filepath=output,
    start_frame=1,
    end_frame=240,
    fps=60
)
```

---

## Real-time Viewer

Tissu comes with a built-in OpenGL viewer for real-time visualization. If you install **Tissu** with viewer support, you
can preview your simulation before baking.

Instead of calling `sim.bake_alembic()`, simply launch the interactive viewer.

```python
sim.view()
```

The viewer includes an integrated ImGui control panel to manage the simulation on the fly. From here, you can:

- Load Scenes, Materials, and Physics presets
- Adjust Shader and World parameters
- Tune Solver parameters in real-time
- Monitor performance statistics

![Viewer](docs/assets/videos/viewer/demo_viewer_preview.gif)

### Keybindings

- <kbd>G</kbd> : Take a state snapshot (.tissu files)
- <kbd>S</kbd> : Take a geometry snapshot (.obj files)
- <kbd>R</kbd> : Reset the simulation
- <kbd>Space</kbd> : Play / Pause the simulation
- <kbd>Left Click</kbd> : Grab and interact with particles manually

---

## Requirements

These dependencies must be installed on your system before building the project:

- CMake ($\ge$ 3.29) and Ninja (for preset builds)
- C++ Compiler with C++17 support (GCC, Clang, or MSVC)
- OpenMP

### Python Requirements

To build and use `tissu`, you need:

- Python ($\ge$ 3.10)
- Build backend: scikit-build-core (installed automatically when building the package)
- The simulation requires `numpy` and `tqdm`.
- For plots and GIF export, install `matplotlib` and `imageio` with `pip install 'pytissu[viz]'`.
- Development tools: mypy, pytest, and prek via the `dev` dependency group

> Python dependencies are automatically handled if you install the package via `pip install .`

### Fetched Dependencies (Core)

These dependencies are automatically downloaded and built by CMake via `FetchContent`:

- [Eigen](https://gitlab.com/libeigen/eigen) (3.4.0)
- [tinyobjloader](https://github.com/tinyobjloader/tinyobjloader)
- [nlohmann/json](https://github.com/nlohmann/json) (v3.11.3)
- [pybind11](https://github.com/pybind/pybind11) (v3.1.0)
- [Alembic](https://github.com/alembic/alembic) (1.8.11)
- [Imath](https://github.com/AcademySoftwareFoundation/Imath)
- [GoogleTest](https://github.com/google/googletest) (v1.15.2) - *For testing*
- [Google Benchmark](https://github.com/google/benchmark) (v1.9.1) - *For benchmarking*

### Standalone Viewer Requirements (Optional)

If the build includes the **standalone viewer** (`TISSU_BUILD_VIEWER=ON`), the following additional dependencies apply:

**System Requirements:**

- **OpenGL** (System graphics libraries)
- **Threads** (Standard OS threading support)

**Fetched Dependencies (Handled by CMake):**

- [GLFW](https://github.com/glfw/glfw) (3.3.8)
- [GLAD](https://github.com/Dav1dde/glad) (v2.0.8, Core 4.6)
- [ImGui](https://github.com/ocornut/imgui) (v1.91.5 - Docking branch)

---

## Supported Operating Systems

- **Linux:** Supported and tested (On Fedora)
- **macOS:** Tested
- **Windows:** Supported and tested.

---

## Build and Installation

### PyPI Version

A precompiled library (without viewer) is available on **PyPI**.

```bash
pip install pytissu
```


### 1. Clone Repository

Cloning the repository is as simple as

```bash
git clone https://github.com/evanrock520-ciencias/Tissu.git
cd Tissu
```

### 2. Install from Source

The Python build backend compiles the native extension and generates its type
stubs with the headless `package` preset:

```bash
pip install .
```

For an editable Python development installation, use `uv sync`. To install
the dependencies for a direct CMake build, use `uv sync --no-install-project`.

### 3. Build the Native SDK (Optional)

Use the shared CMake presets to build the SDK. For a Linux headless Release
build with mold and ccache installed:

```bash
cmake --preset linux-release
cmake --build --preset linux-release --parallel 2
```

To configure, build and run the C++ tests together, use
`cmake --workflow --preset linux-release`.

Use `macos-release` on macOS, `windows-release` from an MSVC developer shell on
Windows, or `headless-release` for a portable build without mold or ccache.
`viewer-release` includes the OpenGL viewer. See the
[build guide](docs/core/build_and_development.md) for prerequisites, Python
environment selection and all presets.

---

## Development and Testing

Tissu includes a test suite for both **C++** and **Python**

- **C++ Tests:** Powered by Google Test (`tests/`)
- **Python Tests:** Powered by Pytest (`tests/python/`).
- **Benchmarks:** Powered by Google Benchmark (`benchmarks/`).

After building a preset and installing the Python package, run C++ and Python
tests (substitute your chosen preset):

```bash
ctest --preset linux-release
python -m pytest tests/python
```

---

## Technical Documentation

Technical documentation is currently a work in progress. It is expected to include:

- [Architecture overview](docs/core/architecture.md)
- [Physics & math reference](docs/core/physics_and_math.md)
- [Python API reference](docs/python/index.md)
- [Build & development guide](docs/core/build_and_development.md)

> Almost all pages may be incomplete or missing content.

---

## License

This project is licensed under the Apache 2.0 License - see the [LICENSE](LICENSE) file for details.

## Gallery

![On Sphere](docs/assets/videos/blender/demo_blender_on_sphere.gif)
