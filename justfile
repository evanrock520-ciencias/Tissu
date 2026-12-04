set dotenv-path := ".env"

preset := env("TISSU_PRESET", env("PRESET", "headless-release"))

# List development commands.
default:
    @just --list

# Install development dependencies and Git hooks.
setup:
    uv sync --locked --no-install-project
    uv run --no-sync prek install

# List the CMake presets available on this host.
presets:
    uv run --no-sync cmake --list-presets=all

# Configure CMake in the project venv. Run `just setup` before the first build.
configure:
    uv run --no-sync cmake --preset {{quote(preset)}}

# Compile the configured preset.
build:
    uv run --no-sync cmake --build --preset {{quote(preset)}}

# Run C++ tests.
test-cpp:
    uv run --no-sync ctest --preset {{quote(preset)}}

# Run Python tests.
test-python:
    uv run --no-sync python -m pytest tests/python

# Run both test suites after building.
test: test-cpp test-python

# Run the project's hooks.
lint:
    uv run --no-sync prek run --all-files

alias format := lint
