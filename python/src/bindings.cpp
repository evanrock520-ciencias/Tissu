// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#include "bindings.hpp"

PYBIND11_MODULE(_cloth_sdk_core, m) {
    m.doc() = "Tissu: Professional XPBD Simulation Engine";

    Tissu::Python::bind_core(m);
    Tissu::Python::bind_physics(m);
    Tissu::Python::bind_engine(m);
    Tissu::Python::bind_io(m);
#ifdef TISSU_HAS_VIEWER
    Tissu::Python::bind_viewer(m);
#endif
}
