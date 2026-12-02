// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <pybind11/pybind11.h>

namespace Tissu::Python {

void bind_core(pybind11::module_& m);
void bind_physics(pybind11::module_& m);
void bind_engine(pybind11::module_& m);
void bind_io(pybind11::module_& m);

#ifdef TISSU_HAS_VIEWER
void bind_viewer(pybind11::module_& m);
#endif

} // namespace Tissu::Python
