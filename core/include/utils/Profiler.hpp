// Copyright 2026 Evan M.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#ifdef TISSU_ENABLE_TRACY
#include <tracy/Tracy.hpp>
#define TISSU_PROFILE_ZONE(name) ZoneScopedN(name)
#else
#define TISSU_PROFILE_ZONE(name) static_cast<void>(0)
#endif
