// Copyright 2009-2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "platform.h"
#include <cstring>
#include <type_traits>

namespace embree
{
  template<typename To, typename From>
  __forceinline To bit_cast(const From& from)
  {
    static_assert(sizeof(To) == sizeof(From), "bit_cast requires equal sizes");
    static_assert(std::is_trivially_copyable<From>::value, "bit_cast requires a trivially copyable source");
    static_assert(std::is_trivially_copyable<To>::value, "bit_cast requires a trivially copyable destination");
    To to;
    std::memcpy(&to, &from, sizeof(to));
    return to;
  }
}
