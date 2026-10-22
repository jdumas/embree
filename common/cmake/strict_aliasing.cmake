## Copyright 2009-2026 Intel Corporation
## SPDX-License-Identifier: Apache-2.0

IF (EMBREE_STRICT_ALIASING)
  IF (EMBREE_SYCL_SUPPORT OR MSVC OR NOT CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$")
    MESSAGE(FATAL_ERROR "Strict-aliasing audit mode supports GNU-like GCC and Clang CPU builds only.")
  ENDIF()
  FOREACH(flags CMAKE_CXX_FLAGS CMAKE_CXX_FLAGS_RELEASE CMAKE_CXX_FLAGS_RELWITHDEBINFO CMAKE_CXX_FLAGS_DEBUG CMAKE_CXX_FLAGS_MINSIZEREL)
    IF ("${${flags}}" MATCHES "-fno-strict-aliasing|-Ofast|-ffast-math")
      MESSAGE(FATAL_ERROR "${flags} disables the strict-aliasing audit contract: ${${flags}}")
    ENDIF()
  ENDFOREACH()
  ADD_COMPILE_OPTIONS(-O3 -fstrict-aliasing)
  IF (CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    ADD_COMPILE_OPTIONS(-Wstrict-aliasing=3 -Werror=strict-aliasing)
  ELSE()
    MESSAGE(STATUS "Clang strict-aliasing optimization enabled; -Wstrict-aliasing is a compatibility no-op, not a diagnostic gate.")
  ENDIF()
ENDIF()
