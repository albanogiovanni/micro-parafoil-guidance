#ifndef QOCO_CONFIG_H
#define QOCO_CONFIG_H

// Pre-generated for parafoil_guidance (upstream generates it with CMake from
// configure/qoco_config.h.in). See PATCHES.md.

// Version Macros
#define QOCO_VERSION_MAJOR 0
#define QOCO_VERSION_MINOR 3
#define QOCO_VERSION_PATCH 2
#define QOCO_VERSION "0.3.2"

// No OS macro (IS_LINUX/IS_MACOS/IS_WINDOWS): QOCO uses the empty timer in
// src/timer_none.c on every platform.

// Single precision everywhere.
#define QOCO_SINGLE_PRECISION

// Every allocation goes through qoco_custom_malloc/calloc/free, which
// parafoil_guidance implements in src/heap.c to measure peak memory.
#define QOCO_CUSTOM_ALLOCATOR

#endif // #ifndef QOCO_CONFIG_H
