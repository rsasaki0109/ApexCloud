// SPDX-License-Identifier: MIT
#pragma once
// Library version. CMake's project(VERSION) must match; the `version` test
// checks it.
#define APEXCLOUD_VERSION_MAJOR 0
#define APEXCLOUD_VERSION_MINOR 1
#define APEXCLOUD_VERSION_PATCH 0
#define APEXCLOUD_VERSION_STRING "0.1.0"
// Single comparable number: major * 10000 + minor * 100 + patch.
#define APEXCLOUD_VERSION (APEXCLOUD_VERSION_MAJOR*10000+APEXCLOUD_VERSION_MINOR*100+APEXCLOUD_VERSION_PATCH)

namespace apexcloud {
struct Version {int major,minor,patch;};
inline constexpr Version version{APEXCLOUD_VERSION_MAJOR,APEXCLOUD_VERSION_MINOR,APEXCLOUD_VERSION_PATCH};
inline constexpr const char* version_string=APEXCLOUD_VERSION_STRING;
} // namespace apexcloud
