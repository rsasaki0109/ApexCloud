// SPDX-License-Identifier: MIT
// The version header must agree with CMake's project(VERSION), passed in as
// APEXCLOUD_EXPECTED_* definitions, and the umbrella header must expose it.
#include <apexcloud/apexcloud.hpp>
#include <cstring>
#include <iostream>
#include <string>

int main() {
  int failures=0;
  auto check=[&](bool ok,const char* what){if(!ok){std::cerr<<"version check failed: "<<what<<'\n';++failures;}};
  check(apexcloud::version.major==APEXCLOUD_EXPECTED_MAJOR,"major");
  check(apexcloud::version.minor==APEXCLOUD_EXPECTED_MINOR,"minor");
  check(apexcloud::version.patch==APEXCLOUD_EXPECTED_PATCH,"patch");
  const std::string expected=std::to_string(APEXCLOUD_EXPECTED_MAJOR)+"."+std::to_string(APEXCLOUD_EXPECTED_MINOR)+"."+
                             std::to_string(APEXCLOUD_EXPECTED_PATCH);
  check(expected==apexcloud::version_string,"string");
  check(std::strcmp(APEXCLOUD_VERSION_STRING,apexcloud::version_string)==0,"macro string");
  check(APEXCLOUD_VERSION==APEXCLOUD_EXPECTED_MAJOR*10000+APEXCLOUD_EXPECTED_MINOR*100+APEXCLOUD_EXPECTED_PATCH,"number");
  static_assert(APEXCLOUD_VERSION_MINOR<100&&APEXCLOUD_VERSION_PATCH<100,"APEXCLOUD_VERSION packs minor and patch in two digits");
  return failures==0?0:1;
}
