# Copyright 2026 Wuji Technology
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

cmake_minimum_required(VERSION 3.20)

foreach(required_variable VENDOR_SOURCE_DIR TEST_WORK_DIR Python3_EXECUTABLE)
  if(NOT DEFINED ${required_variable})
    message(FATAL_ERROR "${required_variable} is required")
  endif()
endforeach()

file(REMOVE_RECURSE "${TEST_WORK_DIR}")
set(sdk_root "${TEST_WORK_DIR}/sdk")
file(MAKE_DIRECTORY "${sdk_root}/include" "${sdk_root}/lib")
# Inspection is mocked so both target architectures can be tested on any host.
file(WRITE "${sdk_root}/include/wuji_sdk.h" "/* test SDK header */\n")
file(WRITE "${sdk_root}/lib/libwuji_sdk_c.so" "test SDK library\n")
file(WRITE "${sdk_root}/LICENSE" "test SDK license\n")

set(readelf_mock "${TEST_WORK_DIR}/readelf")
file(WRITE "${readelf_mock}" [=[#!/bin/sh
if [ "$LC_ALL" = C ]; then
  printf '  Machine:  %s\n' "$WUJI_TEST_MACHINE"
else
  printf '  系统架构:  %s\n' "$WUJI_TEST_MACHINE"
fi
]=])
set(nm_mock "${TEST_WORK_DIR}/nm")
file(WRITE "${nm_mock}" [=[#!/bin/sh
if [ "$LC_ALL" != C ]; then
  echo 'nm inspection must also use the C locale' >&2
  exit 1
fi
printf '00000000 T wuji_version\n'
]=])
file(CHMOD "${readelf_mock}" "${nm_mock}"
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE
    WORLD_READ WORLD_EXECUTE)

function(check_architecture case_name processor machine expect_success)
  execute_process(
    COMMAND
      "${CMAKE_COMMAND}" -E env
      LANG=zh_CN.UTF-8 LANGUAGE=zh_CN:zh:en_US:en LC_ALL=C.UTF-8
      "WUJI_TEST_MACHINE=${machine}"
      "${CMAKE_COMMAND}"
      -S "${VENDOR_SOURCE_DIR}"
      -B "${TEST_WORK_DIR}/${case_name}"
      -DBUILD_TESTING=OFF
      "-DPython3_EXECUTABLE=${Python3_EXECUTABLE}"
      -DCMAKE_SYSTEM_NAME=Linux
      "-DCMAKE_SYSTEM_PROCESSOR=${processor}"
      "-DWUJI_SDK_ROOT=${sdk_root}"
      "-D_wuji_sdk_readelf=${readelf_mock}"
      "-D_wuji_sdk_nm=${nm_mock}"
    RESULT_VARIABLE configure_result
    OUTPUT_VARIABLE configure_output
    ERROR_VARIABLE configure_error)
  if(expect_success)
    if(NOT configure_result EQUAL 0)
      message(FATAL_ERROR
        "${case_name} failed:\n${configure_output}${configure_error}")
    endif()
  else()
    if(configure_result EQUAL 0)
      message(FATAL_ERROR "${case_name} accepted the wrong architecture")
    endif()
    if(NOT configure_error MATCHES
        "Wuji SDK library architecture does not match ${processor}")
      message(FATAL_ERROR
        "${case_name} failed for the wrong reason:\n${configure_output}${configure_error}")
    endif()
  endif()
endfunction()

check_architecture(x86_64_locale x86_64 "Advanced Micro Devices X86-64" TRUE)
check_architecture(aarch64_locale aarch64 "AArch64" TRUE)
check_architecture(x86_64_mismatch x86_64 "AArch64" FALSE)
check_architecture(aarch64_mismatch aarch64 "Advanced Micro Devices X86-64" FALSE)
message(STATUS "Localized SDK inspection and architecture rejection verified")
