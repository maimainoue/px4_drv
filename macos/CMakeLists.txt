cmake_minimum_required(VERSION 3.15)
project(DriverHost_PX4_macOS CXX C)

# ---------------------------------------------------------------------------
# Compiler settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

# ---------------------------------------------------------------------------
# Find libusb-1.0
# Use pkg-config first, fall back to Homebrew/MacPorts paths.
# ---------------------------------------------------------------------------
find_package(PkgConfig QUIET)
if(PKG_CONFIG_FOUND)
    pkg_check_modules(LIBUSB libusb-1.0)
endif()

if(NOT LIBUSB_FOUND)
    # Homebrew (both Intel and Apple Silicon)
    foreach(BREW_PREFIX /opt/homebrew /usr/local)
        if(EXISTS "${BREW_PREFIX}/include/libusb-1.0/libusb.h")
            set(LIBUSB_INCLUDE_DIRS "${BREW_PREFIX}/include/libusb-1.0")
            set(LIBUSB_LIBRARIES    "${BREW_PREFIX}/lib/libusb-1.0.dylib")
            set(LIBUSB_FOUND TRUE)
            break()
        endif()
    endforeach()
endif()

if(NOT LIBUSB_FOUND)
    message(FATAL_ERROR
        "libusb-1.0 not found.\n"
        "Install it with:  brew install libusb  (macOS) / apt install libusb-1.0-0-dev  (Linux)")
endif()

# ---------------------------------------------------------------------------
# OS ごとのリンク指定。macOS は libusb が内部で使う IOKit と PC/SC のフレームワーク、
# Linux (ユーザーランド版の確認用) は pcsc-lite を使う。
# ---------------------------------------------------------------------------
# 共有ソース (driver/common、host/) は、カーネル (__linux__ かつ PX4_USERLAND なし) と
# libusb のユーザーランド (__APPLE__ または PX4_USERLAND) を、このマクロで見分ける。
add_compile_definitions(PX4_USERLAND=1)

if(APPLE)
    set(PX4_PLATFORM_LIBS "-framework CoreFoundation" "-framework IOKit")
    set(PX4_PCSC_LIBS "-framework PCSC")
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(PX4_PLATFORM_LIBS "")
    pkg_check_modules(PCSCLITE REQUIRED libpcsclite)
    set(PX4_PCSC_LIBS ${PCSCLITE_LIBRARIES})
    include_directories(${PCSCLITE_INCLUDE_DIRS})
else()
    message(FATAL_ERROR "macos/CMakeLists.txt: 未対応の OS (${CMAKE_SYSTEM_NAME})")
endif()

# ---------------------------------------------------------------------------
# Root of the repo (parent of this directory)
# ---------------------------------------------------------------------------
get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

set(MACOS_SRC     "${CMAKE_CURRENT_SOURCE_DIR}/src")
set(WINUSB_SRC    "${REPO_ROOT}/winusb/src")
set(DRIVER_DIR    "${REPO_ROOT}/driver")
set(HOST_SRC      "${REPO_ROOT}/host")

# ---------------------------------------------------------------------------
# Include paths (order matters – macOS overrides come first)
# ---------------------------------------------------------------------------
include_directories(
    "${MACOS_SRC}/DriverHost_PX4"       # macOS-specific headers (device_notifier, etc.)
    "${MACOS_SRC}/common"               # macOS-specific config/util/guid_compat
    "${MACOS_SRC}/include"              # Fake Windows headers (windows.h, guiddef.h, …)
    "${HOST_SRC}/core"                 # Shared host core headers
    "${HOST_SRC}/devices"              # Shared device classes
    "${HOST_SRC}/common"               # Shared host headers (command.hpp, type.hpp, ...)
    "${WINUSB_SRC}/DriverHost_PX4"      # WinUSB-only headers still shared (none expected)
    "${WINUSB_SRC}/common"              # Shared common headers (command.hpp, type.hpp, …)
    "${DRIVER_DIR}/common/include"
    "${DRIVER_DIR}/common/bridge"
    "${DRIVER_DIR}/common/demod"
    "${DRIVER_DIR}/common/tuner"
    "${DRIVER_DIR}/common/ts"
    "${DRIVER_DIR}/common/signal"
    "${DRIVER_DIR}/common/torne"
    "${DRIVER_DIR}/common/xz"
    "${DRIVER_DIR}/common/dt295"
    "${DRIVER_DIR}/common/mb86"
    "${DRIVER_DIR}/common/hz2w"
    "${DRIVER_DIR}/common/asie5606"
    "${DRIVER_DIR}/common/asv5211"
    "${DRIVER_DIR}/common/ut100b"
    "${DRIVER_DIR}/common/mactv"
    "${DRIVER_DIR}/common/dth11"
    "${DRIVER_DIR}/common/dt181"
    "${DRIVER_DIR}/common/fz"
    "${DRIVER_DIR}/common/tbs5530"
    "${DRIVER_DIR}/common/t2hybrid"
    "${LIBUSB_INCLUDE_DIRS}"
)

# ---------------------------------------------------------------------------
# Compile definitions
# ---------------------------------------------------------------------------
add_compile_definitions(
    $<$<CONFIG:Debug>:_DEBUG>
)

# Suppress noisy warnings from code that was written for MSVC
add_compile_options(
    -Wno-multichar
    -Wno-deprecated-declarations
    -Wno-nontrivial-memcall
    -Wno-switch
)

# Force-include misc_posix.h for all C++ translation units so that shared
# winusb files (device_definition_set.cpp, etc.) get the MSVC safe-string
# stubs (swprintf_s, wcscat_s, …) even when they don't include misc_win.h.
add_compile_options(
    $<$<COMPILE_LANGUAGE:CXX>:-include${MACOS_SRC}/DriverHost_PX4/misc_posix.h>
)

# ---------------------------------------------------------------------------
# Source files
# ---------------------------------------------------------------------------

# macOS-specific C sources
set(MACOS_C_SRCS
    "${MACOS_SRC}/common/msg.c"
    "${HOST_SRC}/common/msg_log.c"
    "${MACOS_SRC}/DriverHost_PX4/misc_posix.c"
    "${MACOS_SRC}/DriverHost_PX4/itedtv_bus_libusb.c"
)

# macOS-specific C++ sources
set(MACOS_CXX_SRCS
    "${MACOS_SRC}/common/config.cpp"
    "${MACOS_SRC}/common/util.cpp"
    "${MACOS_SRC}/common/pipe.cpp"
    "${MACOS_SRC}/DriverHost_PX4/device_base.cpp"
    "${MACOS_SRC}/DriverHost_PX4/device_notifier.cpp"
    "${MACOS_SRC}/DriverHost_PX4/device_manager.cpp"
    "${MACOS_SRC}/DriverHost_PX4/pipe_server.cpp"
    "${HOST_SRC}/core/ctrl_server.cpp"
    "${HOST_SRC}/core/stream_server.cpp"
    "${MACOS_SRC}/DriverHost_PX4/driver_host.cpp"
    "${MACOS_SRC}/DriverHost_PX4/main.cpp"
)

# Shared device-logic C++ sources (compiled from the winusb tree)
set(SHARED_CXX_SRCS
    "${HOST_SRC}/devices/px4_device.cpp"
    "${HOST_SRC}/devices/pxmlt_device.cpp"
    "${HOST_SRC}/devices/t230c_device.cpp"
    "${HOST_SRC}/devices/t230c_protocol.cpp"
    "${HOST_SRC}/core/ts_stream_diagnostics.cpp"
    "${HOST_SRC}/devices/t230c_silicon.cpp"
    "${HOST_SRC}/devices/siano_device.cpp"
    "${HOST_SRC}/devices/siano_protocol.cpp"
    "${HOST_SRC}/devices/siano_wire.cpp"
    "${HOST_SRC}/devices/torne_device.cpp"
    "${HOST_SRC}/devices/xz_device.cpp"
    "${HOST_SRC}/devices/dt295_device.cpp"
    "${HOST_SRC}/devices/asv5211_loader_device.cpp"
    "${HOST_SRC}/devices/hz2w_device.cpp"
    "${HOST_SRC}/devices/ut100b_device.cpp"
    "${HOST_SRC}/devices/mactv_device.cpp"
    "${HOST_SRC}/devices/dth11_device.cpp"
    "${HOST_SRC}/devices/dt181_device.cpp"
    "${HOST_SRC}/devices/dt181_card_link.cpp"
    "${HOST_SRC}/devices/dt181_parity_fix.cpp"
    "${HOST_SRC}/devices/fz_device.cpp"
    "${HOST_SRC}/devices/t2hybrid_device.cpp"
    "${HOST_SRC}/devices/tbs5530_device.cpp"
    "${HOST_SRC}/devices/xcode_card_device.cpp"
    "${HOST_SRC}/devices/isdb2056_device.cpp"
    "${HOST_SRC}/devices/isdbt2071_device.cpp"
    "${HOST_SRC}/core/receiver_base.cpp"
    "${HOST_SRC}/core/ts_stats.cpp"
    "${HOST_SRC}/core/usb_history.cpp"
    "${HOST_SRC}/core/receiver_manager.cpp"
    "${HOST_SRC}/core/device_definition_set.cpp"
    "${HOST_SRC}/core/device_factory.cpp"
    "${HOST_SRC}/core/ringbuffer.cpp"
    "${HOST_SRC}/core/server_base.cpp"
    "${HOST_SRC}/core/smart_card.cpp"
    "${HOST_SRC}/core/card_server.cpp"
)

# ITE IT930x / tuner driver C sources (shared with Linux kernel module)
set(DRIVER_C_SRCS
    "${DRIVER_DIR}/common/bridge/it930x.c"
    "${DRIVER_DIR}/common/bridge/siano_wire_core.c"
    "${DRIVER_DIR}/common/bridge/t230c_usb.c"
    "${DRIVER_DIR}/common/torne/torne_bridge.c"
    "${DRIVER_DIR}/common/torne/torne_card.c"
    # GV-MVP/XZ 系と torne は MB86 共通層 (boot0 直接方式) へ差し替え済み。旧 common/xz と
    # torne_dib は自動試験 (xz_core_test / torne_core_test 等) が参照するため、ファイル自体は残してある。
    "${DRIVER_DIR}/common/mb86/xz_target.c"
    "${DRIVER_DIR}/common/mb86/xz_board.c"
    "${DRIVER_DIR}/common/mb86/xz_frontend.c"
    "${DRIVER_DIR}/common/mb86/xz_mailbox.c"
    "${DRIVER_DIR}/common/mb86/torne_target.c"
    "${DRIVER_DIR}/common/mb86/torne_board.c"
    "${DRIVER_DIR}/common/mb86/torne_frontend.c"
    "${DRIVER_DIR}/common/mb86/torne_mailbox.c"
    # PIX-DT295 / DT195 は MB86 共通層 (boot0 直接方式) へ差し替え済み。旧 common/dt295 は
    # 自動試験 (dt295_core_test / dt295_card_uart_test) が参照するため、ファイル自体は残してある。
    "${DRIVER_DIR}/common/mb86/mb86_link.c"
    "${DRIVER_DIR}/common/mb86/mb86_program.c"
    "${DRIVER_DIR}/common/mb86/mb86_i2c.c"
    "${DRIVER_DIR}/common/mb86/mb86_card.c"
    "${DRIVER_DIR}/common/mb86/dt295_target.c"
    "${DRIVER_DIR}/common/mb86/dt295_board.c"
    "${DRIVER_DIR}/common/mb86/dt295_frontend.c"
    "${DRIVER_DIR}/common/asv5211/asv5211.c"
    "${DRIVER_DIR}/common/hz2w/hz2w_core.c"
    "${DRIVER_DIR}/common/hz2w/hz2w_card.c"
    "${DRIVER_DIR}/common/hz2w/hz2w_auth.c"
    "${DRIVER_DIR}/common/hz2w/hz2w_rx.c"
    "${DRIVER_DIR}/common/ut100b/ut100b_core.c"
    "${DRIVER_DIR}/common/mactv/mactv_core.c"
    "${DRIVER_DIR}/common/asie5606/asie5606_stream.c"
    "${DRIVER_DIR}/common/dth11/dth11_core.c"
    "${DRIVER_DIR}/common/dth11/dth11_crypto.c"
    "${DRIVER_DIR}/common/dth11/dth11_ec.c"
    "${DRIVER_DIR}/common/dth11/dth11_appkeys.c"
    "${DRIVER_DIR}/common/dth11/dth11_cepm.c"
    "${DRIVER_DIR}/common/dth11/dth11_psi.c"
    "${DRIVER_DIR}/common/dt181/dt181_core.c"
    "${DRIVER_DIR}/common/dt181/dt181_crypto.c"
    "${DRIVER_DIR}/common/dt181/dt181_ts.c"
    # GV-MVP/FZ 系と GV-M2TV は MB86 共通層 (boot0 直接方式) へ差し替え済み。旧 common/fz は
    # 自動試験 (fz_core_test / fz_card_link_test 等) が参照するため、ファイル自体は残してある。
    "${DRIVER_DIR}/common/mb86/fz_target.c"
    "${DRIVER_DIR}/common/mb86/fz_board.c"
    "${DRIVER_DIR}/common/mb86/fz_frontend.c"
    "${DRIVER_DIR}/common/tbs5530/tbs5530_core.c"
    "${DRIVER_DIR}/common/bridge/cx23102.c"
    "${DRIVER_DIR}/common/tuner/r828d.c"
    "${DRIVER_DIR}/common/demod/mn88473.c"
    "${DRIVER_DIR}/common/t2hybrid/t2hybrid_core.c"
    "${DRIVER_DIR}/common/signal/signal_stat.c"
    "${DRIVER_DIR}/common/demod/cxd2856er.c"
    "${DRIVER_DIR}/common/demod/cxd2858er.c"
    "${DRIVER_DIR}/common/demod/si2168.c"
    "${DRIVER_DIR}/common/demod/tc90522.c"
    "${DRIVER_DIR}/common/tuner/r850.c"
    "${DRIVER_DIR}/common/tuner/rt710.c"
    "${DRIVER_DIR}/common/tuner/si2141.c"
    "${DRIVER_DIR}/common/ts/t230c_ts_sync.c"
    "${DRIVER_DIR}/common/ts/tsmf.c"
)

# ---------------------------------------------------------------------------
# Executable
# ---------------------------------------------------------------------------
add_executable(DriverHost_PX4
    ${MACOS_C_SRCS}
    ${MACOS_CXX_SRCS}
    ${SHARED_CXX_SRCS}
    ${DRIVER_C_SRCS}
)

target_link_directories(DriverHost_PX4 PRIVATE ${LIBUSB_LIBRARY_DIRS})
target_link_libraries(DriverHost_PX4
    PRIVATE
    ${LIBUSB_LIBRARIES}
)

# macOS framework needed for IOKit (used internally by libusb)
target_link_libraries(DriverHost_PX4
    PRIVATE
    ${PX4_PLATFORM_LIBS}
)

# ---------------------------------------------------------------------------
# px4rec – TS recording client (mirakurun tuner command)
# ---------------------------------------------------------------------------
set(B25_SRC "${MACOS_SRC}/tools/b25")

add_executable(px4rec
    "${MACOS_SRC}/tools/px4rec.cpp"
    "${B25_SRC}/arib_std_b25.c"
    "${B25_SRC}/b_cas_card.c"
    "${B25_SRC}/multi2.c"
    "${B25_SRC}/ts_section_parser.c"
)

target_include_directories(px4rec PRIVATE
    "${MACOS_SRC}/DriverHost_PX4"
    "${MACOS_SRC}/common"
    "${MACOS_SRC}/include"
    "${WINUSB_SRC}/DriverHost_PX4"
    "${WINUSB_SRC}/common"
    "${DRIVER_DIR}"
    "${B25_SRC}"
)

target_link_libraries(px4rec PRIVATE
    ${PX4_PCSC_LIBS}
)

# ---------------------------------------------------------------------------
# Install: copy the binary and the INI next to each other
# ---------------------------------------------------------------------------
install(TARGETS DriverHost_PX4 px4rec DESTINATION bin)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/DriverHost_PX4.ini" DESTINATION bin)
install(FILES
    "${REPO_ROOT}/winusb/pkg/DriverHost_PX4/isdbt_rio.inp"
    "${REPO_ROOT}/winusb/pkg/DriverHost_PX4/LICENCE.siano"
    DESTINATION bin)

# ---------------------------------------------------------------------------
# Post-build: copy INI to the build directory for convenient local testing
# ---------------------------------------------------------------------------
add_custom_command(TARGET DriverHost_PX4 POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/DriverHost_PX4.ini"
        "$<TARGET_FILE_DIR:DriverHost_PX4>/DriverHost_PX4.ini"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${REPO_ROOT}/winusb/pkg/DriverHost_PX4/isdbt_rio.inp"
        "$<TARGET_FILE_DIR:DriverHost_PX4>/isdbt_rio.inp"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${REPO_ROOT}/winusb/pkg/DriverHost_PX4/LICENCE.siano"
        "$<TARGET_FILE_DIR:DriverHost_PX4>/LICENCE.siano"
    COMMENT "Copying DriverHost_PX4 runtime files to build directory"
)

include(CTest)
if(BUILD_TESTING)
    add_executable(diagnostics_test
        "${REPO_ROOT}/tests/diagnostics_test.cpp"
        "${HOST_SRC}/core/ts_stats.cpp"
        "${HOST_SRC}/core/usb_history.cpp"
        "${HOST_SRC}/common/msg_log.c"
        "${DRIVER_DIR}/common/signal/signal_stat.c"
        "${MACOS_SRC}/common/msg.c")
    add_test(NAME diagnostics_test COMMAND diagnostics_test)

    add_executable(signal_stat_test
        "${REPO_ROOT}/tests/signal_stat_test.c"
        "${DRIVER_DIR}/common/signal/signal_stat.c")
    target_compile_definitions(signal_stat_test PRIVATE _DEFAULT_SOURCE)
    target_include_directories(signal_stat_test PRIVATE
        "${DRIVER_DIR}/common/signal"
        "${MACOS_SRC}/DriverHost_PX4"
        "${HOST_SRC}/common")
    target_link_libraries(signal_stat_test PRIVATE m)
    add_test(NAME signal_stat_test COMMAND signal_stat_test)

    # USB deviceの取得だけをテスト側で置き換え、実際の受信callbackを使う。
    set(STREAM_TEST_MACOS_CXX_SRCS ${MACOS_CXX_SRCS})
    list(REMOVE_ITEM STREAM_TEST_MACOS_CXX_SRCS
        "${MACOS_SRC}/DriverHost_PX4/device_base.cpp"
        "${MACOS_SRC}/DriverHost_PX4/main.cpp")
    add_executable(siano_wire_test
        "${WINUSB_SRC}/../tests/siano_wire_test.cpp"
        "${HOST_SRC}/devices/siano_wire.cpp"
        "${DRIVER_DIR}/common/bridge/siano_wire_core.c")
    add_test(NAME siano_wire_test COMMAND siano_wire_test)

    add_executable(siano_wire_c_test
        "${WINUSB_SRC}/../tests/siano_wire_c_test.c"
        "${DRIVER_DIR}/common/bridge/siano_wire_core.c")
    target_include_directories(siano_wire_c_test PRIVATE "${DRIVER_DIR}")
    add_test(NAME siano_wire_c_test COMMAND siano_wire_c_test)

    add_executable(siano_protocol_core_test
        "${WINUSB_SRC}/../tests/siano_protocol_core_test.c"
        "${DRIVER_DIR}/common/bridge/siano_protocol_core.c"
        "${DRIVER_DIR}/common/bridge/siano_wire_core.c")
    target_include_directories(siano_protocol_core_test PRIVATE "${DRIVER_DIR}")
    add_test(NAME siano_protocol_core_test COMMAND siano_protocol_core_test)

    add_executable(siano_protocol_test
        "${WINUSB_SRC}/../tests/siano_protocol_test.cpp"
        "${HOST_SRC}/devices/siano_protocol.cpp"
        "${HOST_SRC}/devices/siano_wire.cpp"
        "${HOST_SRC}/common/msg_log.c"
        "${MACOS_SRC}/common/msg.c"
        "${DRIVER_DIR}/common/bridge/siano_wire_core.c")
    add_test(NAME siano_protocol_test COMMAND siano_protocol_test)

    add_executable(torne_core_test
        "${REPO_ROOT}/tests/torne_core_test.c"
        "${DRIVER_DIR}/common/torne/torne_bridge.c"
        "${DRIVER_DIR}/common/torne/torne_dib.c")
    add_test(NAME torne_core_test COMMAND torne_core_test)

    add_executable(torne_core_cpp_link_test
        "${REPO_ROOT}/tests/torne_core_cpp_link_test.cpp"
        "${DRIVER_DIR}/common/torne/torne_bridge.c"
        "${DRIVER_DIR}/common/torne/torne_dib.c")
    add_test(NAME torne_core_cpp_link_test COMMAND torne_core_cpp_link_test)

    add_executable(torne_card_uart_test
        "${REPO_ROOT}/tests/torne_card_uart_test.c"
        "${DRIVER_DIR}/common/torne/torne_card.c")
    add_test(NAME torne_card_uart_test COMMAND torne_card_uart_test)

    # GV-MVP/XZ の共通層 (模擬機材) とカード UART 層の自動試験。xz_core.h の C++ からの利用 (extern "C") も確かめる。
    add_executable(xz_core_test
        "${REPO_ROOT}/tests/xz_core_test.c"
        "${DRIVER_DIR}/common/xz/xz_link.c"
        "${DRIVER_DIR}/common/xz/xz_board.c"
        "${DRIVER_DIR}/common/xz/xz_frontend.c"
        "${DRIVER_DIR}/common/xz/xz_program.c")
    target_include_directories(xz_core_test PRIVATE "${DRIVER_DIR}/common/xz")
    add_test(NAME xz_core_test COMMAND xz_core_test)

    add_executable(xz_core_cpp_link_test
        "${REPO_ROOT}/tests/xz_core_cpp_link_test.cpp"
        "${DRIVER_DIR}/common/xz/xz_link.c"
        "${DRIVER_DIR}/common/xz/xz_board.c"
        "${DRIVER_DIR}/common/xz/xz_frontend.c"
        "${DRIVER_DIR}/common/xz/xz_program.c"
        "${DRIVER_DIR}/common/xz/xz_card.c"
        "${DRIVER_DIR}/common/torne/torne_card.c")
    target_include_directories(xz_core_cpp_link_test PRIVATE "${DRIVER_DIR}/common/xz" "${DRIVER_DIR}/common/torne")
    add_test(NAME xz_core_cpp_link_test COMMAND xz_core_cpp_link_test)

    add_executable(xz_card_uart_test
        "${REPO_ROOT}/tests/xz_card_uart_test.c"
        "${DRIVER_DIR}/common/xz/xz_card.c"
        "${DRIVER_DIR}/common/torne/torne_card.c")
    target_include_directories(xz_card_uart_test PRIVATE "${DRIVER_DIR}/common/xz" "${DRIVER_DIR}/common/torne")
    add_test(NAME xz_card_uart_test COMMAND xz_card_uart_test)

    # PIX-DT295 の共通層 (模擬機材) とカード UART 層の自動試験。
    add_executable(dt295_core_test
        "${REPO_ROOT}/tests/dt295_core_test.c"
        "${DRIVER_DIR}/common/dt295/dt295_link.c"
        "${DRIVER_DIR}/common/dt295/dt295_board.c"
        "${DRIVER_DIR}/common/dt295/dt295_frontend.c"
        "${DRIVER_DIR}/common/dt295/dt295_program.c")
    target_include_directories(dt295_core_test PRIVATE "${DRIVER_DIR}/common/dt295")
    add_test(NAME dt295_core_test COMMAND dt295_core_test)

    add_executable(dt295_card_uart_test
        "${REPO_ROOT}/tests/dt295_card_uart_test.c"
        "${DRIVER_DIR}/common/dt295/dt295_card.c"
        "${DRIVER_DIR}/common/torne/torne_card.c")
    target_include_directories(dt295_card_uart_test PRIVATE "${DRIVER_DIR}/common/dt295" "${DRIVER_DIR}/common/torne")
    add_test(NAME dt295_card_uart_test COMMAND dt295_card_uart_test)

    # MB86 系共通層 (GV-MVP/FZ 系、PIX-DT295 系、GV-MVP/XZ 系、torne) の模擬機材での自動試験。
    add_executable(mb86_core_test
        "${REPO_ROOT}/tests/mb86_core_test.c"
        "${DRIVER_DIR}/common/mb86/mb86_link.c"
        "${DRIVER_DIR}/common/mb86/mb86_program.c"
        "${DRIVER_DIR}/common/mb86/mb86_card.c"
        "${DRIVER_DIR}/common/mb86/mb86_i2c.c"
        "${DRIVER_DIR}/common/mb86/fz_target.c"
        "${DRIVER_DIR}/common/mb86/fz_board.c"
        "${DRIVER_DIR}/common/mb86/fz_frontend.c"
        "${DRIVER_DIR}/common/mb86/dt295_target.c"
        "${DRIVER_DIR}/common/mb86/dt295_board.c"
        "${DRIVER_DIR}/common/mb86/dt295_frontend.c"
        "${DRIVER_DIR}/common/mb86/xz_target.c"
        "${DRIVER_DIR}/common/mb86/xz_mailbox.c"
        "${DRIVER_DIR}/common/mb86/xz_board.c"
        "${DRIVER_DIR}/common/mb86/xz_frontend.c"
        "${DRIVER_DIR}/common/mb86/torne_target.c"
        "${DRIVER_DIR}/common/mb86/torne_mailbox.c"
        "${DRIVER_DIR}/common/mb86/torne_board.c"
        "${DRIVER_DIR}/common/mb86/torne_frontend.c")
    # 生成ヘッダー (dt295_program_gen.h、xz_program_gen.h) は旧層と同名のため、mb86 を先に探す
    target_include_directories(mb86_core_test BEFORE PRIVATE "${DRIVER_DIR}/common/mb86")
    add_test(NAME mb86_core_test COMMAND mb86_core_test)

    add_executable(mb86_dt295_cpp_link_test
        "${REPO_ROOT}/tests/mb86_dt295_cpp_link_test.cpp"
        "${DRIVER_DIR}/common/mb86/mb86_link.c"
        "${DRIVER_DIR}/common/mb86/mb86_program.c"
        "${DRIVER_DIR}/common/mb86/mb86_card.c"
        "${DRIVER_DIR}/common/mb86/mb86_i2c.c"
        "${DRIVER_DIR}/common/mb86/dt295_target.c"
        "${DRIVER_DIR}/common/mb86/dt295_board.c"
        "${DRIVER_DIR}/common/mb86/dt295_frontend.c")
    target_include_directories(mb86_dt295_cpp_link_test BEFORE PRIVATE "${DRIVER_DIR}/common/mb86")
    add_test(NAME mb86_dt295_cpp_link_test COMMAND mb86_dt295_cpp_link_test)

    # MB86 共通層 (FZ 系) の C++ からの利用 (extern "C") と、失敗する ops での伝播を確かめる。
    add_executable(mb86_fz_cpp_link_test
        "${REPO_ROOT}/tests/mb86_fz_cpp_link_test.cpp"
        "${DRIVER_DIR}/common/mb86/mb86_link.c"
        "${DRIVER_DIR}/common/mb86/mb86_program.c"
        "${DRIVER_DIR}/common/mb86/mb86_card.c"
        "${DRIVER_DIR}/common/mb86/mb86_i2c.c"
        "${DRIVER_DIR}/common/mb86/fz_target.c"
        "${DRIVER_DIR}/common/mb86/fz_board.c"
        "${DRIVER_DIR}/common/mb86/fz_frontend.c")
    target_include_directories(mb86_fz_cpp_link_test BEFORE PRIVATE "${DRIVER_DIR}/common/mb86")
    add_test(NAME mb86_fz_cpp_link_test COMMAND mb86_fz_cpp_link_test)

    # MB86 共通層 (XZ 系) の C++ からの利用と、失敗する ops での伝播を確かめる。
    # 取り込みブロックは FZ 共通 (fz_board) を使う。
    add_executable(mb86_xz_cpp_link_test
        "${REPO_ROOT}/tests/mb86_xz_cpp_link_test.cpp"
        "${DRIVER_DIR}/common/mb86/mb86_link.c"
        "${DRIVER_DIR}/common/mb86/mb86_program.c"
        "${DRIVER_DIR}/common/mb86/mb86_card.c"
        "${DRIVER_DIR}/common/mb86/mb86_i2c.c"
        "${DRIVER_DIR}/common/mb86/xz_target.c"
        "${DRIVER_DIR}/common/mb86/xz_board.c"
        "${DRIVER_DIR}/common/mb86/xz_frontend.c"
        "${DRIVER_DIR}/common/mb86/xz_mailbox.c"
        "${DRIVER_DIR}/common/mb86/fz_board.c")
    target_include_directories(mb86_xz_cpp_link_test BEFORE PRIVATE "${DRIVER_DIR}/common/mb86")
    add_test(NAME mb86_xz_cpp_link_test COMMAND mb86_xz_cpp_link_test)

    # MB86 共通層 (torne) の C++ からの利用と、失敗する ops での伝播を確かめる。
    add_executable(mb86_torne_cpp_link_test
        "${REPO_ROOT}/tests/mb86_torne_cpp_link_test.cpp"
        "${DRIVER_DIR}/common/mb86/mb86_link.c"
        "${DRIVER_DIR}/common/mb86/mb86_program.c"
        "${DRIVER_DIR}/common/mb86/mb86_card.c"
        "${DRIVER_DIR}/common/mb86/mb86_i2c.c"
        "${DRIVER_DIR}/common/mb86/torne_target.c"
        "${DRIVER_DIR}/common/mb86/torne_board.c"
        "${DRIVER_DIR}/common/mb86/torne_frontend.c"
        "${DRIVER_DIR}/common/mb86/torne_mailbox.c")
    target_include_directories(mb86_torne_cpp_link_test BEFORE PRIVATE "${DRIVER_DIR}/common/mb86")
    add_test(NAME mb86_torne_cpp_link_test COMMAND mb86_torne_cpp_link_test)

    # GV-MVP/HZ2W の共通層 (模擬機材) の自動試験。
    add_executable(hz2w_core_test
        "${REPO_ROOT}/tests/hz2w_core_test.c"
        "${DRIVER_DIR}/common/asv5211/asv5211.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_core.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_card.c")
    target_include_directories(hz2w_core_test PRIVATE "${DRIVER_DIR}/common/hz2w" "${DRIVER_DIR}/common/asv5211")
    add_test(NAME hz2w_core_test COMMAND hz2w_core_test)

    # GV-MVP/HZ2W のチューナー直接 I2C の認証の計算と、受信の共通層 (模擬機材) の自動試験。
    add_executable(hz2w_auth_test
        "${REPO_ROOT}/tests/hz2w_auth_test.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_auth.c")
    target_include_directories(hz2w_auth_test PRIVATE "${REPO_ROOT}/tests" "${DRIVER_DIR}/common/hz2w" "${DRIVER_DIR}/common/asv5211")
    add_test(NAME hz2w_auth_test COMMAND hz2w_auth_test)
    add_executable(hz2w_rx_test
        "${REPO_ROOT}/tests/hz2w_rx_test.c"
        "${DRIVER_DIR}/common/asv5211/asv5211.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_auth.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_rx.c")
    target_include_directories(hz2w_rx_test PRIVATE "${REPO_ROOT}/tests" "${DRIVER_DIR}/common/hz2w" "${DRIVER_DIR}/common/asv5211")
    add_test(NAME hz2w_rx_test COMMAND hz2w_rx_test)

    # PIX-DT181 の fwtool 側バンドル組み立て (合成フィクスチャ) の自動試験。
    add_executable(dt181_fw_test
        "${REPO_ROOT}/tests/dt181_fw_test.c"
        "${REPO_ROOT}/fwtool/dt181fw.c"
        "${REPO_ROOT}/fwtool/sha256.c"
        "${REPO_ROOT}/fwtool/md5.c")
    target_include_directories(dt181_fw_test PRIVATE "${REPO_ROOT}/fwtool")
    add_test(NAME dt181_fw_test COMMAND dt181_fw_test)

    # Astrometa T2hybrid (CX23102) のブリッジ共通層 (模擬機材) の自動試験。
    add_executable(cx23102_test
        "${REPO_ROOT}/tests/cx23102_test.c"
        "${DRIVER_DIR}/common/bridge/cx23102.c")
    target_include_directories(cx23102_test PRIVATE "${DRIVER_DIR}/common/bridge")
    add_test(NAME cx23102_test COMMAND cx23102_test)

    # T2hybrid のチューナー (R828D) と復調器 (MN88473) の共通層 (模擬機材) の自動試験。
    add_executable(r828d_test
        "${REPO_ROOT}/tests/r828d_test.c"
        "${DRIVER_DIR}/common/tuner/r828d.c")
    target_include_directories(r828d_test PRIVATE "${DRIVER_DIR}/common/tuner")
    add_test(NAME r828d_test COMMAND r828d_test)
    add_executable(mn88473_test
        "${REPO_ROOT}/tests/mn88473_test.c"
        "${DRIVER_DIR}/common/demod/mn88473.c")
    target_include_directories(mn88473_test PRIVATE "${DRIVER_DIR}/common/demod")
    add_test(NAME mn88473_test COMMAND mn88473_test)

    # T2hybrid の接続層 (ブリッジ、チューナー、復調器をつなぐ。模擬機材) の自動試験。
    add_executable(t2hybrid_core_test
        "${REPO_ROOT}/tests/t2hybrid_core_test.c"
        "${DRIVER_DIR}/common/t2hybrid/t2hybrid_core.c"
        "${DRIVER_DIR}/common/bridge/cx23102.c"
        "${DRIVER_DIR}/common/tuner/r828d.c"
        "${DRIVER_DIR}/common/demod/mn88473.c")
    target_include_directories(t2hybrid_core_test PRIVATE
        "${DRIVER_DIR}/common/t2hybrid" "${DRIVER_DIR}/common/bridge"
        "${DRIVER_DIR}/common/tuner" "${DRIVER_DIR}/common/demod")
    add_test(NAME t2hybrid_core_test COMMAND t2hybrid_core_test)

    # QRS-UT100B の共通層 (模擬機材) の自動試験。
    add_executable(ut100b_core_test
        "${REPO_ROOT}/tests/ut100b_core_test.c"
        "${DRIVER_DIR}/common/ut100b/ut100b_core.c"
    "${DRIVER_DIR}/common/mactv/mactv_core.c"
        "${DRIVER_DIR}/common/asie5606/asie5606_stream.c"
        "${DRIVER_DIR}/common/asv5211/asv5211.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_core.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_card.c")
    target_include_directories(ut100b_core_test PRIVATE "${DRIVER_DIR}/common/ut100b" "${DRIVER_DIR}/common/asie5606" "${DRIVER_DIR}/common/hz2w" "${DRIVER_DIR}/common/asv5211")
    add_test(NAME ut100b_core_test COMMAND ut100b_core_test)

    # GV-MACTV の共通層 (模擬機材) の自動試験。
    add_executable(mactv_core_test
        "${REPO_ROOT}/tests/mactv_core_test.c"
        "${DRIVER_DIR}/common/mactv/mactv_core.c"
        "${DRIVER_DIR}/common/asie5606/asie5606_stream.c"
        "${DRIVER_DIR}/common/asv5211/asv5211.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_core.c"
        "${DRIVER_DIR}/common/hz2w/hz2w_card.c")
    target_include_directories(mactv_core_test PRIVATE "${DRIVER_DIR}/common/mactv" "${DRIVER_DIR}/common/asie5606" "${DRIVER_DIR}/common/hz2w" "${DRIVER_DIR}/common/asv5211")
    add_test(NAME mactv_core_test COMMAND mactv_core_test)

    # DT-H11/U2 の共通層 (模擬機材) と暗号部品、楕円曲線、資格情報の読み出し、リンク暗号、番組表の自動試験。
    set(DTH11_DIR "${DRIVER_DIR}/common/dth11")
    add_executable(dth11_core_test
        "${REPO_ROOT}/tests/dth11_core_test.c"
        "${DTH11_DIR}/dth11_core.c")
    target_include_directories(dth11_core_test PRIVATE "${DTH11_DIR}")
    add_test(NAME dth11_core_test COMMAND dth11_core_test)
    # DT-H71/U2 (SMT_LJ101) の共通層。C/N の基準値に libm を使う。
    add_executable(dth71_core_test
        "${REPO_ROOT}/tests/dth71_core_test.c"
        "${DTH11_DIR}/dth11_core.c")
    target_include_directories(dth71_core_test PRIVATE "${DTH11_DIR}")
    target_link_libraries(dth71_core_test PRIVATE m)
    add_test(NAME dth71_core_test COMMAND dth71_core_test)
    add_executable(dth11_crypto_test
        "${REPO_ROOT}/tests/dth11_crypto_test.c"
        "${DTH11_DIR}/dth11_crypto.c")
    target_include_directories(dth11_crypto_test PRIVATE "${DTH11_DIR}")
    add_test(NAME dth11_crypto_test COMMAND dth11_crypto_test)
    add_executable(dth11_ec_test
        "${REPO_ROOT}/tests/dth11_ec_test.c"
        "${DTH11_DIR}/dth11_ec.c"
        "${DTH11_DIR}/dth11_crypto.c")
    target_include_directories(dth11_ec_test PRIVATE "${DTH11_DIR}")
    add_test(NAME dth11_ec_test COMMAND dth11_ec_test)
    add_executable(dth11_appkeys_test
        "${REPO_ROOT}/tests/dth11_appkeys_test.c"
        "${DTH11_DIR}/dth11_appkeys.c"
        "${DTH11_DIR}/dth11_ec.c"
        "${DTH11_DIR}/dth11_crypto.c")
    target_include_directories(dth11_appkeys_test PRIVATE "${DTH11_DIR}")
    add_test(NAME dth11_appkeys_test COMMAND dth11_appkeys_test)
    add_executable(dth11_cepm_test
        "${REPO_ROOT}/tests/dth11_cepm_test.c"
        "${DTH11_DIR}/dth11_cepm.c"
        "${DTH11_DIR}/dth11_appkeys.c"
        "${DTH11_DIR}/dth11_ec.c"
        "${DTH11_DIR}/dth11_crypto.c"
        "${DTH11_DIR}/dth11_core.c")
    target_include_directories(dth11_cepm_test PRIVATE "${DTH11_DIR}")
    add_test(NAME dth11_cepm_test COMMAND dth11_cepm_test)
    add_executable(dth11_psi_test
        "${REPO_ROOT}/tests/dth11_psi_test.c"
        "${DTH11_DIR}/dth11_psi.c")
    target_include_directories(dth11_psi_test PRIVATE "${DTH11_DIR}")
    add_test(NAME dth11_psi_test COMMAND dth11_psi_test)

    # PIX-DT181-PU0 の共通層 (模擬機材) と暗号部品の自動試験。AES は dth11_crypto を再利用する。
    set(DT181_DIR "${DRIVER_DIR}/common/dt181")
    add_executable(dt181_core_test
        "${REPO_ROOT}/tests/dt181_core_test.c"
        "${DT181_DIR}/dt181_core.c"
        "${DT181_DIR}/dt181_crypto.c"
        "${DT181_DIR}/dt181_ts.c"
        "${DTH11_DIR}/dth11_crypto.c")
    target_include_directories(dt181_core_test PRIVATE "${DT181_DIR}" "${DTH11_DIR}"
        "${DRIVER_DIR}/common/ts")
    add_test(NAME dt181_core_test COMMAND dt181_core_test)
    add_executable(dt181_crypto_test
        "${REPO_ROOT}/tests/dt181_crypto_test.c"
        "${DT181_DIR}/dt181_crypto.c"
        "${DTH11_DIR}/dth11_crypto.c")
    target_include_directories(dt181_crypto_test PRIVATE "${DT181_DIR}" "${DTH11_DIR}")
    add_test(NAME dt181_crypto_test COMMAND dt181_crypto_test)

    # GV-MVP/FZ 系の fwtool 側ファームウェア抽出 (合成フィクスチャ) の自動試験。
    add_executable(fz_fw_test
        "${REPO_ROOT}/tests/fz_fw_test.c"
        "${REPO_ROOT}/fwtool/fzfw.c")
    target_include_directories(fz_fw_test PRIVATE "${REPO_ROOT}/fwtool")
    add_test(NAME fz_fw_test COMMAND fz_fw_test)

    # GV-MVP/FZ 系の共通層 (模擬 I/O) の自動試験。暗号は dth11_crypto を再利用する。
    set(FZ_DIR "${DRIVER_DIR}/common/fz")
    add_executable(fz_core_test
        "${REPO_ROOT}/tests/fz_core_test.c"
        "${FZ_DIR}/fz_core.c"
        "${FZ_DIR}/fz_bcas.c"
        "${FZ_DIR}/fz_tuner.c"
        "${FZ_DIR}/fz_ts.c"
        "${DTH11_DIR}/dth11_crypto.c")
    target_include_directories(fz_core_test PRIVATE "${FZ_DIR}" "${DTH11_DIR}")
    add_test(NAME fz_core_test COMMAND fz_core_test)

    # DT181 のカード提供 (T=1 終端エミュレーション) の模擬リレー試験。実物の SmartCard も接続して確かめる。
    add_executable(dt181_card_link_test
        "${REPO_ROOT}/tests/dt181_card_link_test.cpp"
        "${HOST_SRC}/devices/dt181_card_link.cpp"
        "${HOST_SRC}/core/smart_card.cpp")
    target_include_directories(dt181_card_link_test PRIVATE "${DT181_DIR}")
    add_test(NAME dt181_card_link_test COMMAND dt181_card_link_test)

    # GV-MVP/FZ 系のカード提供 (T=1 終端エミュレーション) の模擬リレー試験。実物の SmartCard も接続して確かめる。
    add_executable(fz_card_link_test
        "${REPO_ROOT}/tests/fz_card_link_test.cpp"
        "${HOST_SRC}/devices/fz_card_link.cpp"
            "${HOST_SRC}/core/smart_card.cpp")
    target_include_directories(fz_card_link_test PRIVATE "${FZ_DIR}")
    add_test(NAME fz_card_link_test COMMAND fz_card_link_test)

    # DT181 の raw_fix 用 parity 補正器の合成素材試験。合成素材の暗号化には b25 の multi2 を使う。
    add_executable(dt181_parity_fix_test
        "${REPO_ROOT}/tests/dt181_parity_fix_test.cpp"
        "${HOST_SRC}/devices/dt181_parity_fix.cpp"
        "${MACOS_SRC}/tools/b25/multi2.c")
    target_include_directories(dt181_parity_fix_test PRIVATE
        "${DT181_DIR}" "${MACOS_SRC}/tools/b25")
    add_test(NAME dt181_parity_fix_test COMMAND dt181_parity_fix_test)

    # 全機種共通の ATR / T=1 状態機械の模擬 I/O 回帰試験。
    add_executable(smart_card_state_test
        "${REPO_ROOT}/winusb/tests/smart_card_state_test.cpp"
        "${HOST_SRC}/core/smart_card.cpp")
    add_test(NAME smart_card_state_test COMMAND smart_card_state_test)

    # OS 間で機種の定義に差が無いことを確かめる (INI 2種類と Linux の USB ID 表)。
    set(PARITY_TEST_MACOS_CXX_SRCS ${MACOS_CXX_SRCS})
    list(REMOVE_ITEM PARITY_TEST_MACOS_CXX_SRCS "${MACOS_SRC}/DriverHost_PX4/main.cpp")
    add_executable(device_parity_test
        "${REPO_ROOT}/tests/device_parity_test.cpp"
        ${MACOS_C_SRCS} ${PARITY_TEST_MACOS_CXX_SRCS} ${SHARED_CXX_SRCS} ${DRIVER_C_SRCS})
    target_compile_definitions(device_parity_test PRIVATE PX4_REPO_ROOT="${REPO_ROOT}")
    target_link_directories(device_parity_test PRIVATE ${LIBUSB_LIBRARY_DIRS})
    target_link_libraries(device_parity_test PRIVATE ${LIBUSB_LIBRARIES}
        ${PX4_PLATFORM_LIBS})
    add_test(NAME device_parity_test COMMAND device_parity_test)

    # PX4 系・PXMLT 系の共有ストリームが全転送を失った後の開始・停止・参照数を、
    # 模擬 bus と IT930x の制御応答で実際の SetCapture() から検証する。
    add_executable(shared_stream_failure_test
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/shared_stream_failure_test.cpp"
        ${MACOS_C_SRCS} ${STREAM_TEST_MACOS_CXX_SRCS} ${SHARED_CXX_SRCS} ${DRIVER_C_SRCS})
    target_link_directories(shared_stream_failure_test PRIVATE ${LIBUSB_LIBRARY_DIRS})
    target_link_libraries(shared_stream_failure_test PRIVATE ${LIBUSB_LIBRARIES}
        ${PX4_PLATFORM_LIBS})
    add_test(NAME shared_stream_failure_test COMMAND shared_stream_failure_test)

    # libusbの失敗・cancel完了を模擬し、実際のmacOS転送層を検証する。
    # macOS 専用の API (<malloc/malloc.h> の malloc_size) を使うため、Linux では登録しない。
    if(APPLE)
        add_executable(itedtv_usb_failure_test
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/itedtv_usb_failure_test.c"
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/itedtv_bus_libusb_test_wrapper.c"
            "${HOST_SRC}/core/usb_history.cpp"
            "${HOST_SRC}/common/msg_log.c"
            "${MACOS_SRC}/common/msg.c")
        add_test(NAME itedtv_usb_failure_test COMMAND itedtv_usb_failure_test)
        set_tests_properties(itedtv_usb_failure_test PROPERTIES TIMEOUT 10)
    endif()

    # 作った TS で、TSMF の TS 番号による選択・ヘッダーのない搬送波の素通し・分割 TLV の判定を確認する。
    add_executable(tsmf_filter_test
        "${REPO_ROOT}/winusb/tests/tsmf_filter_test.c"
        "${DRIVER_DIR}/common/ts/tsmf.c")
    add_test(NAME tsmf_filter_test COMMAND tsmf_filter_test)

    add_executable(j83b_driver_test
        "${REPO_ROOT}/winusb/tests/j83b_driver_test.c"
        "${DRIVER_DIR}/common/demod/cxd2856er.c"
        "${DRIVER_DIR}/common/demod/cxd2858er.c"
        "${DRIVER_DIR}/common/signal/signal_stat.c"
        "${HOST_SRC}/common/msg_log.c"
        "${MACOS_SRC}/common/msg.c")
    target_compile_definitions(j83b_driver_test PRIVATE _DEFAULT_SOURCE)
    add_test(NAME j83b_driver_test COMMAND j83b_driver_test)
    add_executable(ts_stream_diagnostics_test
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/ts_stream_diagnostics_test.cpp"
        "${HOST_SRC}/core/ts_stream_diagnostics.cpp")
    add_test(NAME ts_stream_diagnostics_test COMMAND ts_stream_diagnostics_test)
    add_executable(t230c_driver_test
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/t230c_driver_test.cpp"
        "${HOST_SRC}/devices/t230c_protocol.cpp"
        "${HOST_SRC}/devices/t230c_silicon.cpp"
        "${DRIVER_DIR}/common/bridge/t230c_usb.c"
        "${DRIVER_DIR}/common/demod/si2168.c"
        "${DRIVER_DIR}/common/tuner/si2141.c"
        "${DRIVER_DIR}/common/ts/t230c_ts_sync.c"
        "${HOST_SRC}/common/msg_log.c"
        "${MACOS_SRC}/common/msg.c")
    add_test(NAME t230c_driver_test COMMAND t230c_driver_test)
    add_executable(t230c_common_test
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/t230c_common_test.c"
        "${DRIVER_DIR}/common/bridge/t230c_usb.c"
        "${DRIVER_DIR}/common/demod/si2168.c"
        "${DRIVER_DIR}/common/tuner/si2141.c"
        "${DRIVER_DIR}/common/ts/t230c_ts_sync.c"
        "${HOST_SRC}/common/msg_log.c"
        "${MACOS_SRC}/common/msg.c")
    add_test(NAME t230c_common_test COMMAND t230c_common_test)
    add_executable(t230c_pipe_timeout_test
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/t230c_pipe_timeout_test.cpp")
    add_test(NAME t230c_pipe_timeout_test COMMAND t230c_pipe_timeout_test)
    add_executable(px4rec_failure_test
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/px4rec_failure_test.cpp"
        "${B25_SRC}/arib_std_b25.c" "${B25_SRC}/b_cas_card.c"
        "${B25_SRC}/multi2.c" "${B25_SRC}/ts_section_parser.c")
    target_include_directories(px4rec_failure_test PRIVATE "${B25_SRC}")
    target_link_libraries(px4rec_failure_test PRIVATE ${PX4_PCSC_LIBS})
    add_test(NAME px4rec_failure_test COMMAND px4rec_failure_test)
    add_executable(chset_loader_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/chset_loader_test.cpp"
        "${MACOS_SRC}/common/util.cpp")
    target_include_directories(chset_loader_test PRIVATE "${WINUSB_SRC}/BonDriver_PX4")
    target_compile_definitions(chset_loader_test PRIVATE PX4_REPO_ROOT="${REPO_ROOT}")
    add_test(NAME chset_loader_test COMMAND chset_loader_test)
    # GetTsStream が返した領域を PurgeTsStream 相当の処理が再利用せず、次の読み出しまで保つ。
    add_executable(bon_driver_stream_lifetime_test
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/bon_driver_stream_lifetime_test.cpp"
        "${WINUSB_SRC}/BonDriver_PX4/io_queue.cpp")
    target_include_directories(bon_driver_stream_lifetime_test PRIVATE "${WINUSB_SRC}/BonDriver_PX4")
    add_test(NAME bon_driver_stream_lifetime_test COMMAND bon_driver_stream_lifetime_test)
    # 名前付きパイプの Read/Write が同時に失敗してもエラー状態を安全に共有する。
    add_executable(pipe_error_state_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/pipe_error_state_test.cpp")
    target_include_directories(pipe_error_state_test PRIVATE "${HOST_SRC}/common")
    add_test(NAME pipe_error_state_test COMMAND pipe_error_state_test)
    # 共通の StreamBuffer の停止要求・異常通知・ロック範囲と、データ ID の検索を単体で検証する。
    add_executable(stream_buffer_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/stream_buffer_test.cpp"
        "${HOST_SRC}/core/receiver_base.cpp"
        "${DRIVER_DIR}/common/ts/tsmf.c"
        "${HOST_SRC}/core/ts_stats.cpp"
        "${HOST_SRC}/core/receiver_manager.cpp"
        "${HOST_SRC}/core/ringbuffer.cpp"
        "${HOST_SRC}/common/msg_log.c"
        "${MACOS_SRC}/DriverHost_PX4/misc_posix.c"
        "${MACOS_SRC}/common/msg.c")
    add_test(NAME stream_buffer_test COMMAND stream_buffer_test)

    # StreamBuffer の異常通知が data pipe の client にEOFを返すことを実接続で検証する。
    # macOS 専用のソケットオプション (SO_NOSIGPIPE) を使うため、Linux では登録しない。
    if(APPLE)
        add_executable(stream_server_failure_test
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/stream_server_failure_test.cpp"
            "${MACOS_SRC}/common/pipe.cpp"
            "${HOST_SRC}/common/msg_log.c"
            "${MACOS_SRC}/common/msg.c"
            "${MACOS_SRC}/DriverHost_PX4/misc_posix.c"
            "${MACOS_SRC}/DriverHost_PX4/pipe_server.cpp"
            "${HOST_SRC}/core/stream_server.cpp"
            "${HOST_SRC}/core/server_base.cpp"
            "${HOST_SRC}/core/receiver_base.cpp"
            "${DRIVER_DIR}/common/ts/tsmf.c"
            "${HOST_SRC}/core/ts_stats.cpp"
            "${HOST_SRC}/core/receiver_manager.cpp"
            "${HOST_SRC}/core/ringbuffer.cpp")
        target_compile_definitions(stream_server_failure_test PRIVATE _DEFAULT_SOURCE)
        add_test(NAME stream_server_failure_test COMMAND stream_server_failure_test)
        set_tests_properties(stream_server_failure_test PROPERTIES TIMEOUT 10)
    endif()

    set_tests_properties(j83b_driver_test chset_loader_test stream_buffer_test PROPERTIES TIMEOUT 10)
    # 異常と開始要求の同時実行を繰り返すため、Sanitizer ビルドでも収まる上限にする。
    set_tests_properties(shared_stream_failure_test PROPERTIES TIMEOUT 60)
    # 指定時間の正常終了を複数回試すため、他の短時間テストとは別にする。
    set_tests_properties(px4rec_failure_test PROPERTIES TIMEOUT 30)
endif()
