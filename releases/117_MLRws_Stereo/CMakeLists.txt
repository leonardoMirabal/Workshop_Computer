cmake_minimum_required(VERSION 3.13)

## -----------------------------------------------------------------------------
## User settings (edit these, or pass -D... to CMake)
## -----------------------------------------------------------------------------

# Name of the firmware/UF2 produced.
set(CARD_NAME "MLRws" CACHE STRING "ComputerCard firmware name (also the UF2 filename stem)")
set(MLR_FIRMWARE_VERSION "2.0.0" CACHE STRING "MLRws firmware version reported to the sample-manager web app")

# USB serial stdio — OFF for this card (USB port is used for host mode).
set(CARD_STDIO_USB OFF CACHE BOOL "Enable USB stdio")

# Pico SDK import
if (EXISTS "${CMAKE_CURRENT_LIST_DIR}/pico_sdk_import.cmake")
	include(${CMAKE_CURRENT_LIST_DIR}/pico_sdk_import.cmake)
else()
	if (NOT DEFINED PICO_SDK_PATH)
		message(FATAL_ERROR "PICO_SDK_PATH not set and pico_sdk_import.cmake not found.")
	endif()
	include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)
endif()

project(${CARD_NAME} C CXX ASM)
set(CMAKE_CXX_STANDARD 17)

# MLRws runs from RAM while flash writes are active; -O3 grows RAM-resident code
# enough to leave very little headroom, while -O2 has tested without overruns.
foreach(LANG C CXX)
	if(CMAKE_${LANG}_FLAGS_RELEASE MATCHES "(^| )-O3( |$)")
		string(REPLACE "-O3" "-O2" CMAKE_${LANG}_FLAGS_RELEASE "${CMAKE_${LANG}_FLAGS_RELEASE}")
		set(CMAKE_${LANG}_FLAGS_RELEASE "${CMAKE_${LANG}_FLAGS_RELEASE}" CACHE STRING "Flags used by the ${LANG} compiler during Release builds." FORCE)
	endif()
endforeach()

# Program card flash size: 16 (the released MLRws Stereo firmware, 16 MB card)
# or 2 (development/test build for the stock 2 MB card; not released). The
# layout (mlr.h) is firmware reserve, scene sectors, then 7 equal slots
# (6 tracks + the spare) over the rest.
set(MLR_FLASH_MB 16 CACHE STRING "Program card flash size in MB: 2 or 16")
set_property(CACHE MLR_FLASH_MB PROPERTY STRINGS 2 16)
if(NOT MLR_FLASH_MB MATCHES "^(2|16)$")
	message(FATAL_ERROR "MLR_FLASH_MB must be 2 or 16")
endif()
math(EXPR MLR_FLASH_TOTAL_BYTES "${MLR_FLASH_MB} * 1024 * 1024")
# The SDK's flash_range_erase/program refuse offsets past PICO_FLASH_SIZE_BYTES
# (2 MB from the pico board header), and the linker's FLASH region uses it.
set(PICO_FLASH_SIZE_BYTES ${MLR_FLASH_TOTAL_BYTES})
set(MLR_FIRMWARE_RESERVE_BYTES 163840 CACHE STRING "Flash bytes reserved for firmware" FORCE)
set(MLR_SCENE_SECTORS_COUNT 3 CACHE STRING "Flash sectors reserved for scene persistence" FORCE)
set(MLR_FLASH_SECTOR_BYTES 4096 CACHE STRING "Flash erase sector size in bytes" FORCE)
set(MLR_NUM_SLOTS 7)

math(EXPR _align_rem "${MLR_FIRMWARE_RESERVE_BYTES} % ${MLR_FLASH_SECTOR_BYTES}")
if(NOT _align_rem EQUAL 0)
	message(FATAL_ERROR "MLR_FIRMWARE_RESERVE_BYTES must be a multiple of ${MLR_FLASH_SECTOR_BYTES} bytes")
endif()

# Same arithmetic as mlr.h (MLR_TRACK_FLASH_SIZE), for the build log.
# Each slot's audio starts on a 64 KB block (mlr.h MLR_SLOT_ALIGN).
math(EXPR MLR_SLOT_BASE_BYTES
	"(${MLR_FIRMWARE_RESERVE_BYTES} + ${MLR_SCENE_SECTORS_COUNT} * ${MLR_FLASH_SECTOR_BYTES} + 4096 + 65535) / 65536 * 65536 - 4096")
math(EXPR MLR_SLOT_BYTES
	"(${MLR_FLASH_TOTAL_BYTES} - ${MLR_SLOT_BASE_BYTES}) / ${MLR_NUM_SLOTS} / 65536 * 65536")
math(EXPR MLR_LAYOUT_HEADROOM "${MLR_FLASH_TOTAL_BYTES} - ${MLR_SLOT_BASE_BYTES} - ${MLR_NUM_SLOTS} * ${MLR_SLOT_BYTES}")
math(EXPR MLR_MAX_FRAMES_MONO "(${MLR_SLOT_BYTES} - 4096) * 8 / 12")
message(STATUS
	"MLR flash layout (${MLR_FLASH_MB} MB): firmware reserve=${MLR_FIRMWARE_RESERVE_BYTES} bytes, "
	"${MLR_NUM_SLOTS} slots of ${MLR_SLOT_BYTES} bytes (${MLR_MAX_FRAMES_MONO} mono frames), tail headroom=${MLR_LAYOUT_HEADROOM} bytes")

pico_sdk_init()

add_executable(${CARD_NAME}
	${CMAKE_CURRENT_LIST_DIR}/main.cpp
	${CMAKE_CURRENT_LIST_DIR}/monome_ws.c
	${CMAKE_CURRENT_LIST_DIR}/mlr.c
	${CMAKE_CURRENT_LIST_DIR}/mix_block.c
	${CMAKE_CURRENT_LIST_DIR}/device_mode.c
	${CMAKE_CURRENT_LIST_DIR}/usb_descriptors.c
	${CMAKE_CURRENT_LIST_DIR}/flash_guard.c
)

target_compile_options(${CARD_NAME} PRIVATE -Wdouble-promotion -Wfloat-conversion -Wall -Wextra)
target_link_options(${CARD_NAME} PRIVATE -Wl,--print-memory-usage
	# flash_guard.c: keep the USB interrupt off during flash writes
	-Wl,--wrap=flash_range_erase -Wl,--wrap=flash_range_program)

option(MLR_PERF_PROFILING "Enable debugger-readable performance counters" OFF)
option(MLR_ERASE_SUSPEND "Erase the spare slot in the background with erase suspend (flash_sus.c); OFF: plain 4 KB erases" ON)
if(MLR_PERF_PROFILING)
	target_sources(${CARD_NAME} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/flashchar.c)  # rig message EF
	# Rig-only flash characterisation (EF): run on request with the audio
	# idle, never in the sample path; -Os keeps the perf build inside the
	# firmware reserve (the copy_to_ram image counts its RAM code too).
	set_source_files_properties(${CMAKE_CURRENT_LIST_DIR}/flashchar.c PROPERTIES COMPILE_OPTIONS "-Os")
endif()
if(MLR_ERASE_SUSPEND OR MLR_PERF_PROFILING)
	# background erase driver (mlr.c "Background erase"; the perf build's
	# EF 10h / 11h test it even with MLR_ERASE_SUSPEND off)
	target_sources(${CARD_NAME} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/flash_sus.c)
	target_compile_definitions(${CARD_NAME} PRIVATE MLR_HAVE_FLASH_SUS)  # flash_guard.c finishes an erase first
endif()
option(MLR_CRASH_REPORT "Test builds: Out 2 plays the last crash record for ~22 s after boot" OFF)
option(MLR_PERF_DETAIL "Perf build: also time the mixer, filters and ISR sections (costs ~2 us per sample)" OFF)
option(MONOME_WS_FORCE_8X8_MONOBRIGHT "Force modern mext grids to behave like an 8x8 binary monobright grid for testing" OFF)
set(MLR_SAMPLE_RATE_HZ 32000 CACHE STRING "Audio sample rate in Hz (test builds; tracks are stored at this rate)")
set(MLR_MONITOR_DEFAULT_MODE 2 CACHE STRING "Input monitor when the scene has no monitor setting: 0 = off, 2 = on (1 = on, kept for old caches)")
set_property(CACHE MLR_MONITOR_DEFAULT_MODE PROPERTY STRINGS 0 1 2)
if(NOT MLR_MONITOR_DEFAULT_MODE MATCHES "^[012]$")
	message(FATAL_ERROR "MLR_MONITOR_DEFAULT_MODE must be 0 (off) or 2 (on)")
endif()
option(CARD_STEREO "Deprecated; ignored because MLRws now builds one dual-mono firmware" OFF)
mark_as_advanced(CARD_STEREO)

# Run all code from RAM so flash writes don't stall core 0.
pico_set_binary_type(${CARD_NAME} copy_to_ram)
pico_set_linker_script(${CARD_NAME} ${CMAKE_CURRENT_LIST_DIR}/memmap_mlr.ld)
target_compile_definitions(${CARD_NAME} PRIVATE
	PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64
	# Nothing prints floats; dropping float/exponent printf support frees ~2.4 KB
	# of RAM (copy_to_ram puts the printf code in RAM).
	PICO_PRINTF_SUPPORT_FLOAT=0
	PICO_PRINTF_SUPPORT_EXPONENTIAL=0
	# Nothing calls malloc (the map has it discarded): no heap, 2 KB of RAM.
	PICO_HEAP_SIZE=0
	# A panic reboots the card (mlr.c mlr_panic) instead of spinning silently.
	PICO_PANIC_FUNCTION=mlr_panic
	MLR_FIRMWARE_VERSION="${MLR_FIRMWARE_VERSION}"
	PICO_FLASH_SIZE_BYTES=${MLR_FLASH_TOTAL_BYTES}
	MLR_FLASH_BYTES=${MLR_FLASH_TOTAL_BYTES}u
	MLR_FIRMWARE_RESERVE=${MLR_FIRMWARE_RESERVE_BYTES}
	MLR_SCENE_SECTORS=${MLR_SCENE_SECTORS_COUNT}
	MLR_SECTOR_SIZE=${MLR_FLASH_SECTOR_BYTES}
	$<$<BOOL:${MONOME_WS_FORCE_8X8_MONOBRIGHT}>:MONOME_WS_FORCE_8X8_MONOBRIGHT=1>
	$<$<BOOL:${MLR_PERF_PROFILING}>:MLR_PERF_PROFILING>
	MLR_CRASH_REPORT=$<BOOL:${MLR_CRASH_REPORT}>
	$<$<AND:$<BOOL:${MLR_PERF_PROFILING}>,$<BOOL:${MLR_PERF_DETAIL}>>:MLR_PERF_DETAIL>
	MLR_MONITOR_DEFAULT_MODE=${MLR_MONITOR_DEFAULT_MODE}
	MLR_SAMPLE_RATE_HZ=${MLR_SAMPLE_RATE_HZ}u
	MLR_ERASE_SUSPEND=$<BOOL:${MLR_ERASE_SUSPEND}>
)

target_include_directories(${CARD_NAME} PUBLIC ${CMAKE_CURRENT_LIST_DIR})

target_link_libraries(${CARD_NAME}
	pico_stdlib
	pico_multicore
	hardware_adc
	hardware_clocks
	hardware_dma
	hardware_flash
	hardware_gpio
	hardware_i2c
	hardware_irq
	hardware_pwm
	hardware_spi
	tinyusb_host
	tinyusb_device
	tinyusb_board
)

pico_add_extra_outputs(${CARD_NAME})

if (CARD_STDIO_USB)
	pico_enable_stdio_usb(${CARD_NAME} 1)
else()
	pico_enable_stdio_usb(${CARD_NAME} 0)
endif()

# Collect generated UF2 files in one place (in addition to the dev-env MAKEFILES helper).
set(COMPUTERCARD_UF2_DIR "${CMAKE_CURRENT_LIST_DIR}/UF2" CACHE PATH "Directory to copy generated .uf2 files into")
if(CARD_NAME STREQUAL "MLRws")
	# Release name, e.g. MLRws-Stereo-16MB-2.0.0.uf2
	set(MLR_VERSIONED_UF2_NAME "MLRws-Stereo-${MLR_FLASH_MB}MB-${MLR_FIRMWARE_VERSION}.uf2")
else()
	set(MLR_VERSIONED_UF2_NAME "${CARD_NAME}.${MLR_FIRMWARE_VERSION}.${MLR_FLASH_MB}mb.uf2")
endif()
add_custom_command(
	TARGET ${CARD_NAME}
	POST_BUILD
	COMMAND ${CMAKE_COMMAND}
		-DBIN_FILE="$<TARGET_FILE_DIR:${CARD_NAME}>/${CARD_NAME}.bin"
		-DFIRMWARE_RESERVE=${MLR_FIRMWARE_RESERVE_BYTES}
		-P "${CMAKE_CURRENT_LIST_DIR}/cmake/check_firmware_reserve.cmake"
	COMMAND ${CMAKE_COMMAND} -E make_directory "${COMPUTERCARD_UF2_DIR}"
	COMMAND ${CMAKE_COMMAND} -E copy_if_different
		"$<TARGET_FILE_DIR:${CARD_NAME}>/${CARD_NAME}.uf2"
		"${COMPUTERCARD_UF2_DIR}/${MLR_VERSIONED_UF2_NAME}"
)
