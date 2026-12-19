cmake_minimum_required(VERSION 3.16)
project(tmnf_physics C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Bit-exactness depends on the FP policy in src/tmnf_fp.h: double intermediates,
# single float round on store. Never let the compiler contract these into FMAs
# or reassociate them. -fno-math-errno only drops the errno store around sqrt
# so it inlines to one instruction; results are unchanged. SLP vectorization
# turns some 3-vector stores into 8/16-byte stores next to scalar loads (and
# the reverse), which stalls store forwarding in the hot vehicle force paths;
# the vector code that pays off is written with intrinsics in gm.h.
# libm and pthreads exist only on POSIX. MinGW reports GNU and keeps the
# GCC warning/FP flags below; MSVC uses /fp:precise (no FP contraction,
# the default) instead.
if(UNIX)
	set(TMNF_MATH_LIB m)
	set(TMNF_THREAD_LIB pthread)
else()
	set(TMNF_MATH_LIB "")
	set(TMNF_THREAD_LIB "")
endif()

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
	add_compile_options(
		-Wall -Wextra -ffp-contract=off -fno-fast-math -fno-math-errno
		-fno-tree-slp-vectorize)
elseif(MSVC)
	add_compile_options(/W3 /fp:precise)
	add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
endif()

# Tunes for the build host (AVX encodings, scheduling); no FMA because of
# -ffp-contract=off, so results are unchanged. Off by default to keep the
# release binaries portable.
option(TMNF_MARCH_NATIVE "Compile with -march=native" OFF)
if(TMNF_MARCH_NATIVE)
	if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
		add_compile_options(-march=native)
	else()
		message(WARNING "TMNF_MARCH_NATIVE is only supported with GCC/Clang")
	endif()
endif()

file(GLOB PHYSICS_SOURCES CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/src/*.c")
add_library(tmnf_physics STATIC ${PHYSICS_SOURCES})
target_include_directories(tmnf_physics PUBLIC "${CMAKE_SOURCE_DIR}/src")
target_link_libraries(tmnf_physics PUBLIC ${TMNF_MATH_LIB} ${TMNF_THREAD_LIB})

if(WIN32)
	# The synthetic GUI intentionally generates a zero-filled local game-mask
	# header. It only satisfies World_Create's asset-availability gate; the
	# synthetic vehicle materials leave fake-contact lookup disabled.
	set(TMNF_LOCAL_GAME_MASK_DIR "${CMAKE_BINARY_DIR}/generated")
	file(MAKE_DIRECTORY "${TMNF_LOCAL_GAME_MASK_DIR}")
	file(WRITE "${TMNF_LOCAL_GAME_MASK_DIR}/tmnf_local_game_mask.h"
		"#ifndef TMNF_LOCAL_GAME_MASK_GENERATED_H\n"
		"#define TMNF_LOCAL_GAME_MASK_GENERATED_H\n"
		"#include <stdint.h>\n"
		"static const uint8_t TMNF_FAKE_CONTACT_MASK[128 * 128] = { 0 };\n"
		"#endif\n")
	target_compile_definitions(tmnf_physics PUBLIC TMNF_LOCAL_GAME_MASK)
	target_include_directories(tmnf_physics PUBLIC "${TMNF_LOCAL_GAME_MASK_DIR}")

	add_executable(tmnf_gui
		"${CMAKE_SOURCE_DIR}/gui/main.c"
		"${CMAKE_SOURCE_DIR}/gui/gbx_map.c"
		"${CMAKE_SOURCE_DIR}/gui/render.c"
		"${CMAKE_SOURCE_DIR}/gui/synthetic_assets.c")
	target_include_directories(tmnf_gui PRIVATE "${CMAKE_SOURCE_DIR}/gui")
	target_link_libraries(tmnf_gui PRIVATE tmnf_physics gdi32 user32 comdlg32 shell32)
endif()

# CUDA backend. The physics .c files are compiled a second time
# as CUDA C++ through the stubs in src/cuda/dev/, so the GPU runs the same
# source as the CPU library. Numerics: no FMA contraction, IEEE division and
# square root, no flush-to-zero, no fast math.
option(TMNF_CUDA "Build the optional CUDA backend" OFF)
if(TMNF_CUDA)
	enable_language(CUDA)
	set(CMAKE_CUDA_STANDARD 17)
	set(CMAKE_CUDA_STANDARD_REQUIRED ON)
	if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES OR CMAKE_CUDA_ARCHITECTURES STREQUAL "")
		set(CMAKE_CUDA_ARCHITECTURES 120)
	endif()
	file(GLOB TMNF_CUDA_DEVICE_STUBS CONFIGURE_DEPENDS
		"${CMAKE_SOURCE_DIR}/src/cuda/dev/*.cu")
	add_library(tmnf_cuda STATIC
		${TMNF_CUDA_DEVICE_STUBS}
		"${CMAKE_SOURCE_DIR}/src/cuda/tmnf_cuda_env.cu")
	target_include_directories(tmnf_cuda PUBLIC
		"${CMAKE_SOURCE_DIR}/src" "${CMAKE_SOURCE_DIR}/src/cuda")
	set_target_properties(tmnf_cuda PROPERTIES
		CUDA_SEPARABLE_COMPILATION ON
		CUDA_RESOLVE_DEVICE_SYMBOLS ON
		POSITION_INDEPENDENT_CODE ON)
	set(TMNF_CUDA_EXACT_FLAGS
		$<$<COMPILE_LANGUAGE:CUDA>:-fmad=false>
		$<$<COMPILE_LANGUAGE:CUDA>:-prec-div=true>
		$<$<COMPILE_LANGUAGE:CUDA>:-prec-sqrt=true>
		$<$<COMPILE_LANGUAGE:CUDA>:-ftz=false>
		$<$<COMPILE_LANGUAGE:CUDA>:-lineinfo>)
	# Host-compiler FP policy for nvcc's host pass: GCC flags on POSIX,
	# /fp:precise for cl on Windows.
	if(WIN32)
		list(APPEND TMNF_CUDA_EXACT_FLAGS
			$<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=/fp:precise>)
	else()
		list(APPEND TMNF_CUDA_EXACT_FLAGS
			$<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-ffp-contract=off>
			$<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-fno-fast-math>
			$<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-Wall>)
	endif()
	target_compile_options(tmnf_cuda PRIVATE ${TMNF_CUDA_EXACT_FLAGS})
	# Device link-time optimization: the physics is split across one stub
	# per .c file, and without it every GmVec3 helper is an ABI call.
	set_target_properties(tmnf_cuda PROPERTIES INTERPROCEDURAL_OPTIMIZATION ON)
	# The LTO backend runs inside nvlink and does not inherit the compile-time
	# numerics flags; without these it contracts FMAs and the replays diverge
	# at tick 2. CMAKE_CUDA_FLAGS reaches the device-link step of a static
	# library, target_link_options does not.
	string(APPEND CMAKE_CUDA_FLAGS
		" -Xnvlink -Xnvvm=-fma=0 -Xnvlink -Xptxas=--fmad=false")
	set(TMNF_CUDA_MAXRREG "128" CACHE STRING
		"Register cap for the device LTO link (128: 16 warps/SM, +25% at 65k envs)")
	if(TMNF_CUDA_MAXRREG)
		string(APPEND CMAKE_CUDA_FLAGS
			" -Xnvlink -maxrregcount=${TMNF_CUDA_MAXRREG}")
	endif()
	target_link_libraries(tmnf_cuda PUBLIC tmnf_physics ${TMNF_MATH_LIB})
endif()
