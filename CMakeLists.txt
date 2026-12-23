cmake_minimum_required(VERSION 3.20)
project(ahmp3 VERSION 2.0.0 LANGUAGES C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
option(AHCODECS_C_REFERENCE "Build the original C implementation for comparison" OFF)

option(AHMP3_ASAN "Build with AddressSanitizer" OFF)

if(MSVC)
  add_compile_options(/W4 /WX /utf-8 /fp:fast)
  if(AHMP3_ASAN)
    add_compile_options(/fsanitize=address /Zi)
    add_link_options(/INCREMENTAL:NO)
  endif()
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
else()
  add_compile_options(-Wall -Wextra -Werror -O2)
endif()

if(AHCODECS_C_REFERENCE)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
  # The library is not named ahmp3: the command line tool is, and on Windows
  # the two would both claim ahmp3.lib and ahmp3.pdb.
  add_library(ahcodecs STATIC
    src/ahmp3_tables.c
    src/ahmp3_huff.c
    src/ahmp3_decode.c
    src/ahmp3_layer12.c
    src/ahmp3_bitstream.c
    src/ahmp3_encode.c
    src/ahwav.c
    src/ahflac.c
    src/ahaac_tables.c
    src/ahaac_decode.c
    src/ahm4a.c
    src/ahalac.c
    src/ahogg.c
    src/ahvorbis.c
    src/ahopus.c
    src/ahopus_silk.c
    src/ahopus_celt.c
    src/ahopus_tables.c
    src/ahreader.c
    src/ahresample.c
    src/ahmix.c)
  target_include_directories(ahcodecs PUBLIC include)
  if(NOT MSVC)
    target_link_libraries(ahcodecs PUBLIC m)
  endif()

  add_executable(ahmp3_tool tools/ahmp3.c)
  set_target_properties(ahmp3_tool PROPERTIES OUTPUT_NAME ahmp3)
  target_link_libraries(ahmp3_tool ahcodecs)

else()
  find_program(CARGO cargo REQUIRED)
  set(cargo_dir "${CMAKE_CURRENT_SOURCE_DIR}/target")
  set(library "${CMAKE_STATIC_LIBRARY_PREFIX}ahcodecs${CMAKE_STATIC_LIBRARY_SUFFIX}")
  set(cargo_args build --lib --release)
  if(AHMP3_ASAN)
    set(cargo_dir "${CMAKE_CURRENT_BINARY_DIR}/instrumented")
    set(cargo_args rustc --lib --release -- -Zsanitizer=address)
  endif()
  add_custom_target(rust_library
    COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${cargo_dir}" "${CARGO}" ${cargo_args}
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    BYPRODUCTS "${cargo_dir}/release/${library}"
    VERBATIM)
  add_library(ahcodecs STATIC IMPORTED GLOBAL)
  set_target_properties(ahcodecs PROPERTIES
    IMPORTED_LOCATION "${cargo_dir}/release/${library}"
    INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/include")
  add_dependencies(ahcodecs rust_library)
  if(WIN32)
    target_link_libraries(ahcodecs INTERFACE ws2_32 userenv advapi32 bcrypt ntdll)
  elseif(UNIX)
    target_link_libraries(ahcodecs INTERFACE m pthread ${CMAKE_DL_LIBS})
  endif()
  add_custom_target(ahmp3_tool ALL
    COMMAND "${CARGO}" build --release --bin ahmp3
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    VERBATIM)
endif()

add_executable(ahmp3_tests
  tests/tests.c
  tests/test_layers.c
  tests/test_wav.c
  tests/test_flac.c
  tests/test_aac.c
  tests/test_alac.c
  tests/test_vorbis.c
  tests/test_opus.c
  tests/test_convert.c
  tests/test_reader.c
  tests/test_chain.c)
target_link_libraries(ahmp3_tests ahcodecs)
# Small files kept in the repository: HE-AAC made by Windows' AAC encoder.
target_compile_definitions(ahmp3_tests PRIVATE AHMP3_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures")
