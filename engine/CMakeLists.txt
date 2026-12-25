# The engine: the control processor and the DSP running together, the analog circuit around them, the sample
# rate converter and the reader for the firmware file. podengine.cpp includes ../cosim/main.cpp, which holds
# the machinery that runs the two processors.
set(ZLIB_DIR "${PROJECT_SOURCE_DIR}/third_party/zlib")
set(ZLIB_SOURCES
    "${ZLIB_DIR}/adler32.c" "${ZLIB_DIR}/crc32.c" "${ZLIB_DIR}/inffast.c" "${ZLIB_DIR}/inflate.c"
    "${ZLIB_DIR}/inftrees.c" "${ZLIB_DIR}/uncompr.c" "${ZLIB_DIR}/zutil.c")
set(ARMCORE_DIR "${PROJECT_SOURCE_DIR}/armcore")

add_library(podengine STATIC EXCLUDE_FROM_ALL
    podengine.cpp podalloc.cpp podresample.cpp poddecode.cpp
    "${ARMCORE_DIR}/armcore.cpp" "${ARMCORE_DIR}/unicorn_calls.cpp"
    ${ZLIB_SOURCES})
target_include_directories(podengine
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${PROJECT_SOURCE_DIR}/cosim" "${ARMCORE_DIR}"
           "${PROJECT_SOURCE_DIR}/third_party/dsp56300/source"
    PRIVATE "${ZLIB_DIR}")
target_link_libraries(podengine PUBLIC dsp56kEmu ws2_32 winmm avrt)
target_compile_options(podengine PRIVATE /O2 /fp:fast /permissive- /Zc:__cplusplus)
target_compile_definitions(podengine PUBLIC _USE_MATH_DEFINES NOMINMAX COSIM_HAVE_JIT=1)

if(LABEAN_TOOLS)
    # poddecode <firmware file> <out>: the firmware file's contents, as the engine sees them
    add_executable(poddecode poddecode_main.cpp poddecode.cpp ${ZLIB_SOURCES})
    target_include_directories(poddecode PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${ZLIB_DIR}")

    # cosim: the two processors in lockstep, always the same output for the same input
    add_executable(cosim "${PROJECT_SOURCE_DIR}/cosim/main.cpp" "${ARMCORE_DIR}/armcore.cpp" "${ARMCORE_DIR}/unicorn_calls.cpp")
    target_include_directories(cosim PRIVATE "${ARMCORE_DIR}" "${PROJECT_SOURCE_DIR}/third_party/dsp56300/source")
    target_link_libraries(cosim PRIVATE dsp56kEmu ws2_32 winmm)
    target_compile_options(cosim PRIVATE /O2 /fp:fast /permissive- /Zc:__cplusplus)
    target_compile_definitions(cosim PRIVATE _USE_MATH_DEFINES NOMINMAX COSIM_HAVE_JIT=1)
endif()
