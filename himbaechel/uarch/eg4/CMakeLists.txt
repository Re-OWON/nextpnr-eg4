set(SOURCES
    constids.inc
    delay.cc
    eg4.cc
    eg4.h
    gfxids.inc
    open1_pins.inc
    pack.cc
    place.cc
    route_clock.cc
)

set(TEST_SOURCES
    tests/helpers.cc
)

add_nextpnr_himbaechel_microarchitecture(${uarch}
    CORE_SOURCES ${SOURCES}
    TEST_SOURCES ${TEST_SOURCES}
)

# EG4X20 chip database, one of:
#  - HIMBAECHEL_EG4_DB_DIR (formerly EG4_DB_DIR, still accepted): a Project Eagle chip database directory (eagle_20, written by `python -m prjeagle.importer`);
#    gen/arch_gen.py generates the .bba at build time (needs the prjeagle package: installed, or a checkout in
#    HIMBAECHEL_EG4_PRJEAGLE). The result must have the sha1 HIMBAECHEL_EG4_CHIPDB_SHA1 (empty: no check).
#  - IMPORT_BBA_FILES: a generated .bba from ${IMPORT_BBA_FILES}/himbaechel/uarch/eg4/chipdb-eg4x20.bba.
#  - HIMBAECHEL_EG4_CHIPDB: a prebuilt .bba.
#  - none: no chip database compiled in; pass it with --chipdb at run time.
set(HIMBAECHEL_EG4_DB_DIR "" CACHE PATH
    "Project Eagle chip database directory (eagle_20) to generate the EG4X20 chip database from")
# deprecated name of HIMBAECHEL_EG4_DB_DIR
set(EG4_DB_DIR "" CACHE PATH "Deprecated: use HIMBAECHEL_EG4_DB_DIR")
if (EG4_DB_DIR)
    message(DEPRECATION "EG4_DB_DIR is deprecated, use HIMBAECHEL_EG4_DB_DIR")
    if (NOT HIMBAECHEL_EG4_DB_DIR)
        set(HIMBAECHEL_EG4_DB_DIR ${EG4_DB_DIR})
    endif()
endif()
set(HIMBAECHEL_EG4_PRJEAGLE "" CACHE PATH
    "prjeagle checkout (directory holding the prjeagle package), if the package is not installed")
# sha1 of the .bba that gen/arch_gen.py writes from the prjeagle eagle_20 database (TD 5.0.3 import)
set(HIMBAECHEL_EG4_CHIPDB_SHA1 "db5c7e43b6486e4e86ea0a180623c7d3f6c657fe" CACHE STRING
    "Expected sha1 of the generated EG4X20 chip database (empty: no check)")
option(HIMBAECHEL_EG4_LUTPERM
    "Generate the chip database with LUT input permutation pips (gen/arch_gen.py --lutperm; OFF = other sha1)" ON)
set(HIMBAECHEL_EG4_CHIPDB "" CACHE FILEPATH
    "Path to a prebuilt EG4X20 chip database (.bba) to compile in")

set(eg4_bba ${HIMBAECHEL_EG4_CHIPDB})
if (NOT eg4_bba AND (HIMBAECHEL_EG4_DB_DIR OR IMPORT_BBA_FILES))
    set(eg4_gen_args --db ${HIMBAECHEL_EG4_DB_DIR})
    if (HIMBAECHEL_EG4_PRJEAGLE)
        list(APPEND eg4_gen_args --prjeagle ${HIMBAECHEL_EG4_PRJEAGLE})
    endif()
    if (HIMBAECHEL_EG4_LUTPERM)
        list(APPEND eg4_gen_args --lutperm)
    endif()
    if (HIMBAECHEL_EG4_CHIPDB_SHA1)
        list(APPEND eg4_gen_args --expect-sha1 ${HIMBAECHEL_EG4_CHIPDB_SHA1})
    endif()
    set(eg4_bba ${CMAKE_CURRENT_BINARY_DIR}/chipdb-eg4x20.bba)
    if (HIMBAECHEL_EG4_DB_DIR)
        message(STATUS "Himbächel-EG4: generating chip database from ${HIMBAECHEL_EG4_DB_DIR}")
    endif()
    add_bba_produce_command(
        TARGET  nextpnr-himbaechel-eg4-bba
        COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/gen/arch_gen.py
            ${eg4_gen_args}
            --bba ${eg4_bba}.new
            --meta ${CMAKE_CURRENT_BINARY_DIR}/eg4x20_meta.json
        OUTPUT
            ${eg4_bba}
        INPUTS
            ${CMAKE_CURRENT_SOURCE_DIR}/gen/arch_gen.py
            ${CMAKE_CURRENT_SOURCE_DIR}/constids.inc
            ${CMAKE_CURRENT_SOURCE_DIR}/gfxids.inc
    )
endif()
if (eg4_bba)
    message(STATUS "Himbächel-EG4: compiling chip database ${eg4_bba}")
    add_bba_compile_command(
        TARGET  nextpnr-himbaechel-eg4-chipdb
        OUTPUT  himbaechel/eg4/chipdb-eg4x20.bin
        INPUT   ${eg4_bba}
        MODE    binary
    )
else()
    message(STATUS "Himbächel-EG4: no chip database compiled in; pass --chipdb at run time")
endif()
