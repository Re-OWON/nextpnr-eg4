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

# The EG4X20 chip database is generated outside nextpnr (from the TD device database). Either compile a prebuilt
# .bba into share/himbaechel/eg4/ (HIMBAECHEL_EG4_CHIPDB, or IMPORT_BBA_FILES/himbaechel/uarch/eg4/chipdb-eg4x20.bba),
# or leave both unset and pass the database with --chipdb at run time.
set(HIMBAECHEL_EG4_CHIPDB "" CACHE FILEPATH
    "Path to a prebuilt EG4X20 chip database (.bba) to compile in")
set(eg4_bba ${HIMBAECHEL_EG4_CHIPDB})
if (NOT eg4_bba AND IMPORT_BBA_FILES)
    set(eg4_bba ${IMPORT_BBA_FILES}/himbaechel/uarch/eg4/chipdb-eg4x20.bba)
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
