include(CheckIPOSupported)

option(PS2X_ENABLE_LTO "Link Release targets with interprocedural optimization" ON)

check_ipo_supported(RESULT IPO_SUPPORTED OUTPUT IPO_ERROR)

find_program(PS2X_LLD_PROGRAM NAMES ld.lld)
# "all" = every hardware thread. ThinLTO jobs on large generated code are memory-hungry; lower this
# on machines short of memory.
set(PS2X_THINLTO_JOBS "all" CACHE STRING "ThinLTO backend jobs for lld (number or 'all')")

function(EnableFastReleaseMode TargetName)
    message("> Enabling optimization for: ${TargetName}")
    if(MSVC)
        target_compile_options(${TargetName} PRIVATE
            $<$<CONFIG:Release>:
                /O2 # speed
                /Ob2 # inline aggressively
                /Oi # intrinsics
                /GL # whole program opt
                /Gy # function-level linking
                /Gw # global data in COMDAT
                /GF # string pooling
                /Zc:inline # remove unreferenced inline
                /fp:fast # fast math (graphics friendly)
                /DNDEBUG
                /arch:AVX2 # Advanced Vector Extensions 2
                /GS- # Disable Buffer Security Check (faster)
                /Qspectre- # Disable Spectre mitigations (faster)
            >
        )

        if(TARGET ${TargetName})
            target_link_options(${TargetName} PRIVATE
                $<$<CONFIG:Release>:
                    /LTCG # link-time code generation
                    /OPT:REF # remove unreferenced
                    /OPT:ICF # fold identical COMDATs
                >
            )
        endif()
    endif()

    # ThinLTO over thousands of generated functions needs many GB per link; iteration builds turn it off.
    if(NOT PS2X_ENABLE_LTO)
        return()
    endif()

    if(IPO_SUPPORTED)
        set_property(TARGET ${TargetName} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
        # With clang + lld: ThinLTO on every hardware thread (the default is one per physical
        # core) and a cache, so a relink re-optimises only the modules that changed.
        if(CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND NOT MSVC AND PS2X_LLD_PROGRAM)
            get_target_property(_ps2x_type ${TargetName} TYPE)
            if(_ps2x_type STREQUAL "EXECUTABLE" OR _ps2x_type STREQUAL "SHARED_LIBRARY")
                target_link_options(${TargetName} PRIVATE
                    $<$<CONFIG:Release,RelWithDebInfo>:-fuse-ld=lld>
                    $<$<CONFIG:Release,RelWithDebInfo>:LINKER:--thinlto-jobs=${PS2X_THINLTO_JOBS}>
                    $<$<CONFIG:Release,RelWithDebInfo>:LINKER:--thinlto-cache-dir=${CMAKE_BINARY_DIR}/thinlto-cache>
                )
            endif()
        endif()
    else()
        message(WARNING "Interprocedural optimization not supported: ${ipo_error}")
    endif()
endfunction()