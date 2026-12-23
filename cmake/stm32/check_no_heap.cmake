# Post-link check used by stm32_assert_no_heap(): fails if the image contains heap, exception or
# RTTI code. Usage: cmake -DNM=<nm> -DELF=<file> -P check_no_heap.cmake
execute_process(
    COMMAND ${NM} --defined-only ${ELF}
    OUTPUT_VARIABLE SYMBOLS
    RESULT_VARIABLE RESULT)
if(NOT RESULT EQUAL 0 OR SYMBOLS STREQUAL "")
    message(FATAL_ERROR "Could not read the symbols of ${ELF}")
endif()

string(REPLACE "\n" ";" SYMBOLS "${SYMBOLS}")
set(HEAP "(__wrap_)?(malloc|calloc|realloc|free|_malloc_r|_calloc_r|_realloc_r|_free_r|_sbrk|_sbrk_r)")
set(NEW_DELETE "_Zn[wa]j.*|_Zd[la]Pv.*") # operator new, new[], delete, delete[]
set(EXCEPTIONS "__cxa_(throw|rethrow|allocate_exception|begin_catch)|_Unwind_(RaiseException|Resume)|__gxx_personality_v0")
set(RTTI "_ZTI.*|_ZTS.*|__dynamic_cast")
set(FOUND "")
foreach(LINE ${SYMBOLS})
    if(LINE MATCHES " [A-Za-z] (${HEAP}|${NEW_DELETE}|${EXCEPTIONS}|${RTTI})$")
        string(APPEND FOUND "\n  ${LINE}")
    endif()
endforeach()

if(FOUND)
    message(FATAL_ERROR "${ELF} must not contain heap, exception or RTTI code, but it has:${FOUND}\n"
                        "Look the symbol up in the cross reference table of the .map file to see who uses it.")
endif()
get_filename_component(NAME ${ELF} NAME)
message("${NAME}: no heap, exception or RTTI symbols")
