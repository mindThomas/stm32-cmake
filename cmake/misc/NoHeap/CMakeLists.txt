# Link with stm32_assert_no_heap(<target>) rather than directly, so that the image is checked too
add_library(NoHeap INTERFACE)
target_sources(NoHeap INTERFACE NoHeap.c)
foreach(
    FUNCTION
    malloc
    calloc
    realloc
    free
    _malloc_r
    _calloc_r
    _realloc_r
    _free_r
    _sbrk
    _sbrk_r)
    target_link_options(NoHeap INTERFACE "-Wl,--wrap=${FUNCTION}")
endforeach()
