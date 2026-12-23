/* Firmware without dynamic memory.
 *
 * Every way into the newlib heap is redirected here with the linker option --wrap and stops the
 * program. This is the run-time safety net; stm32_assert_no_heap() also checks the linked image
 * and fails the build if any of these functions is in it.
 */
#include <stddef.h>
#include <stdint.h>

static void __attribute__((noreturn)) HeapTrap(void)
{
    __asm volatile("cpsid i");
    while (1) {
        __asm volatile("bkpt #0"); /* heap used in a firmware that is built without one */
    }
}

/* clang-format off */
void* __wrap_malloc(size_t size) { (void)size; HeapTrap(); }
void* __wrap_calloc(size_t n, size_t size) { (void)n; (void)size; HeapTrap(); }
void* __wrap_realloc(void* ptr, size_t size) { (void)ptr; (void)size; HeapTrap(); }
void  __wrap_free(void* ptr) { (void)ptr; HeapTrap(); }
void* __wrap__malloc_r(void* reent, size_t size) { (void)reent; (void)size; HeapTrap(); }
void* __wrap__calloc_r(void* reent, size_t n, size_t size) { (void)reent; (void)n; (void)size; HeapTrap(); }
void* __wrap__realloc_r(void* reent, void* ptr, size_t size) { (void)reent; (void)ptr; (void)size; HeapTrap(); }
void  __wrap__free_r(void* reent, void* ptr) { (void)reent; (void)ptr; HeapTrap(); }
void* __wrap__sbrk(ptrdiff_t incr) { (void)incr; HeapTrap(); }
void* __wrap__sbrk_r(void* reent, ptrdiff_t incr) { (void)reent; (void)incr; HeapTrap(); }
/* clang-format on */

/* main() never returns, so destructors of static objects never run. Registering them would pull
 * in newlib's atexit list, which can call malloc(). */
int __aeabi_atexit(void* object, void (*destructor)(void*), void* dso)
{
    (void)object;
    (void)destructor;
    (void)dso;
    return 0;
}

int __cxa_atexit(void (*destructor)(void*), void* object, void* dso)
{
    (void)destructor;
    (void)object;
    (void)dso;
    return 0;
}

int atexit(void (*function)(void))
{
    (void)function;
    return 0;
}
