#include <cstdlib>
#include <new>

#ifdef __EXCEPTIONS
#error "Use the standard allocator when C++ exceptions are enabled"
#endif

// The SDK builds OBK with -fno-exceptions. Keep the SDK's wrapped heap,
// zero-size rule and new-handler retry without linking a bad_alloc throw.
void *operator new(std::size_t size) {
    for (;;) {
        if (void *p = std::malloc(size ? size : 1))
            return p;
        std::new_handler handler = std::get_new_handler();
        if (!handler)
            std::abort();
        handler();
    }
}
