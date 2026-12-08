// The single-threaded reactor repeatedly creates short-lived polygon containers.
#if defined(__wasm__) && !defined(__wasm_atomics__)
#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>

namespace {
constexpr unsigned smallest = 16;
constexpr unsigned largest = 8192;
constexpr unsigned classBytes = 16384;
constexpr unsigned classes = std::bit_width(largest / smallest);
static_assert(smallest >= alignof(std::max_align_t));
alignas(std::max_align_t) std::byte storage[classes][classBytes];
unsigned used[classes]{};
void* available[classes]{};
}

void* operator new(std::size_t size) {
    if (size <= largest) {
        const unsigned index = std::bit_width(std::max<unsigned>(size, smallest) - 1)
                             - std::countr_zero(smallest);
        if (void* slot = available[index]) {
            std::memcpy(&available[index], slot, sizeof(slot));
            return slot;
        }
        if (used[index] < classBytes) {
            auto* slot = storage[index] + used[index];
            used[index] += smallest << index;
            return slot;
        }
    }
    return ::operator new(size, std::align_val_t(alignof(std::max_align_t)));
}

void operator delete(void* ptr) noexcept {
    if (!ptr) return;
    const auto offset = reinterpret_cast<std::uintptr_t>(ptr) -
                        reinterpret_cast<std::uintptr_t>(storage);
    if (offset < sizeof(storage)) {
        auto& head = available[offset / classBytes];
        std::memcpy(ptr, &head, sizeof(head));
        head = ptr;
    } else {
        ::operator delete(ptr, std::align_val_t(alignof(std::max_align_t)));
    }
}

void operator delete(void* ptr, std::size_t) noexcept { ::operator delete(ptr); }
void* operator new[](std::size_t size) { return ::operator new(size); }
void operator delete[](void* ptr) noexcept { ::operator delete(ptr); }
void operator delete[](void* ptr, std::size_t) noexcept { ::operator delete(ptr); }
#endif
