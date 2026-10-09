#define LOGGER "odehashspace"

#include "fix/odehashspace.hpp"

#include "config.hpp"
#include "ext/logger.hpp"
#include "odehashspace_internal.hpp"
#include "routines.hpp"

#include <cstdint>
#include <cstring>

namespace kraken::fix::odehashspace {
    namespace {
        constexpr uintptr_t kCollide = 0x0087A360;
        constexpr uintptr_t kAllocatePairsSite = 0x0087A526;
        constexpr uintptr_t kInitializePairsSite = 0x0087A532;
        constexpr uintptr_t kAllocateBucketsSite = 0x0087A583;
        constexpr uintptr_t kInitializeBucketsSite = 0x0087A588;
        constexpr uintptr_t kAllocatePairNodeSite = 0x0087A5FE;
        constexpr uintptr_t kInitializePairNodeSite = 0x0087A609;
        constexpr uintptr_t kCleanupSite = 0x0087AA46;
        bool Matches(uintptr_t address, const uint8_t* expected, size_t size) {
            return std::memcmp(reinterpret_cast<const void*>(address), expected, size) == 0;
        }

        void __declspec(naked) InitializeBufferPointer() {
            __asm {
                push ebp
                mov ebp, esp
                sub esp, 5Ch
                push ebx
                mov dword ptr [ebp - 34h], 0
                mov dword ptr [ebp - 30h], 0
                push 0087A367h
                ret
            }
        }

        void __declspec(naked) AllocatePairsOnHeap() {
            __asm {
                pushfd
                pushad
                push dword ptr [ebp - 10h]
                push esi
                call AllocateTestedPairs
                add esp, 8
                mov dword ptr [ebp - 34h], eax
                test eax, eax
                jnz allocated

                popad
                popfd
                // The common cleanup path decrements dxHashSpace's in-collide counter.
                push 0087AA46h
                ret

            allocated:
                popad
                popfd
                push 0087A52Bh
                ret
            }
        }

        void __declspec(naked) InitializeHeapBuffer() {
            __asm {
                // ECX and EDX retain the original byte and dword counts for REP STOS.
                mov edi, dword ptr [ebp - 34h]
                xor eax, eax
                mov dword ptr [ebp - 34h], edi
                push 0087A539h
                ret
            }
        }

        void __declspec(naked) AllocateBucketsOnHeap() {
            __asm {
                pushfd
                pushad
                push esi
                push eax
                call AllocateBucketTable
                add esp, 8
                mov dword ptr [ebp - 30h], eax
                test eax, eax
                jnz allocated

                popad
                popfd
                push 0087AA46h
                ret

            allocated:
                popad
                popfd
                push 0087A588h
                ret
            }
        }

        void __declspec(naked) InitializeHeapBuckets() {
            __asm {
                mov edi, dword ptr [ebp - 30h]
                push 0087A593h
                ret
            }
        }

        void __declspec(naked) AllocatePairNodeOnHeap() {
            __asm {
                pushfd
                pushad
                call AllocatePairNode
                mov dword ptr [ebp - 38h], eax
                test eax, eax
                jnz allocated

                popad
                popfd
                push 0087AA46h
                ret

            allocated:
                popad
                popfd
                push 0087A603h
                ret
            }
        }

        void __declspec(naked) InitializeHeapPairNode() {
            __asm {
                mov eax, dword ptr [ebp - 38h]
                mov dword ptr [eax + 8], ecx
                mov ecx, dword ptr [ebp - 30h]
                push 0087A611h
                ret
            }
        }

        void __declspec(naked) FreeBuffersAndContinue() {
            __asm {
                pushfd
                pushad
                push dword ptr [ebp - 2Ch]
                push dword ptr [ebp - 30h]
                push dword ptr [ebp - 34h]
                call FreeCollisionScratch
                add esp, 0Ch
                mov dword ptr [ebp - 34h], 0
                mov dword ptr [ebp - 30h], 0

                popad
                popfd
                // Reproduce the displaced in-collide counter decrement.
                mov eax, dword ptr [ebp - 44h]
                add dword ptr [eax + 6Ch], -1
                push 0087AA4Dh
                ret
            }
        }
    }

    void Apply() {
        if (!Config::Instance().ode_hashspace_heap.value) {
            LOG_INFO("Disabled by [constants] ode_hashspace_heap=0");
            return;
        }

        static constexpr uint8_t prologue[] = { 0x55, 0x8B, 0xEC, 0x83, 0xEC, 0x5C, 0x53 };
        static constexpr uint8_t allocatePairs[] = { 0xE8, 0x55, 0xA9, 0x0E, 0x00 };
        static constexpr uint8_t initializePairs[] = { 0x8B, 0xFC, 0x33, 0xC0, 0x89, 0x7D, 0xCC };
        static constexpr uint8_t allocateBuckets[] = { 0xE8, 0xF8, 0xA8, 0x0E, 0x00 };
        static constexpr uint8_t initializeBuckets[] = {
            0x8B, 0xC4, 0x8D, 0x78, 0xFF, 0x83, 0xCF,
            0x0F, 0x83, 0xC7, 0x01
        };
        static constexpr uint8_t allocatePairNode[] = { 0xE8, 0x7D, 0xA8, 0x0E, 0x00 };
        static constexpr uint8_t initializePairNode[] = { 0x8B, 0xC4, 0x89, 0x48, 0x08, 0x8B, 0x4D, 0xD0 };
        static constexpr uint8_t cleanup[] = { 0x8B, 0x45, 0xBC, 0x83, 0x40, 0x6C, 0xFF };

        if (!Matches(kCollide, prologue, sizeof(prologue)) ||
            !Matches(kAllocatePairsSite, allocatePairs, sizeof(allocatePairs)) ||
            !Matches(kInitializePairsSite, initializePairs, sizeof(initializePairs)) ||
            !Matches(kAllocateBucketsSite, allocateBuckets, sizeof(allocateBuckets)) ||
            !Matches(kInitializeBucketsSite, initializeBuckets, sizeof(initializeBuckets)) ||
            !Matches(kAllocatePairNodeSite, allocatePairNode, sizeof(allocatePairNode)) ||
            !Matches(kInitializePairNodeSite, initializePairNode, sizeof(initializePairNode)) ||
            !Matches(kCleanupSite, cleanup, sizeof(cleanup))) {
            LOG_ERROR("dxHashSpace::collide patch skipped: unexpected executable code");
            return;
        }

        if (!InitializeScratchHeap()) {
            LOG_ERROR("Could not create a dedicated heap for dxHashSpace collision scratch data");
            return;
        }

        // dxHashSpace::collide used three dynamic stack allocations: the tested-pair
        // bitset, the bucket heads, and one 20-byte node per collision pair. Redirect
        // all three to the private heap. The original zeroing and hash/list operations
        // remain in place; the common epilogue walks the bucket chains and frees them.
        routines::Redirect(7, reinterpret_cast<void*>(kCollide), reinterpret_cast<void*>(&InitializeBufferPointer));
        routines::Redirect(5, reinterpret_cast<void*>(kAllocatePairsSite), reinterpret_cast<void*>(&AllocatePairsOnHeap));
        routines::Redirect(7, reinterpret_cast<void*>(kInitializePairsSite), reinterpret_cast<void*>(&InitializeHeapBuffer));
        routines::Redirect(5, reinterpret_cast<void*>(kAllocateBucketsSite), reinterpret_cast<void*>(&AllocateBucketsOnHeap));
        routines::Redirect(11, reinterpret_cast<void*>(kInitializeBucketsSite), reinterpret_cast<void*>(&InitializeHeapBuckets));
        routines::Redirect(5, reinterpret_cast<void*>(kAllocatePairNodeSite), reinterpret_cast<void*>(&AllocatePairNodeOnHeap));
        routines::Redirect(8, reinterpret_cast<void*>(kInitializePairNodeSite), reinterpret_cast<void*>(&InitializeHeapPairNode));
        routines::Redirect(7, reinterpret_cast<void*>(kCleanupSite), reinterpret_cast<void*>(&FreeBuffersAndContinue));
        LOG_INFO("Moved dxHashSpace collide bitset, buckets, and pair nodes from stack to heap");
    }
}
