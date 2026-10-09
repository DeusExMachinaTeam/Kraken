#define LOGGER "odehashspace"

#include "odehashspace_internal.hpp"

#include "ext/logger.hpp"

#include <Windows.h>
#include <cstdint>
#include <limits>

namespace kraken::fix::odehashspace {
    namespace {
        HANDLE g_scratchHeap = nullptr;
        volatile LONG g_allocationFailureReported = 0;

        void ReportAllocationFailure(const char* allocation, size_t requestedBytes) {
            if (InterlockedCompareExchange(&g_allocationFailureReported, 1, 0) == 0) {
                LOG_ERROR("Could not allocate dxHashSpace %s on heap (%llu bytes); skipping this collide pass",
                          allocation, static_cast<unsigned long long>(requestedBytes));
            }
        }
    }

    bool InitializeScratchHeap() {
        g_scratchHeap = HeapCreate(0, 0, 0);
        return g_scratchHeap != nullptr;
    }

    void* __cdecl AllocateTestedPairs(uint32_t requestedBytes, int32_t geomCount) {
        if (geomCount < 0) {
            ReportAllocationFailure("tested-pairs bitset", requestedBytes);
            return nullptr;
        }

        const size_t count = static_cast<size_t>(geomCount);
        const size_t rowBytes = (count + 7u) / 8u;
        if (count != 0 && rowBytes > (std::numeric_limits<size_t>::max)() / count) {
            ReportAllocationFailure("tested-pairs bitset", requestedBytes);
            return nullptr;
        }

        const size_t expectedBytes = count * rowBytes;
        // _alloca rounds to four bytes, but the engine zeroes the unrounded bitset length.
        if (expectedBytes != static_cast<size_t>(requestedBytes)) {
            ReportAllocationFailure("tested-pairs bitset", requestedBytes);
            return nullptr;
        }

        const size_t allocationBytes = expectedBytes == 0 ? 1 : expectedBytes;
        void* buffer = g_scratchHeap ? HeapAlloc(g_scratchHeap, 0, allocationBytes) : nullptr;
        if (!buffer)
            ReportAllocationFailure("tested-pairs bitset", allocationBytes);
        return buffer;
    }

    void* __cdecl AllocateBucketTable(uint32_t requestedBytes, uint32_t bucketCount) {
        const uint64_t bytes = static_cast<uint64_t>(bucketCount) * sizeof(void*) + 16u;
        if (bytes != requestedBytes || bytes > (std::numeric_limits<size_t>::max)()) {
            ReportAllocationFailure("hash bucket table", requestedBytes);
            return nullptr;
        }

        void* buckets = g_scratchHeap
            ? HeapAlloc(g_scratchHeap, 0, static_cast<size_t>(bytes))
            : nullptr;
        if (!buckets)
            ReportAllocationFailure("hash bucket table", static_cast<size_t>(bytes));

        return buckets;
    }

    void* __cdecl AllocatePairNode() {
        constexpr size_t kPairNodeBytes = 0x14;
        void* node = g_scratchHeap
            ? HeapAlloc(g_scratchHeap, 0, kPairNodeBytes)
            : nullptr;
        if (!node)
            ReportAllocationFailure("pair-list node", kPairNodeBytes);

        return node;
    }

    void __cdecl FreeCollisionScratch(void* testedPairs, void* bucketTable,
                                      uint32_t bucketCount) {
        if (!g_scratchHeap)
            return;

        auto** buckets = static_cast<void**>(bucketTable);
        if (buckets) {
            for (uint32_t i = 0; i < bucketCount; ++i) {
                void* node = buckets[i];
                while (node) {
                    void* next = *static_cast<void**>(node);
                    HeapFree(g_scratchHeap, 0, node);
                    node = next;
                }
            }

            HeapFree(g_scratchHeap, 0, buckets);
        }

        if (testedPairs)
            HeapFree(g_scratchHeap, 0, testedPairs);
    }
}
