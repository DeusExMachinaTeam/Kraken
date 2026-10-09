#ifndef KRAKEN_FIX_ODEHASHSPACE_INTERNAL_HPP
#define KRAKEN_FIX_ODEHASHSPACE_INTERNAL_HPP

#include <cstdint>

namespace kraken::fix::odehashspace {
    bool InitializeScratchHeap();
    void* __cdecl AllocateTestedPairs(uint32_t requestedBytes, int32_t geomCount);
    void* __cdecl AllocateBucketTable(uint32_t requestedBytes, uint32_t bucketCount);
    void* __cdecl AllocatePairNode();
    void __cdecl FreeCollisionScratch(void* testedPairs, void* bucketTable,
                                      uint32_t bucketCount);
}

#endif
