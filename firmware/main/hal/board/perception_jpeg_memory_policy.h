#pragma once
#include <cstddef>
namespace stackchan::perception::jpeg_memory {
struct Available { size_t internal, largest, dma, dma_largest; };
constexpr size_t kInternalReserve=16*1024, kLargestReserve=4096;
constexpr size_t kDmaReserve=3072, kDmaLargestReserve=768;
constexpr bool HasReserve(Available a) {
    return a.internal>=kInternalReserve && a.largest>=kLargestReserve &&
           a.dma>=kDmaReserve && a.dma_largest>=kDmaLargestReserve;
}
constexpr size_t BlockBytes(int width,int height,size_t bytes) {
    if(width!=320 || height!=240) return 0;
    if(bytes!=320u*240*2 && bytes!=320u*240*3) return 0;
    return bytes/15; // JPEG_SUBSAMPLE_420: 16 rows, 15 blocks
}
constexpr bool CanStage(Available a,size_t bytes) {
    // Conservative overhead for 64-byte alignment and allocation metadata.
    return bytes && HasReserve(a) && a.internal-kInternalReserve>=bytes+128 &&
        a.largest>=bytes+128 && a.dma-kDmaReserve>=bytes+128;
}
}
