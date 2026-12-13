// Compact pure-C LHA (-lh0-, -lh4-, -lh5-, -lh6-) decompressor for .ym and .vtx files
#pragma once
#include <stdint.h>

// Decode a raw LH4/LH5/LH6 stream (dicbit: 12 for lh4, 13 for lh5, 15 for lh6).
// Returns number of decompressed bytes written (expected == orig_size), or 0 on error.
uint32_t lha_decode_raw(const uint8_t *src, uint32_t src_len,
                        uint8_t *dst, uint32_t orig_size, int dicbit);

// Inspect an LHA archive header and extract the first member into dst (up to dst_cap).
// Returns decompressed size (> 0) on success, 0 if not an LHA archive or unsupported/error.
uint32_t lha_extract_first(const uint8_t *src, uint32_t src_len,
                           uint8_t *dst, uint32_t dst_cap);
