// Deterministic 64-bit hashing for keys and input fingerprints.
#pragma once

#include <cstdint>
#include <string>

inline uint64_t fnv1a64(const std::string& text,
                        uint64_t hash = 1469598103934665603ULL) {
    for (unsigned char c : text) {
        hash ^= c;
        hash *= 1099511628211ULL;
    }
    return hash;
}
