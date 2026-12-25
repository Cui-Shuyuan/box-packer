// Thread-safe global de-duplication registry for canonical search states.
#pragma once

#include "core/hash.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

class VisitedRegistry {
    static constexpr std::size_t SHARDS = 64;
    struct Bucket {
        std::mutex m;
        std::unordered_map<std::uint64_t, std::vector<std::string>> byHash;
    };
    std::array<Bucket, SHARDS> shards;
    std::atomic<std::size_t> bytes{0};

public:
    bool try_register(const std::string& key, std::uint64_t hash) {
        Bucket& b = shards[hash % SHARDS];
        std::lock_guard<std::mutex> lk(b.m);
        auto& v = b.byHash[hash];
        for (auto& s : v)
            if (s == key)
                return false;
        v.push_back(key);
        bytes.fetch_add(key.size() + 32, std::memory_order_relaxed);
        return true;
    }
    bool insert_raw(const std::string& key) {
        return try_register(key, fnv1a64(key));
    }
    std::size_t memory_bytes() const {
        return bytes.load(std::memory_order_relaxed);
    }
    std::vector<std::string> all_keys() {
        std::vector<std::string> out;
        for (auto& b : shards) {
            std::lock_guard<std::mutex> lk(b.m);
            for (auto& [h, v] : b.byHash)
                for (auto& s : v)
                    out.push_back(s);
        }
        return out;
    }
    std::size_t count() {
        std::size_t n = 0;
        for (auto& b : shards) {
            std::lock_guard<std::mutex> lk(b.m);
            for (auto& [h, v] : b.byHash)
                n += v.size();
        }
        return n;
    }
    void clear() {
        for (auto& b : shards) {
            std::lock_guard<std::mutex> lk(b.m);
            b.byHash.clear();
        }
        bytes.store(0, std::memory_order_relaxed);
    }
};
