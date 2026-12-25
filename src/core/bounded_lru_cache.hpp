// A small, bounded, collision-safe LRU cache.
//
// The cache is deliberately self-contained (global namespace) so it can be
// included by formal modules without inheriting the packing code's namespace
// conventions.  Hashes are only bucket selectors: every lookup additionally
// checks the complete key with the supplied exact-equality predicate.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace packing_tools {

// Compile-time policy used to estimate the payload bytes owned by one cache
// entry.  The cache itself adds sizeof(Entry) to this estimate.  A policy is a
// struct with: static std::size_t bytes(const Key&, const Value&).
template <class Key, class Value> struct DefaultLruPayloadBytes {
    static std::size_t bytes(const Key&, const Value&) {
        return 0;
    }
};

template <class Key, class Value, class Hash = std::hash<Key>, class Equal = std::equal_to<Key>,
          class PayloadBytes = DefaultLruPayloadBytes<Key, Value>>
class BoundedLruCache {
    struct Entry {
        Key key;
        Value value;
        std::uint64_t hash = 0;
        std::uint64_t tick = 0;
        std::size_t bytes = 0;
    };

    std::size_t max_entries_ = 0;
    std::size_t max_bytes_ = 0;
    std::size_t bytes_ = 0;
    std::uint64_t tick_ = 0;
    std::uint64_t inserts_ = 0;
    std::uint64_t evictions_ = 0;
    std::vector<Entry> entries_;
    // Hash -> indices into entries_.  Indices are rebuilt after structural
    // changes; a bucket is never trusted without a full Equal comparison.
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> buckets_;

    void rebuild_buckets() {
        buckets_.clear();
        buckets_.reserve(entries_.size() * 2 + 1);
        for (std::size_t i = 0; i < entries_.size(); ++i)
            buckets_[entries_[i].hash].push_back(i);
    }

    void remove_entry(std::size_t index) {
        bytes_ -= entries_[index].bytes;
        entries_.erase(entries_.begin() + static_cast<std::ptrdiff_t>(index));
    }

    void evict_lru() {
        if (entries_.empty())
            return;
        std::size_t victim = 0;
        for (std::size_t i = 1; i < entries_.size(); ++i)
            if (entries_[i].tick < entries_[victim].tick)
                victim = i;
        remove_entry(victim);
    }

public:
    struct Snapshot {
        std::size_t entries = 0;
        std::size_t bytes = 0;
        std::uint64_t inserts = 0;
        std::uint64_t evictions = 0;
    };

    BoundedLruCache(std::size_t max_entries, std::size_t max_bytes)
        : max_entries_(max_entries), max_bytes_(max_bytes) {}

    // Probe may be a heterogeneous view (for example a pointer/string_view
    // pair) as long as Hash and Equal provide matching overloads.  A hit
    // requires full-key equality; the bucket hash alone is never sufficient.
    template <class ProbeKey> std::optional<Value> get(const ProbeKey& key) {
        const std::uint64_t hash = static_cast<std::uint64_t>(Hash{}(key));
        auto bucket = buckets_.find(hash);
        if (bucket == buckets_.end())
            return std::nullopt;
        for (std::size_t index : bucket->second) {
            if (!Equal{}(entries_[index].key, key))
                continue;
            entries_[index].tick = ++tick_;
            return entries_[index].value;
        }
        return std::nullopt;
    }

    void put(Key key, Value value) {
        if (max_entries_ == 0 || max_bytes_ == 0)
            return;
        const std::size_t payload_bytes = PayloadBytes::bytes(key, value);
        if (max_bytes_ < sizeof(Entry) || payload_bytes > max_bytes_ - sizeof(Entry))
            return;
        const std::size_t entry_bytes = sizeof(Entry) + payload_bytes;
        if (entry_bytes > max_bytes_)
            return;
        const std::uint64_t hash = static_cast<std::uint64_t>(Hash{}(key));
        for (std::size_t i = 0; i < entries_.size(); ++i) {
            Entry& entry = entries_[i];
            if (!Equal{}(entry.key, key))
                continue;
            bytes_ -= entry.bytes;
            // Keep the stored exact key object when it is already equal.  Its
            // capacity is the allocation actually retained by the cache.
            entry.hash = hash;
            entry.tick = ++tick_;
            entry.bytes = entry_bytes;
            entry.value = std::move(value);
            bytes_ += entry_bytes;
            return;
        }
        while (!entries_.empty() && (entries_.size() >= max_entries_ || bytes_ + entry_bytes > max_bytes_)) {
            evict_lru();
            ++evictions_;
        }
        Entry entry;
        entry.key = std::move(key);
        entry.value = std::move(value);
        entry.hash = hash;
        entry.tick = ++tick_;
        entry.bytes = entry_bytes;
        bytes_ += entry_bytes;
        entries_.push_back(std::move(entry));
        rebuild_buckets();
        ++inserts_;
    }

    void clear() {
        entries_.clear();
        buckets_.clear();
        bytes_ = 0;
        tick_ = 0;
        inserts_ = 0;
        evictions_ = 0;
    }

    std::size_t entry_count() const {
        return entries_.size();
    }
    std::size_t byte_count() const {
        return bytes_;
    }
    Snapshot snapshot() const {
        return {entries_.size(), bytes_, inserts_, evictions_};
    }
};

} // namespace packing_tools
