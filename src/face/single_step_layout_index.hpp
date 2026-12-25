#pragma once

// Generic full/drop-one index for single-step layout graphs.
//
// The index stores compact NodeId values, not shared_ptr<Node>, in every
// adjacency bucket.  A single central node table owns the NodePtrs.  Full-key
// entries also store only NodeId; equality is checked against the node's own
// authoritative semantic key, so the index never keeps a duplicate Key copy.

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

template <class Node, class FullKey, class PartId, class DropKey = FullKey> class SingleStepLayoutIndex {
public:
    using NodePtr = std::shared_ptr<Node>;
    using NodeId = uint32_t;
    using FullKeyFn = std::function<FullKey(const Node&)>;
    using PartCountFn = std::function<size_t(const Node&)>;
    using PartIdFn = std::function<PartId(const Node&, size_t)>;
    using DropKeyFn = std::function<DropKey(const Node&, size_t)>;
    using FullHashFn = std::function<size_t(const FullKey&)>;
    using PartHashFn = std::function<size_t(const PartId&)>;
    using PartEqFn = std::function<bool(const PartId&, const PartId&)>;
    using DropHashFn = std::function<size_t(const DropKey&)>;
    using DropEqFn = std::function<bool(const DropKey&, const DropKey&)>;
    using NodeLayoutKeyFn = std::function<DropKey(const Node&)>;
    using NodeIdFn = std::function<NodeId(const Node&)>;
    using NodeFullEqFn = std::function<bool(const Node&, const FullKey&)>;

    struct Stats {
        uint64_t full_lookups = 0;
        uint64_t drop_lookups = 0;
        uint64_t layout_lookups = 0;
        uint64_t full_hits = 0;
        uint64_t drop_hits = 0;
        uint64_t layout_hits = 0;
        uint64_t bucket_nodes_visited = 0;
        uint64_t explicit_edges = 0;
        uint64_t neighbor_queries = 0;
        uint64_t full_scan_calls = 0;
        size_t peak_drop_bucket = 0;
    };

    struct InsertResult {
        NodePtr node;
        bool inserted = false;
        bool found_existing = false;
        size_t explicit_neighbors_linked = 0;
    };

    SingleStepLayoutIndex(FullKeyFn full_key_fn, PartCountFn part_count_fn, PartIdFn part_id_fn,
                          DropKeyFn drop_key_fn, FullHashFn full_hash_fn, PartHashFn part_hash_fn,
                          PartEqFn part_eq_fn, DropHashFn drop_hash_fn, DropEqFn drop_eq_fn,
                          NodeLayoutKeyFn node_layout_key_fn, NodeIdFn node_id_fn,
                          NodeFullEqFn node_full_eq_fn)
        : full_key_(std::move(full_key_fn)), part_count_(std::move(part_count_fn)),
          part_id_(std::move(part_id_fn)), drop_key_(std::move(drop_key_fn)),
          full_hash_(std::move(full_hash_fn)), part_hash_(std::move(part_hash_fn)),
          part_eq_(std::move(part_eq_fn)), drop_hash_(std::move(drop_hash_fn)),
          drop_eq_(std::move(drop_eq_fn)), node_layout_key_(std::move(node_layout_key_fn)),
          node_id_(std::move(node_id_fn)), node_full_eq_(std::move(node_full_eq_fn)) {}

    const Stats& stats() const {
        return stats_;
    }

    std::vector<NodePtr> lookup_full(const FullKey& key) {
        ++stats_.full_lookups;
        auto found = full_buckets_.find(full_hash_(key));
        if (found == full_buckets_.end())
            return {};
        for (const auto& entry : found->second) {
            const auto node = resolve(entry.node);
            if (!node || !node_full_eq_(*node, key))
                continue;
            ++stats_.full_hits;
            return {node};
        }
        return {};
    }

    // All semantic nodes whose layout-only key equals key.
    std::vector<NodePtr> lookup_layout(const DropKey& key) {
        ++stats_.layout_lookups;
        std::vector<NodePtr> out;
        auto found = layout_buckets_.find(drop_hash_(key));
        if (found == layout_buckets_.end())
            return out;
        for (const NodeId id : found->second) {
            const auto node = resolve(id);
            if (!node || !drop_eq_(layout_key_of(*node), key))
                continue;
            ++stats_.layout_hits;
            out.push_back(node);
        }
        return out;
    }

    std::vector<NodePtr> lookup_drop(const DropKey& remaining, const PartId& part) {
        bool has_more = false;
        return lookup_drop_page(remaining, part, 0, std::numeric_limits<size_t>::max(), has_more);
    }

    // Paginated Drop-bucket read.  IDs are resolved only for the returned page.
    std::vector<NodePtr> lookup_drop_page(const DropKey& remaining, const PartId& part, size_t offset,
                                          size_t limit, bool& has_more) {
        ++stats_.drop_lookups;
        has_more = false;
        auto* entry = find_drop_entry(remaining);
        if (!entry)
            return {};
        for (const auto& bucket : entry->part_buckets) {
            if (!part_eq_(bucket.part, part))
                continue;
            ++stats_.drop_hits;
            if (offset >= bucket.nodes.size())
                return {};
            const size_t end = std::min(bucket.nodes.size(), offset + limit);
            std::vector<NodePtr> page;
            page.reserve(end - offset);
            for (size_t i = offset; i < end; ++i)
                if (auto node = resolve(bucket.nodes[i]))
                    page.push_back(move(node));
            has_more = end < bucket.nodes.size();
            return page;
        }
        return {};
    }

    InsertResult insert(const NodePtr& node) {
        if (!node)
            throw std::runtime_error("SingleStepLayoutIndex cannot insert null");
        const NodeId id = node_id_(*node);
        if (nodes_by_id_.size() <= id)
            nodes_by_id_.resize(static_cast<size_t>(id) + 1);
        if (nodes_by_id_[id] && nodes_by_id_[id].get() != node.get())
            throw std::runtime_error("SingleStepLayoutIndex duplicate NodeId");
        const FullKey key = full_key_(*node);
        auto& bucket = full_buckets_[full_hash_(key)];
        for (const auto& entry : bucket) {
            const auto existing = resolve(entry.node);
            if (!existing || !node_full_eq_(*existing, key))
                continue;
            ++stats_.full_hits;
            if (existing.get() == node.get())
                return {existing, false, true, 0};
            return {existing, false, true, 0};
        }
        nodes_by_id_[id] = node;
        bucket.push_back(FullKeyEntry{id});
        ++full_node_count_;

        const DropKey node_layout_key = layout_key_of(*node);
        layout_buckets_[drop_hash_(node_layout_key)].push_back(id);

        size_t linked = 0;
        const size_t parts = part_count_(*node);
        for (size_t i = 0; i < parts; ++i) {
            const DropKey remaining = drop_key_(*node, i);
            const PartId part = part_id_(*node, i);
            auto* entry = find_or_create_drop_entry(remaining, id, i);
            auto& pb = part_bucket(*entry, part);
            pb.nodes.push_back(id);
            stats_.peak_drop_bucket = std::max(stats_.peak_drop_bucket, pb.nodes.size());
            for (const auto& smaller : lookup_layout(remaining)) {
                const NodeId smaller_id = node_id_(*smaller);
                if (smaller_id != id && connect(id, smaller_id))
                    ++linked;
            }
        }
        if (auto* larger = find_drop_entry(node_layout_key)) {
            for (auto& pb : larger->part_buckets)
                for (const NodeId child_id : pb.nodes)
                    if (child_id != id && connect(id, child_id))
                        ++linked;
        }
        stats_.explicit_edges += linked;
        return {node, true, false, linked};
    }

    // Known direct neighbors, including lazy move-bucket members.
    std::vector<NodePtr> neighbors(const NodePtr& node, size_t max_count = std::numeric_limits<size_t>::max(),
                                   bool* truncated = nullptr) {
        ++stats_.neighbor_queries;
        std::vector<NodePtr> out;
        std::unordered_set<NodeId> seen;
        const NodeId id = node_id_(*node);
        auto add = [&](NodeId candidate_id) {
            if (candidate_id == id || !seen.insert(candidate_id).second)
                return;
            auto candidate = resolve(candidate_id);
            if (candidate)
                out.push_back(move(candidate));
        };
        auto explicit_found = explicit_neighbors_.find(id);
        if (explicit_found != explicit_neighbors_.end())
            for (const NodeId neighbor : explicit_found->second)
                add(neighbor);
        const size_t parts = part_count_(*node);
        for (size_t i = 0; i < parts; ++i) {
            const DropKey remaining = drop_key_(*node, i);
            const PartId part = part_id_(*node, i);
            auto* entry = find_drop_entry(remaining);
            if (!entry)
                continue;
            for (auto& bucket : entry->part_buckets) {
                if (!part_eq_(bucket.part, part))
                    continue;
                for (const NodeId candidate_id : bucket.nodes) {
                    ++stats_.bucket_nodes_visited;
                    if (candidate_id == id)
                        continue;
                    add(candidate_id);
                    if (out.size() >= max_count) {
                        if (truncated)
                            *truncated = true;
                        return out;
                    }
                }
            }
        }
        return out;
    }

    bool link_existing(const NodePtr& a, const NodePtr& b) {
        const bool linked = connect(node_id_(*a), node_id_(*b));
        if (linked)
            ++stats_.explicit_edges;
        return linked;
    }

    bool connected(const NodePtr& a, const NodePtr& b) {
        auto list = neighbors(a);
        const Node* target = b.get();
        return std::any_of(list.begin(), list.end(), [&](const auto& node) { return node.get() == target; });
    }

    size_t size() const {
        return full_node_count_;
    }
    size_t explicit_edge_count() const {
        return stats_.explicit_edges;
    }

    size_t estimated_bytes() const {
        size_t bytes = sizeof(*this);
        constexpr size_t pointer_bytes = sizeof(void*);
        constexpr size_t node_id_bytes = sizeof(NodeId);
        for (const auto& [hash, entries] : full_buckets_) {
            bytes += sizeof(hash) + sizeof(entries) + entries.capacity() * sizeof(FullKeyEntry);
        }
        for (const auto& [hash, entries] : drop_buckets_) {
            bytes += sizeof(hash) + sizeof(entries) + entries.capacity() * sizeof(DropEntry);
            for (const auto& entry : entries) {
                bytes += entry.part_buckets.capacity() * sizeof(PartBucket);
                for (const auto& bucket : entry.part_buckets)
                    bytes += bucket.nodes.capacity() * node_id_bytes;
            }
        }
        for (const auto& [hash, nodes] : layout_buckets_)
            bytes += sizeof(hash) + sizeof(nodes) + nodes.capacity() * node_id_bytes;
        for (const auto& [id, neighbors] : explicit_neighbors_)
            bytes += sizeof(id) + sizeof(neighbors) + neighbors.capacity() * node_id_bytes;
        bytes += nodes_by_id_.capacity() * sizeof(NodePtr);
        return bytes;
    }

    template <class Fn> void for_each_node(Fn&& fn) const {
        for (const auto& node : nodes_by_id_)
            if (node)
                fn(node);
    }

private:
    struct PartBucket {
        PartId part;
        std::vector<NodeId> nodes;
    };
    struct DropEntry {
        NodeId representative = std::numeric_limits<NodeId>::max();
        size_t part_index = std::numeric_limits<size_t>::max();
        std::vector<PartBucket> part_buckets;
    };
    struct FullKeyEntry {
        NodeId node = std::numeric_limits<NodeId>::max();
    };

    FullKeyFn full_key_;
    PartCountFn part_count_;
    PartIdFn part_id_;
    DropKeyFn drop_key_;
    FullHashFn full_hash_;
    PartHashFn part_hash_;
    PartEqFn part_eq_;
    DropHashFn drop_hash_;
    DropEqFn drop_eq_;
    NodeLayoutKeyFn node_layout_key_;
    NodeIdFn node_id_;
    NodeFullEqFn node_full_eq_;
    std::unordered_map<size_t, std::vector<FullKeyEntry>> full_buckets_;
    std::unordered_map<size_t, std::vector<DropEntry>> drop_buckets_;
    std::unordered_map<size_t, std::vector<NodeId>> layout_buckets_;
    std::unordered_map<NodeId, std::vector<NodeId>> explicit_neighbors_;
    std::vector<NodePtr> nodes_by_id_;
    size_t full_node_count_ = 0;
    Stats stats_;

    NodePtr resolve(NodeId id) const {
        if (id >= nodes_by_id_.size())
            return {};
        return nodes_by_id_[id];
    }

    DropKey layout_key_of(const Node& node) const {
        if (node_layout_key_)
            return node_layout_key_(node);
        if constexpr (std::is_same_v<FullKey, DropKey>)
            return full_key_(node);
        throw std::logic_error("SingleStepLayoutIndex requires node_layout_key_fn");
    }

    bool drop_entry_matches(const DropEntry& entry, const DropKey& key) const {
        auto representative = resolve(entry.representative);
        if (!representative || entry.part_index >= part_count_(*representative))
            return false;
        const DropKey remaining = drop_key_(*representative, entry.part_index);
        return drop_eq_(remaining, key);
    }

    DropEntry* find_drop_entry(const DropKey& key) {
        auto found = drop_buckets_.find(drop_hash_(key));
        if (found == drop_buckets_.end())
            return nullptr;
        for (auto& entry : found->second)
            if (drop_entry_matches(entry, key)) {
                ++stats_.drop_hits;
                return &entry;
            }
        return nullptr;
    }

    DropEntry* find_or_create_drop_entry(const DropKey& key, NodeId representative, size_t part_index) {
        auto& bucket = drop_buckets_[drop_hash_(key)];
        for (auto& entry : bucket)
            if (drop_entry_matches(entry, key))
                return &entry;
        bucket.push_back(DropEntry{representative, part_index, {}});
        return &bucket.back();
    }

    PartBucket& part_bucket(DropEntry& entry, const PartId& part) {
        for (auto& bucket : entry.part_buckets)
            if (part_eq_(bucket.part, part))
                return bucket;
        entry.part_buckets.push_back(PartBucket{part, {}});
        return entry.part_buckets.back();
    }

    bool connect(NodeId a, NodeId b) {
        if (a == b || a == std::numeric_limits<NodeId>::max() || b == std::numeric_limits<NodeId>::max())
            return false;
        auto& neighbors = explicit_neighbors_[a];
        if (std::find(neighbors.begin(), neighbors.end(), b) != neighbors.end())
            return false;
        neighbors.push_back(b);
        explicit_neighbors_[b].push_back(a);
        return true;
    }
};
