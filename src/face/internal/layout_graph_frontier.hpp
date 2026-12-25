#pragma once

// layout_graph_frontier.hpp - included inside the face_tiling namespace context.
// Node-centric frontier scheduler.
namespace layout_graph_detail {
// Node-centric internal frontier.  The frontier owns only node handles; all
// unfinished operations are stored compactly on the node itself.  A worker
// claims one node, expands it locally, and requeues the node if work remains.
class NodeFrontier {
    struct Slot {
        mutex mu;
        condition_variable cv;
        map<size_t, deque<shared_ptr<Node>>> active_bins;
        map<size_t, deque<shared_ptr<Node>>> deferred_bins;
        size_t count = 0;
        size_t deferred_count = 0;
        size_t active = 0;
        size_t peak = 0;
        size_t deferred_peak = 0;
        size_t active_width = 64;
    };
    shared_ptr<Slot> slot;

    // Caller holds slot->mu.  Promote deferred nodes only when their depth is
    // deeper than the currently active frontier (or when active is empty).
    // This preserves the depth-first ordering instead of draining a shallow
    // deferred bucket just because an active slot became available.
    size_t promote_deferred_locked() {
        size_t promoted = 0;
        while (!slot->deferred_bins.empty()) {
            auto deferred_it = prev(slot->deferred_bins.end());
            const size_t deferred_depth = deferred_it->first;
            const size_t active_depth = slot->active_bins.empty() ? 0 : slot->active_bins.rbegin()->first;
            if (!slot->active_bins.empty() && deferred_depth <= active_depth)
                break;
            auto& deferred_queue = deferred_it->second;
            auto& active_queue = slot->active_bins[deferred_depth];
            while (!deferred_queue.empty() && active_queue.size() < slot->active_width) {
                active_queue.push_back(move(deferred_queue.back()));
                deferred_queue.pop_back();
                ++slot->count;
                --slot->deferred_count;
                ++promoted;
            }
            if (deferred_queue.empty())
                slot->deferred_bins.erase(deferred_it);
            if (active_queue.empty())
                break;
            // After promoting the deepest deferred depth, the next deferred
            // depth is shallower, so stop unless active is still empty.
            if (!slot->active_bins.empty())
                break;
        }
        if (promoted) {
            slot->peak = max(slot->peak, slot->count);
            slot->cv.notify_all();
        }
        return promoted;
    }

public:
    explicit NodeFrontier(size_t active_width = 64) : slot(make_shared<Slot>()) {
        slot->active_width = max<size_t>(1, active_width);
    }
    size_t active_width() const {
        return slot->active_width;
    }
    unique_lock<mutex> lock() {
        return unique_lock<mutex>(slot->mu);
    }
    bool empty() const {
        return slot->count == 0 && slot->deferred_count == 0;
    }
    size_t size() const {
        return slot->count;
    }
    size_t pending_count() const {
        return slot->count;
    }
    size_t deferred_size() const {
        return slot->deferred_count;
    }
    size_t total_pending() const {
        return slot->count + slot->deferred_count;
    }
    size_t active_count() const {
        return slot->active;
    }
    size_t active() const {
        return slot->active;
    }
    size_t peak() const {
        return slot->peak;
    }
    size_t deferred_peak() const {
        return slot->deferred_peak;
    }
    bool is_quiet() const {
        return slot->count == 0 && slot->deferred_count == 0 && slot->active == 0;
    }
    bool any_node_deeper_than(size_t depth) {
        lock_guard lock(slot->mu);
        const bool active_deeper = !slot->active_bins.empty() && slot->active_bins.rbegin()->first > depth;
        const bool deferred_deeper =
            !slot->deferred_bins.empty() && slot->deferred_bins.rbegin()->first > depth;
        return active_deeper || deferred_deeper;
    }
    void push(const shared_ptr<Node>& node) {
        if (!node)
            return;
        if (node->frontier_claimed.load(memory_order_relaxed))
            return;
        if (node->frontier_queued.exchange(true, memory_order_relaxed))
            return;
        lock_guard lock(slot->mu);
        const size_t depth = node->part_count();
        auto& active = slot->active_bins[depth];
        if (active.size() < slot->active_width) {
            active.push_back(node);
            ++slot->count;
            slot->peak = max(slot->peak, slot->count);
        } else {
            slot->deferred_bins[depth].push_back(node);
            ++slot->deferred_count;
            slot->deferred_peak = max(slot->deferred_peak, slot->deferred_count);
        }
        slot->cv.notify_all();
    }
    // Caller holds the frontier lock.
    optional<shared_ptr<Node>> take_node_locked() {
        promote_deferred_locked();
        if (slot->active_bins.empty())
            return nullopt;
        auto selected = prev(slot->active_bins.end());
        shared_ptr<Node> node = move(selected->second.back());
        selected->second.pop_back();
        if (selected->second.empty())
            slot->active_bins.erase(selected);
        --slot->count;
        node->frontier_queued.store(false, memory_order_relaxed);
        node->frontier_claimed.store(true, memory_order_relaxed);
        ++slot->active;
        return node;
    }
    void finish_task() {
        lock_guard lock(slot->mu);
        if (slot->active)
            --slot->active;
        slot->cv.notify_all();
    }
    void notify_all() {
        slot->cv.notify_all();
    }
    template <class ClockArg, class Duration, class Predicate>
    bool wait_until(unique_lock<mutex>& lock, const chrono::time_point<ClockArg, Duration>& deadline,
                    Predicate predicate) {
        return slot->cv.wait_until(lock, deadline, predicate);
    }
    template <class ClockArg, class Duration>
    bool wait_for_active_zero_until(const chrono::time_point<ClockArg, Duration>& deadline) {
        unique_lock lock(slot->mu);
        return slot->cv.wait_until(lock, deadline, [&] { return slot->active == 0; });
    }
    size_t extract_all(vector<shared_ptr<Node>>& out) {
        lock_guard lock(slot->mu);
        size_t extracted = 0;
        auto extract_bins = [&](auto& bins) {
            for (auto& [depth, queue] : bins) {
                (void)depth;
                for (auto& node : queue) {
                    node->frontier_queued.store(false, memory_order_relaxed);
                    out.push_back(move(node));
                    ++extracted;
                }
                queue.clear();
            }
            bins.clear();
        };
        extract_bins(slot->active_bins);
        extract_bins(slot->deferred_bins);
        slot->count = 0;
        slot->deferred_count = 0;
        slot->cv.notify_all();
        return extracted;
    }
};
} // namespace layout_graph_detail
