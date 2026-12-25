#include <algorithm>
#include <cassert>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include "../src/face/single_step_layout_index.hpp"

struct TestPart {
    int type;
    int pose;
};
struct TestNode {
    int id = 0;
    std::vector<TestPart> parts;
    std::string contact_transcription; // must not affect the spatial signature
};

static std::string full_key(const TestNode& node) {
    std::vector<std::string> rows;
    for (const auto& part : node.parts)
        rows.push_back(std::string(1, static_cast<char>('A' + part.type)) + "@" + std::to_string(part.pose));
    std::sort(rows.begin(), rows.end());
    std::ostringstream out;
    for (size_t i = 0; i < rows.size(); ++i) {
        if (i)
            out << ",";
        out << rows[i];
    }
    return out.str();
}
static std::string drop_key(const TestNode& node, size_t index) {
    TestNode copy = node;
    copy.parts.erase(copy.parts.begin() + static_cast<ptrdiff_t>(index));
    return full_key(copy);
}
static size_t part_count(const TestNode& node) {
    return node.parts.size();
}
static int part_id(const TestNode& node, size_t index) {
    return node.parts[index].type;
}

using Index = SingleStepLayoutIndex<TestNode, std::string, int>;
static Index make_index() {
    return Index(
        full_key, part_count, part_id, drop_key,
        [](const std::string& s) { return std::hash<std::string>{}(s); },
        [](int type) { return std::hash<int>{}(type); }, [](int a, int b) { return a == b; },
        [](const std::string& s) { return std::hash<std::string>{}(s); },
        [](const std::string& a, const std::string& b) { return a == b; },
        [](const TestNode& node) { return full_key(node); },
        [](const TestNode& node) { return static_cast<uint32_t>(node.id); },
        [](const TestNode& node, const std::string& key) { return full_key(node) == key; });
}

static std::vector<std::shared_ptr<TestNode>> example_nodes() {
    auto make = [](int id, std::vector<TestPart> parts) {
        return std::make_shared<TestNode>(TestNode{id, std::move(parts), ""});
    };
    return {
        make(0, {}),
        make(1, {{0, 1}}),
        make(2, {{0, 1}, {1, 1}}),
        make(3, {{1, 1}}),
        make(4, {{0, 2}, {1, 1}}),
        make(5, {{1, 2}}),
        make(6, {{0, 1}, {1, 2}}),
    };
}

static void verify_example(Index& index, const std::vector<std::shared_ptr<TestNode>>& n,
                           size_t register_order_case) {
    auto require = [](bool value, const char* what) {
        if (!value) {
            std::cerr << "failed case " << what << "\n";
            std::exit(1);
        }
    };
    // The requested exact edge set.
    require(index.connected(n[3], n[0]), "3-0");
    require(index.connected(n[0], n[3]), "0-3 symmetric");
    require(index.connected(n[4], n[2]), "4-2");
    require(index.connected(n[2], n[4]), "2-4 symmetric");
    require(index.connected(n[4], n[3]), "4-3");
    require(index.connected(n[6], n[1]), "6-1");
    require(index.connected(n[6], n[2]), "6-2");
    require(index.connected(n[6], n[5]), "6-5");
    // A layout differing in two parts must not be connected by a one-part edge.
    require(!index.connected(n[4], n[6]), "4-6 must not connect");
    require(!index.connected(n[2], n[5]), "2-5 must not connect");
    // Three single-part steps for a true two-part swap:
    // A@a1+B@b1 -> B@b1 -> B@b2 -> A@a2+B@b2.
    auto swap = std::make_shared<TestNode>(TestNode{7, {{0, 2}, {1, 2}}, ""});
    auto inserted = index.insert(swap);
    require(inserted.inserted, "swap insert");
    require(index.connected(n[2], n[3]), "swap step 1");
    require(index.connected(n[3], n[5]), "swap step 2");
    require(index.connected(n[5], swap), "swap step 3");
    require(!index.connected(n[2], swap), "swap not one direct edge");
    // Removing a lower part preserves the unchanged upper part's pose.
    auto lower = std::make_shared<TestNode>(TestNode{8, {{0, 1}, {1, 5}}, ""});
    auto upper = std::make_shared<TestNode>(TestNode{9, {{1, 5}}, ""});
    auto upper_sibling = std::make_shared<TestNode>(TestNode{11, {{0, 2}, {1, 5}}, ""});
    index.insert(lower);
    index.insert(upper);
    index.insert(upper_sibling);
    auto without_lower = index.lookup_drop(full_key(*upper), 0);
    require(!without_lower.empty(), "drop lookup by remaining layout");
    bool has_more = false;
    auto page = index.lookup_drop_page(full_key(*upper), 0, 0, 1, has_more);
    require(page.size() == 1, "paginated drop lookup first page");
    require(has_more, "first page must report more");
    auto page2 = index.lookup_drop_page(full_key(*upper), 0, 1, 1, has_more);
    require(page2.size() == 1, "paginated drop lookup second page");
    require(!has_more, "second page exhausted");
    require(page.front().get() != page2.front().get(), "pages must advance");
    require(without_lower.front()->parts.size() == 2, "drop bucket node");
    require(without_lower.front()->parts[1].pose == 5, "upper pose unchanged");
    // Contact transcription is metadata, not part of the spatial signature.
    auto retranscribed =
        std::make_shared<TestNode>(TestNode{10, {{0, 1}, {1, 2}}, "different-contact-relations"});
    auto duplicate = index.insert(retranscribed);
    require(!duplicate.inserted && duplicate.found_existing, "transcription dedup");
    require(full_key(*retranscribed) == full_key(*n[6]), "signature ignores transcription");
    require(index.stats().full_scan_calls == 0, "index must not scan full graph");
    // Drop-one matches may be materialized as explicit graph edges without
    // creating or re-registering either endpoint.  The operation is idempotent.
    const size_t explicit_before = index.explicit_edge_count();
    require(index.link_existing(n[2], n[4]), "explicit drop-one sibling link");
    require(!index.link_existing(n[2], n[4]), "drop-one sibling link is idempotent");
    require(index.explicit_edge_count() == explicit_before + 1,
            "link_existing must add exactly one undirected edge");
    (void)register_order_case;
}

struct SemanticNode {
    int id = 0;
    std::vector<std::string> parts;
    std::string contact_transcription;
};
static std::string semantic_layout_key(const std::vector<std::string>& parts) {
    auto sorted = parts;
    std::sort(sorted.begin(), sorted.end());
    std::string out;
    for (const auto& part : sorted) {
        if (!out.empty())
            out += ",";
        out += part;
    }
    return out;
}
static std::string semantic_layout_key(const SemanticNode& node) {
    return semantic_layout_key(node.parts);
}
using SemanticFullKey = std::pair<std::string, std::string>;
static SemanticFullKey semantic_full_key(const SemanticNode& node) {
    return {semantic_layout_key(node), node.contact_transcription};
}
static std::string semantic_drop_key(const SemanticNode& node, size_t index) {
    auto remaining = node.parts;
    remaining.erase(remaining.begin() + static_cast<ptrdiff_t>(index));
    return semantic_layout_key(remaining);
}
static std::string semantic_part_id(const SemanticNode& node, size_t index) {
    return node.parts[index];
}
static size_t semantic_part_count(const SemanticNode& node) {
    return node.parts.size();
}
using SemanticIndex = SingleStepLayoutIndex<SemanticNode, SemanticFullKey, std::string, std::string>;
static SemanticIndex make_semantic_index() {
    return SemanticIndex(
        semantic_full_key, semantic_part_count, semantic_part_id, semantic_drop_key,
        [](const SemanticFullKey& key) {
            const size_t a = std::hash<std::string>{}(key.first);
            const size_t b = std::hash<std::string>{}(key.second);
            return a ^ (b + 0x9e3779b97f4a7c15ULL + (a << 6) + (a >> 2));
        },
        [](const std::string& part) { return std::hash<std::string>{}(part); },
        [](const std::string& a, const std::string& b) { return a == b; },
        [](const std::string& key) { return std::hash<std::string>{}(key); },
        [](const std::string& a, const std::string& b) { return a == b; },
        [](const SemanticNode& node) { return semantic_layout_key(node); },
        [](const SemanticNode& node) { return static_cast<uint32_t>(node.id); },
        [](const SemanticNode& node, const SemanticFullKey& key) { return semantic_full_key(node) == key; });
}

static void verify_semantic_full_key_separation() {
    auto require = [](bool value, const char* what) {
        if (!value) {
            std::cerr << "failed semantic-index case " << what << "\n";
            std::exit(1);
        }
    };
    auto index = make_semantic_index();
    auto c1 = std::make_shared<SemanticNode>(SemanticNode{1, {"A"}, "contact-c1"});
    auto c2 = std::make_shared<SemanticNode>(SemanticNode{2, {"A"}, "contact-c2"});
    auto c1_duplicate = std::make_shared<SemanticNode>(SemanticNode{3, {"A"}, "contact-c1"});
    auto larger = std::make_shared<SemanticNode>(SemanticNode{4, {"A", "B"}, "contact-larger"});

    require(index.insert(c1).inserted, "first semantic variant inserts");
    require(index.insert(c2).inserted, "same layout with different contact signature must insert");
    auto duplicate = index.insert(c1_duplicate);
    require(!duplicate.inserted && duplicate.node.get() == c1.get(),
            "identical semantic key must dedup to the same node");

    auto found_c1 = index.lookup_full({"A", "contact-c1"});
    auto found_c2 = index.lookup_full({"A", "contact-c2"});
    require(found_c1.size() == 1 && found_c1.front().get() == c1.get(), "full lookup c1");
    require(found_c2.size() == 1 && found_c2.front().get() == c2.get(), "full lookup c2");
    auto layout_nodes = index.lookup_layout("A");
    require(layout_nodes.size() == 2, "layout lookup returns both semantic variants");

    require(index.insert(larger).inserted, "larger semantic node inserts");
    require(index.connected(larger, c1), "add/remove neighbor uses layout-only drop key (c1)");
    require(index.connected(larger, c2), "add/remove neighbor uses layout-only drop key (c2)");
    require(index.stats().layout_lookups > 0, "layout-only adjacency lookup used");
    require(index.stats().full_scan_calls == 0, "semantic index must not scan graph");
}

int main() {
    // Expected registration order.
    {
        auto index = make_index();
        auto nodes = example_nodes();
        for (const auto& node : nodes)
            index.insert(node);
        verify_example(index, nodes, 0);
    }
    // Shuffled registration order: each insertion must connect only through
    // full/drop bucket lookups, including nodes registered earlier/later.
    for (unsigned seed = 1; seed <= 20; ++seed) {
        auto index = make_index();
        auto nodes = example_nodes();
        std::vector<size_t> order(nodes.size());
        std::iota(order.begin(), order.end(), 0);
        std::mt19937 rng(seed);
        std::shuffle(order.begin(), order.end(), rng);
        for (size_t i : order)
            index.insert(nodes[i]);
        verify_example(index, nodes, seed);
    }
    verify_semantic_full_key_separation();
    std::cout
        << "layout-graph-index tests passed: 21 registration orders, lazy full/drop lookup, contact-metadata invariance, semantic full-key/layout-drop separation\n";
    return 0;
}
