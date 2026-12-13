#!/usr/bin/env python3
"""Inject deterministic candidate-order randomization into the archived
complete-first graph solver.

Only ordering inside already-generated valid candidate sets is affected.  The
candidate set, exact collision/bounds checks, support/gravity handling and final
verification are unchanged.
"""
from __future__ import annotations

import sys
from pathlib import Path

ANCHOR = "    const Json& policy=model.input.cfg.extra;\n"
SEED_DECL = """    const Json& policy=model.input.cfg.extra;
    const uint64_t candidate_order_seed=static_cast<uint64_t>(max(0.0,
        floor(policy.at("candidate_order_seed").n(0))));
"""
OLD_SORT = """        task.pending_candidates=move(candidates);
        stable_sort(task.pending_candidates.begin(),task.pending_candidates.end(),
            [](const Tile& a,const Tile& b) {
                if (abs(a.z-b.z)>graph_epsilon) return a.z<b.z;
                return a.footprint_area>b.footprint_area;
            });
        task.pending_next=0;
"""
NEW_SORT = """        task.pending_candidates=move(candidates);
        if(candidate_order_seed) {
            const uint64_t task_salt=candidate_order_seed ^
                (static_cast<uint64_t>(task.node ? task.node->id : 0) *
                    0x9e3779b97f4a7c15ULL) ^
                (static_cast<uint64_t>(task.target_type) *
                    0xbf58476d1ce4e5b9ULL) ^
                (static_cast<uint64_t>(max(0,task.attempts)) *
                    0x94d049bb133111ebULL);
            auto seeded_pose_key=[&](const Tile& tile)->uint64_t {
                uint64_t x=tile_pose_version(tile)^task_salt;
                x+=0x9e3779b97f4a7c15ULL;
                x=(x^(x>>30))*0xbf58476d1ce4e5b9ULL;
                x=(x^(x>>27))*0x94d049bb133111ebULL;
                return x^(x>>31);
            };
            // Keep the proven low-z-first structure and only diversify the
            // order within one Z layer.  A full shuffle destroys the depth
            // bias that makes empty-box completion reliable.
            stable_sort(task.pending_candidates.begin(),
                        task.pending_candidates.end(),
                [&](const Tile& a,const Tile& b) {
                    if (abs(a.z-b.z)>graph_epsilon) return a.z<b.z;
                    if (abs(a.footprint_area-b.footprint_area)>1e-9)
                        return a.footprint_area>b.footprint_area;
                    return seeded_pose_key(a)<seeded_pose_key(b);
                });
        } else {
            stable_sort(task.pending_candidates.begin(),
                        task.pending_candidates.end(),
                [](const Tile& a,const Tile& b) {
                    if (abs(a.z-b.z)>graph_epsilon) return a.z<b.z;
                    return a.footprint_area>b.footprint_area;
                });
        }
        task.pending_next=0;
"""


def main() -> int:
    if len(sys.argv) != 2:
        raise SystemExit(
            "usage: enable_complete_first_random_seed.py "
            "<complete-first/src/face_layout_graph_v2.hpp>")
    path = Path(sys.argv[1])
    text = path.read_text(encoding="utf-8")
    if "candidate_order_seed" in text:
        print("complete-first candidate randomization already enabled")
        return 0
    if ANCHOR not in text:
        raise SystemExit("anchor not found: policy declaration")
    text = text.replace(ANCHOR, SEED_DECL, 1)
    count = text.count(OLD_SORT)
    if count < 2:
        raise SystemExit(f"expected at least 2 candidate sort blocks, found {count}")
    text = text.replace(OLD_SORT, NEW_SORT)
    path.write_text(text, encoding="utf-8")
    print(f"enabled candidate-order randomization in {path} ({count} sort blocks)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
