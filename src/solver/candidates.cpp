// Candidate generation for the standard finite-candidate beam search.
#include "candidates.hpp"

#include "core/format.hpp"
#include "core/geometry_ops.hpp"
#include "core/json.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std;

static vector<ZCandidate> make_z_candidates(const Problem& pb, const State& state, double newHeight,
                                            const SearchConfig& cfg, const SearchBudget& budget,
                                            GenCounters& cnt) {
    vector<ZCandidate> vals;
    unordered_set<int64_t> seen;
    auto add = [&](double mm, bool exact) {
        if (!std::isfinite(mm))
            return;
        int64_t u = mm2um(mm);
        if (u < 0)
            return;
        if (um2mm(u) + newHeight > pb.zmax + 1e-9) {
            ++cnt.heightRejects;
            return;
        }
        if (seen.insert(u).second)
            vals.push_back({um2mm(u), exact});
    };
    if (budget.expired()) {
        cnt.canceled = true;
        return {};
    }
    // Exact contact/boundary Z candidates first.
    add(0, true);
    add(pb.zmax - newHeight, false);
    for (size_t qi = 0; qi < state.placements.size(); ++qi) {
        if ((qi & 31) == 0 && budget.expired()) {
            cnt.canceled = true;
            return vals;
        }
        const auto& q = state.placements[qi];
        const auto& qo = oriented_of(pb, q);
        double qz = um2mm(q.z_um), qtop = qz + qo.height;
        add(qtop, true);             // new bottom on prior top
        add(qz - newHeight, true);   // new top under prior bottom
        add(qz, true);               // same bottom level, side contact possible
        add(qtop - newHeight, true); // same top level
    }
    double maxz = pb.zmax - newHeight;
    int64_t step = max<int64_t>(1, mm2um(cfg.sample_step_mm));
    size_t made = 0;
    for (int64_t u = 0; u <= mm2um(maxz) + step / 2; u += step) {
        if ((made & 63) == 0 && budget.expired()) {
            cnt.canceled = true;
            return vals;
        }
        add(um2mm(u), false);
        if (++made >= 4096) {
            cnt.truncated = true;
            break;
        }
    }
    int64_t endu = mm2um(maxz);
    if (endu >= 0)
        add(um2mm(endu), false);
    return vals;
}
XYSet make_xy_candidates(const Problem& pb, const State& state, const OrientedShape& o,
                         const SearchConfig& cfg, const SearchBudget& budget, size_t outputLimit,
                         GenCounters& cnt) {
    XYSet set;
    const double W = o.bboxW, D = o.bboxD, L = pb.boxL, B = pb.boxW;
    if (budget.expired()) {
        cnt.canceled = true;
        return set;
    }
    size_t categoryCap = max<size_t>(64, min<size_t>(1024, outputLimit));
    vector<XYPoint> cats[4];
    unordered_set<uint64_t> seenAll;
    auto add_cat = [&](int cat, double x, double y) -> bool {
        if (!std::isfinite(x) || !std::isfinite(y))
            return false;
        if (x >= -1e-6 && x < 0)
            x = 0;
        if (y >= -1e-6 && y < 0)
            y = 0;
        if (x < -1e-6 || y < -1e-6 || x > L - W + 1e-6 || y > B - D + 1e-6)
            return false;
        uint64_t xu = (uint32_t)mm2um(x), yu = (uint32_t)mm2um(y);
        uint64_t k = (xu << 32) | yu;
        if (!seenAll.insert(k).second)
            return false;
        cats[cat].push_back({x, y, (uint8_t)cat});
        return true;
    };
    // Explicit corners and centre are always first-class source candidates.
    add_cat(0, 0, 0);
    add_cat(0, max(0.0, L - W), 0);
    add_cat(0, 0, max(0.0, B - D));
    add_cat(0, max(0.0, L - W), max(0.0, B - D));
    add_cat(0, max(0.0, (L - W) * 0.5), max(0.0, (B - D) * 0.5));
    vector<Vec2> exact;
    vector<double> xc, yc, samplex, sampley;
    unordered_set<int64_t> xseen, yseen, exactSeen;
    auto add_exact = [&](Vec2 q) {
        if (!std::isfinite(q.x) || !std::isfinite(q.y))
            return;
        int64_t x = mm2um(q.x), y = mm2um(q.y);
        uint64_t k = ((uint64_t)(uint32_t)x << 32) | (uint32_t)y;
        if (exactSeen.insert(k).second)
            exact.push_back(q);
    };
    auto add_x = [&](double x) {
        if (!std::isfinite(x))
            return;
        if (x >= -1e-6 && x < 0)
            x = 0;
        if (x < -1e-6 || x > L - W + 1e-6)
            return;
        int64_t u = mm2um(x);
        if (xseen.insert(u).second)
            xc.push_back(x);
    };
    auto add_y = [&](double y) {
        if (!std::isfinite(y))
            return;
        if (y >= -1e-6 && y < 0)
            y = 0;
        if (y < -1e-6 || y > B - D + 1e-6)
            return;
        int64_t u = mm2um(y);
        if (yseen.insert(u).second)
            yc.push_back(y);
    };
    add_x(0);
    add_x(L - W);
    add_y(0);
    add_y(B - D);
    for (auto& q : state.placements) {
        const auto& qo = oriented_of(pb, q);
        double qx = um2mm(q.x_um), qy = um2mm(q.y_um);
        add_x(qx - W);
        add_x(qx + qo.bboxW);
        add_y(qy - D);
        add_y(qy + qo.bboxD);
    }
    struct Align {
        Vec2 n;
        double d;
    };
    vector<Align> aligns;
    size_t alignCap = min<size_t>(384, max<size_t>(64, outputLimit / 8));
    auto add_align = [&](Vec2 n, double d) {
        Vec2 t = n * d;
        add_exact(t);
        add_x(t.x);
        add_y(t.y);
        if (aligns.size() >= alignCap) {
            set.truncated[1] = 1;
            return;
        }
        aligns.push_back({n, d});
    };
    auto consider_target = [&](const SideFace& sf, Vec2 targetPoint, Vec2 targetNormal) {
        if (dot2(sf.normal, targetNormal) > -0.9995)
            return;
        double d = dot2(sf.normal, targetPoint) - sf.offset;
        add_align(sf.normal, d);
    };
    size_t edgeWork = 0;
    for (auto& sf : o.sides) {
        if ((edgeWork & 31) == 0 && budget.expired()) {
            cnt.canceled = true;
            return set;
        }
        ++edgeWork;
        for (auto& w : box_walls(pb))
            consider_target(sf, w.point, w.inward);
        for (auto& q : state.placements) {
            const auto& qo = oriented_of(pb, q);
            Vec2 qp{um2mm(q.x_um), um2mm(q.y_um)};
            for (auto& qf : qo.sides)
                consider_target(sf, qf.a + qp, qf.normal);
        }
    }
    size_t pairs = 0, pairCap = min<size_t>(2048, max<size_t>(64, outputLimit));
    for (size_t i = 0; i < aligns.size(); ++i)
        for (size_t j = i + 1; j < aligns.size(); ++j) {
            if ((pairs & 127) == 0 && budget.expired()) {
                cnt.canceled = true;
                return set;
            }
            Vec2 n1 = aligns[i].n, n2 = aligns[j].n;
            double det = cross2(n1, n2);
            if (fabs(det) < 1e-8)
                continue;
            double d1 = aligns[i].d, d2 = aligns[j].d;
            Vec2 t{(d1 * n2.y - d2 * n1.y) / det, (n1.x * d2 - n2.x * d1) / det};
            add_exact(t);
            if (++pairs >= pairCap) {
                set.truncated[1] = 1;
                break;
            }
        }
    size_t sampleCap = 512;
    auto sample_range = [&](double maxv, vector<double>& out) {
        if (maxv < -1e-7)
            return;
        size_t n = 0;
        for (double v = 0; v <= maxv + 1e-9; v += cfg.sample_step_mm) {
            if ((n & 31) == 0 && budget.expired()) {
                cnt.canceled = true;
                return;
            }
            out.push_back(v);
            if (++n >= sampleCap) {
                set.truncated[3] = 1;
                break;
            }
        }
        if (out.empty() || fabs(out.back() - maxv) > 1e-7)
            out.push_back(maxv);
    };
    sample_range(L - W, samplex);
    sample_range(B - D, sampley);
    // Exact alignments category.
    size_t exactTake = min(exact.size(), categoryCap);
    for (size_t i = 0; i < exactTake; ++i)
        add_cat(1, exact[i].x, exact[i].y);
    if (exact.size() > categoryCap)
        set.truncated[1] = 1;
    // Aligned/sample product categories, generated with their own caps.
    auto appendProduct = [&](int cat, const vector<double>& xs, const vector<double>& ys) {
        if (xs.empty() || ys.empty())
            return;
        size_t total = xs.size() * ys.size();
        size_t step = 2654435761ULL % total;
        if (step == 0)
            step = 1;
        while (std::gcd(step, total) != 1)
            ++step;
        size_t made = 0;
        for (size_t k = 0; k < total && made < categoryCap; ++k) {
            if ((k & 127) == 0 && budget.expired()) {
                cnt.canceled = true;
                return;
            }
            size_t idx = (k * step) % total;
            size_t ix = idx / ys.size(), iy = idx % ys.size();
            if (add_cat(cat, xs[ix], ys[iy]))
                ++made;
        }
        if (total > categoryCap)
            set.truncated[cat] = 1;
    };
    appendProduct(2, xc, yc);
    appendProduct(3, samplex, sampley);
    // Interleave sources round-robin so no source can monopolize the XY cap.
    size_t idx[4] = {0, 0, 0, 0};
    bool progress = true;
    while (set.points.size() < outputLimit && progress) {
        progress = false;
        for (int c = 0; c < 4 && set.points.size() < outputLimit; ++c) {
            if (idx[c] < cats[c].size()) {
                set.points.push_back(cats[c][idx[c]++]);
                progress = true;
            }
        }
    }
    for (int c = 0; c < 4; ++c)
        set.generated[c] = cats[c].size();
    if (set.points.size() < set.generated[0] + set.generated[1] + set.generated[2] + set.generated[3])
        set.overallTruncated = true;
    if (set.overallTruncated || set.truncated[0] || set.truncated[1] || set.truncated[2] || set.truncated[3])
        cnt.truncated = true;
    return set;
}
shared_ptr<CandidateGenerationContext> make_context(const Problem& pb, const State& state, int type) {
    auto ctx = make_shared<CandidateGenerationContext>();
    ctx->type = type;
    const auto& pt = pb.parts[(size_t)type];
    for (size_t vi = 0; vi < pt.versions.size(); ++vi) {
        if (!pt.versions[vi].capacity_valid)
            continue;
        for (size_t oi = 0; oi < pt.versions[vi].orientations.size(); ++oi) {
            const auto& o = pt.versions[vi].orientations[oi];
            if (o.bboxW > pb.boxL + 1e-6 || o.bboxD > pb.boxW + 1e-6 || o.height > pb.zmax + 1e-6)
                continue;
            CandidateGroup g;
            g.vi = (int)vi;
            g.oi = (int)oi;
            ctx->groups.push_back(move(g));
        }
    }
    ctx->collisionGrid.build(pb, state);
    return ctx;
}
static bool prepare_group(CandidateGenerationContext& ctx, size_t gi, const Problem& pb, const State& state,
                          const PartType& pt, const SearchConfig& cfg, const SearchBudget& budget) {
    auto& g = ctx.groups[gi];
    if (g.initialized)
        return true;
    const auto& o = pt.versions[(size_t)g.vi].orientations[(size_t)g.oi];
    auto zs = make_z_candidates(pb, state, o.height, cfg, budget, ctx.cnt);
    ctx.zExactGenerated += count_if(zs.begin(), zs.end(), [](const ZCandidate& z) { return z.exactContact; });
    ctx.zSampleGenerated +=
        count_if(zs.begin(), zs.end(), [](const ZCandidate& z) { return !z.exactContact; });
    if (ctx.cnt.canceled)
        return false;
    XYSet xys =
        make_xy_candidates(pb, state, o, cfg, budget,
                           max<size_t>(512, min<size_t>(4096, cfg.max_candidates_per_state * 32)), ctx.cnt);
    if (ctx.cnt.canceled)
        return false;
    for (int c = 0; c < 4; ++c) {
        ctx.xyGenerated[c] += xys.generated[c];
        if (xys.truncated[c])
            ctx.xyTruncated[c]++;
    }
    for (auto& z : zs) {
        if (z.exactContact)
            g.zExact.push_back(z);
        else
            g.zSample.push_back(z);
    }
    g.xys = move(xys.points);
    g.initialized = true;
    if ((g.zExact.empty() && g.zSample.empty()) || g.xys.empty()) {
        g.exhausted = true;
        g.planEmpty = true;
        g.noAccept = true;
    }
    return true;
}

static GroupAttemptResult try_group_attempt(CandidateGenerationContext& ctx, CandidateGroup& g,
                                            const Problem& pb, const State& state, const OrientedShape& o,
                                            const SearchConfig& cfg, const SearchBudget& budget) {
    while (true) {
        if (budget.expired()) {
            ctx.canceled = true;
            return GroupAttemptResult::Canceled;
        }
        ZCandidate zc;
        XYPoint xy;
        bool exactAvailable =
            !g.zExact.empty() && g.exactXYIndex < g.xys.size() && g.exactZIndex < g.zExact.size();
        bool sampleAvailable =
            !g.zSample.empty() && g.sampleXYIndex < g.xys.size() && g.sampleZIndex < g.zSample.size();
        if (!exactAvailable && !sampleAvailable) {
            g.exhausted = true;
            return GroupAttemptResult::Exhausted;
        }
        bool takeExact;
        if (exactAvailable && sampleAvailable) {
            takeExact = g.preferExact;
            g.preferExact = !g.preferExact;
        } else
            takeExact = exactAvailable;
        if (takeExact) {
            zc = g.zExact[g.exactZIndex];
            xy = g.xys[g.exactXYIndex];
            if (++g.exactZIndex >= g.zExact.size()) {
                g.exactZIndex = 0;
                ++g.exactXYIndex;
            }
        } else {
            zc = g.zSample[g.sampleZIndex];
            xy = g.xys[g.sampleXYIndex];
            if (++g.sampleZIndex >= g.zSample.size()) {
                g.sampleZIndex = 0;
                ++g.sampleXYIndex;
            }
        }
        Placement p;
        p.type = ctx.type;
        p.version = g.vi;
        p.orient = g.oi;
        p.x_um = mm2um(xy.x);
        p.y_um = mm2um(xy.y);
        p.z_um = mm2um(zc.z);
        string tk = to_string(g.vi) + "|" + to_string(g.oi) + "|" + to_string(p.x_um) + "|" +
                    to_string(p.y_um) + "|" + to_string(p.z_um);
        if (!ctx.tried.insert(tk).second) {
            ++ctx.cnt.duplicatesSkipped;
            continue;
        }
        ++g.attempts;
        ++ctx.cnt.attempts;
        ++ctx.xyAttempts[xy.source];
        if (zc.exactContact)
            ++ctx.zExactAttempts;
        else
            ++ctx.zSampleAttempts;
        if (!placement_in_bounds(pb, p, 1e-6)) {
            ++ctx.cnt.boundsRejects;
            ++g.boundsRejects;
            return GroupAttemptResult::Rejected;
        }
        if (um2mm(p.z_um) + o.height > pb.zmax + 1e-9) {
            ++ctx.cnt.heightRejects;
            ++g.heightRejects;
            return GroupAttemptResult::Rejected;
        }
        bool coll = false, collCanceled = false;
        auto collStart = chrono::steady_clock::now();
        vector<int> nearby;
        ctx.collisionGrid.query(um2mm(p.x_um), um2mm(p.y_um), um2mm(p.x_um) + o.bboxW,
                                um2mm(p.y_um) + o.bboxD, nearby);
        if (!nearby.empty()) {
            Poly candidateWorld = world_footprint(o, p);
            double cz0 = um2mm(p.z_um);
            for (size_t ki = 0; ki < nearby.size(); ++ki) {
                int qi = nearby[ki];
                if ((ki & 15) == 0 && budget.expired()) {
                    collCanceled = true;
                    break;
                }
                if (candidate_collides_cached(o, cz0, candidateWorld, ctx.collisionGrid, qi,
                                              cfg.collision_eps_mm)) {
                    coll = true;
                    break;
                }
            }
        }
        ctx.collisionNs +=
            (uint64_t)chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now() - collStart)
                .count();
        if (collCanceled) {
            ctx.canceled = true;
            return GroupAttemptResult::Canceled;
        }
        if (coll) {
            ++ctx.cnt.collisionRejects;
            ++g.collisionRejects;
            return GroupAttemptResult::Rejected;
        }
        auto contactStart = chrono::steady_clock::now();
        ContactFastResult cfr;
        bool contactOk = evaluate_contacts_fast(pb, p, state.placements, cfg, &ctx.collisionGrid, &cfr);
        ctx.contactNs +=
            (uint64_t)chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now() - contactStart)
                .count();
        ++ctx.fastContactCalls;
        if (cfr.satisfied)
            ++ctx.fastContactEarlySuccess;
        if (cfr.usedFallback)
            ++ctx.fastContactFallbacks;
        if (!contactOk) {
            ++ctx.cnt.contactRejects;
            ++g.contactRejects;
            return GroupAttemptResult::Rejected;
        }
        ctx.candidates.push_back(p);
        ++g.accepted;
        ++ctx.cnt.accepted;
        return GroupAttemptResult::Accepted;
    }
}
void advance_context(CandidateGenerationContext& ctx, const Problem& pb, const State& state,
                     const PartType& pt, size_t targetAccepted, size_t attemptBudget, const SearchConfig& cfg,
                     const SearchBudget& budget) {
    size_t attemptsThisCall = 0;
    bool firstRound = true;
    // Each call owns a fresh attempt budget.  Historical truncation flags must
    // not terminate a continuation that was given a larger budget.
    ctx.lastCallBudgetExhausted = false;
    while (true) {
        bool progress = false;
        bool active = false;
        for (size_t gi = 0; gi < ctx.groups.size(); ++gi) {
            if (budget.expired()) {
                ctx.canceled = true;
                break;
            }
            if (!firstRound && ctx.candidates.size() >= targetAccepted)
                break;
            if (attemptsThisCall >= attemptBudget) {
                ctx.lastCallBudgetExhausted = true;
                break;
            }
            auto& g = ctx.groups[gi];
            if (!g.initialized) {
                if (!prepare_group(ctx, gi, pb, state, pt, cfg, budget)) {
                    active = true;
                    break;
                }
            }
            if (g.exhausted)
                continue;
            active = true;
            const auto& o = pt.versions[(size_t)g.vi].orientations[(size_t)g.oi];
            auto r = try_group_attempt(ctx, g, pb, state, o, cfg, budget);
            if (r == GroupAttemptResult::Canceled) {
                ctx.canceled = true;
                break;
            }
            if (r == GroupAttemptResult::Accepted || r == GroupAttemptResult::Rejected) {
                ++attemptsThisCall;
                progress = true;
            }
        }
        firstRound = false;
        if (ctx.canceled || ctx.lastCallBudgetExhausted)
            break;
        if (ctx.candidates.size() >= targetAccepted)
            break;
        if (!progress) {
            if (active) {
                ctx.allExhausted = true;
            } else
                ctx.allExhausted = true;
            break;
        }
    }
    bool targetReachedNow = ctx.candidates.size() >= targetAccepted;
    if (targetReachedNow)
        ctx.targetReached = true;
    if (ctx.lastCallBudgetExhausted) {
        // Historical truncation for diagnostics; lastCallBudgetExhausted is the
        // only budget flag consulted by a subsequent advance_context call.
        ctx.budgetExhausted = true;
        ctx.truncated = true;
    }
    if (targetReachedNow && !ctx.allExhausted)
        ctx.truncated = true;
    if (ctx.cnt.truncated)
        ctx.truncated = true;
    for (auto& g : ctx.groups) {
        if (g.exhausted && g.accepted == 0 && !g.planEmpty)
            g.noAccept = true;
        if (!g.exhausted && (ctx.lastCallBudgetExhausted || ctx.canceled || targetReachedNow))
            g.budgetUncovered = true;
        if (g.budgetUncovered)
            g.truncated = true;
    }
}
static void report_context_step(CandidateGenerationContext& ctx, Stats& stats, bool probe) {
    size_t da = ctx.cnt.attempts - ctx.reportedAttempts;
    size_t dacc = ctx.cnt.accepted - ctx.reportedAccepted;
    size_t db = ctx.cnt.boundsRejects - ctx.reportedBounds, dh = ctx.cnt.heightRejects - ctx.reportedHeight;
    size_t dc = ctx.cnt.collisionRejects - ctx.reportedCollision,
           dct = ctx.cnt.contactRejects - ctx.reportedContact;
    uint64_t dcn = ctx.collisionNs - ctx.reportedCollisionNs, dtn = ctx.contactNs - ctx.reportedContactNs;
    stats.boundsRejects.fetch_add(db);
    stats.heightRejects.fetch_add(dh);
    stats.collisionRejects.fetch_add(dc);
    stats.contactRejects.fetch_add(dct);
    stats.collisionNs.fetch_add(dcn);
    stats.contactNs.fetch_add(dtn);
    if (probe) {
        stats.probeAttempts.fetch_add(da);
        stats.probeAccepted.fetch_add(dacc);
    } else {
        stats.continuationAttempts.fetch_add(da);
        stats.continuationAccepted.fetch_add(dacc);
    }
    bool truncatedReport = ctx.truncated || ctx.budgetExhausted || ctx.targetReached || ctx.canceled;
    if (truncatedReport)
        stats.candidateTruncations.fetch_add(1, memory_order_relaxed);
    stats.recordGeneration(ctx.type, (int)da, (int)dacc, probe, truncatedReport);
    {
        lock_guard<mutex> lk(stats.detailMutex);
        for (auto& g : ctx.groups) {
            string key = to_string(ctx.type) + "|" + to_string(g.vi) + "|" + to_string(g.oi);
            stats.orientationAttempts[key] += g.attempts - g.reportedAttempts;
            stats.orientationAccepted[key] += g.accepted - g.reportedAccepted;
            g.reportedAttempts = g.attempts;
            g.reportedAccepted = g.accepted;
            if (g.truncated && !g.reportedTruncated) {
                ++stats.orientationTruncations[key];
                g.reportedTruncated = true;
            }
            if (g.budgetUncovered && !g.reportedBudgetUncovered) {
                ++stats.orientationBudgetUncovered[key];
                g.reportedBudgetUncovered = true;
            }
            if (g.noAccept && !g.reportedNoAccept) {
                ++stats.orientationExhaustedNoAccept[key];
                g.reportedNoAccept = true;
            }
        }
        for (int c = 0; c < 4; ++c) {
            string key = xy_source_name(c);
            stats.xySourceAttempts[key] += ctx.xyAttempts[c] - ctx.reportedXYAttempts[c];
            stats.xySourceGenerated[key] += ctx.xyGenerated[c] - ctx.reportedXYGenerated[c];
            stats.xySourceTruncated[key] += ctx.xyTruncated[c] - ctx.reportedXYTruncated[c];
            ctx.reportedXYAttempts[c] = ctx.xyAttempts[c];
            ctx.reportedXYGenerated[c] = ctx.xyGenerated[c];
            ctx.reportedXYTruncated[c] = ctx.xyTruncated[c];
        }
        stats.contactFastCalls.fetch_add(ctx.fastContactCalls - ctx.reportedFastContactCalls);
        stats.contactFastEarlySuccess.fetch_add(ctx.fastContactEarlySuccess -
                                                ctx.reportedFastContactEarlySuccess);
        stats.contactFastFallbacks.fetch_add(ctx.fastContactFallbacks - ctx.reportedFastContactFallbacks);
        ctx.reportedFastContactCalls = ctx.fastContactCalls;
        ctx.reportedFastContactEarlySuccess = ctx.fastContactEarlySuccess;
        ctx.reportedFastContactFallbacks = ctx.fastContactFallbacks;
        stats.zExactAttempts.fetch_add(ctx.zExactAttempts - ctx.reportedZExactAttempts);
        stats.zSampleAttempts.fetch_add(ctx.zSampleAttempts - ctx.reportedZSampleAttempts);
        stats.zExactGenerated.fetch_add(ctx.zExactGenerated - ctx.reportedZExactGenerated);
        stats.zSampleGenerated.fetch_add(ctx.zSampleGenerated - ctx.reportedZSampleGenerated);
        ctx.reportedZExactAttempts = ctx.zExactAttempts;
        ctx.reportedZSampleAttempts = ctx.zSampleAttempts;
        ctx.reportedZExactGenerated = ctx.zExactGenerated;
        ctx.reportedZSampleGenerated = ctx.zSampleGenerated;
    }
    ctx.reportedAttempts = ctx.cnt.attempts;
    ctx.reportedAccepted = ctx.cnt.accepted;
    ctx.reportedBounds = ctx.cnt.boundsRejects;
    ctx.reportedHeight = ctx.cnt.heightRejects;
    ctx.reportedCollision = ctx.cnt.collisionRejects;
    ctx.reportedContact = ctx.cnt.contactRejects;
    ctx.reportedCollisionNs = ctx.collisionNs;
    ctx.reportedContactNs = ctx.contactNs;
}
GenResult generate_candidates(const Problem& pb, const State& state, int chosenType, size_t limit,
                              const SearchConfig& cfg, const SearchBudget& budget, Stats& stats, bool probe) {
    GenResult res;
    if (chosenType < 0 || chosenType >= (int)state.remaining.size() || state.remaining[chosenType] <= 0 ||
        pb.parts[(size_t)chosenType].phase != state.phase)
        return res;
    if (probe)
        stats.probeGenerationCalls.fetch_add(1, memory_order_relaxed);
    else
        stats.fullGenerationCalls.fetch_add(1, memory_order_relaxed);
    auto ctx = make_context(pb, state, chosenType);
    if (ctx->groups.empty())
        return res;
    size_t attemptBudget = probe ? cfg.probe_attempt_budget : cfg.expansion_attempt_budget;
    advance_context(*ctx, pb, state, pb.parts[(size_t)chosenType], limit, attemptBudget, cfg, budget);
    report_context_step(*ctx, stats, probe);
    res.candidates = ctx->candidates;
    res.cnt = ctx->cnt;
    res.cnt.canceled = ctx->canceled;
    res.cnt.truncated = ctx->truncated || ctx->budgetExhausted || ctx->targetReached;
    res.context = ctx;
    return res;
}
void continue_selected_context(CandidateGenerationContext& ctx, const Problem& pb, const State& state,
                               const PartType& pt, size_t targetCandidates, const SearchConfig& cfg,
                               const SearchBudget& budget, Stats& stats) {
    if (ctx.candidates.size() >= targetCandidates)
        return;
    advance_context(ctx, pb, state, pt, targetCandidates, cfg.expansion_attempt_budget, cfg, budget);
    report_context_step(ctx, stats, false);
}

// Cheap deterministic type order.  It does not generate geometry; it uses only
// the phase, static fit-orientation count, maximum envelope volume, orientation
// count, quantity and id.  This replaces probing every remaining type.

static bool cheap_type_less(const Problem& pb, int ta, int tb) {
    const auto& A = pb.parts[(size_t)ta];
    const auto& B = pb.parts[(size_t)tb];
    if (A.static_fit_orientation_count != B.static_fit_orientation_count)
        return A.static_fit_orientation_count < B.static_fit_orientation_count;
    if (fabs(A.static_max_bbox_volume - B.static_max_bbox_volume) > 1e-9)
        return A.static_max_bbox_volume > B.static_max_bbox_volume;
    if (A.static_total_orientation_count != B.static_total_orientation_count)
        return A.static_total_orientation_count < B.static_total_orientation_count;
    if (A.quantity != B.quantity)
        return A.quantity > B.quantity;
    return A.id < B.id;
}
TypeChoice choose_type_heuristic(const Problem& pb, const State& state, const SearchConfig& cfg,
                                 const SearchBudget& budget, Stats& stats) {
    TypeChoice choice;
    vector<int> feasible;
    for (size_t t = 0; t < pb.parts.size(); ++t) {
        if (state.remaining[t] <= 0 || pb.parts[t].phase != state.phase)
            continue;
        if (pb.parts[t].placeable_version_count == 0 || pb.parts[t].static_fit_orientation_count == 0) {
            stats.probeTypesStaticUnfit.fetch_add(1, memory_order_relaxed);
            DeadEndTypeInfo di;
            di.type_id = pb.parts[t].id;
            di.remaining = state.remaining[t];
            di.static_fit_orientation_count = pb.parts[t].static_fit_orientation_count;
            di.placeable_version_count = pb.parts[t].placeable_version_count;
            di.static_unfit = true;
            choice.probeInfo.push_back(move(di));
            continue;
        }
        feasible.push_back((int)t);
    }
    choice.feasible_types = feasible.size();
    if (feasible.empty())
        return choice;
    sort(feasible.begin(), feasible.end(), [&](int a, int b) { return cheap_type_less(pb, a, b); });
    size_t batchSize = cfg.probe_shortlist == 0 ? feasible.size() : min(feasible.size(), cfg.probe_shortlist);
    choice.shortlisted_types = 0;
    stats.probeShortlistCalls.fetch_add(1, memory_order_relaxed);
    size_t maxBranches = cfg.multi_type_branch ? max<size_t>(1, cfg.max_type_branches) : 1;
    size_t probed = 0;
    for (size_t batchStart = 0; batchStart < feasible.size(); batchStart += batchSize) {
        size_t batchEnd = min(feasible.size(), batchStart + batchSize);
        vector<TypeBranch> found;
        for (size_t i = batchStart; i < batchEnd; ++i) {
            int t = feasible[i];
            if (budget.expired()) {
                choice.canceled = true;
                break;
            }
            size_t lim = min(cfg.probe_candidates, cfg.max_candidates_per_state);
            GenResult r;
            {
                ScopedNsTimer timer(stats.probeGenNs);
                r = generate_candidates(pb, state, t, lim, cfg, budget, stats, true);
            }
            ++probed;
            choice.shortlisted_types = probed;
            {
                DeadEndTypeInfo di;
                di.type_id = pb.parts[t].id;
                di.remaining = state.remaining[t];
                di.probed = true;
                di.static_fit_orientation_count = pb.parts[t].static_fit_orientation_count;
                di.placeable_version_count = pb.parts[t].placeable_version_count;
                di.attempts = r.context ? r.context->cnt.attempts : r.cnt.attempts;
                di.accepted = r.candidates.size();
                di.canceled = r.cnt.canceled;
                if (r.context) {
                    di.truncated = r.context->truncated || r.context->budgetExhausted;
                    di.target_reached = r.context->targetReached;
                    di.all_exhausted = r.context->allExhausted;
                    di.generated_candidates = r.context->candidates.size();
                    di.bounds_rejects = r.context->cnt.boundsRejects;
                    di.height_rejects = r.context->cnt.heightRejects;
                    di.collision_rejects = r.context->cnt.collisionRejects;
                    di.contact_rejects = r.context->cnt.contactRejects;
                    for (auto& g : r.context->groups) {
                        ++di.groups;
                        if (g.attempts > 0)
                            ++di.groups_attempted;
                        if (g.exhausted)
                            ++di.groups_exhausted;
                        if (g.noAccept)
                            ++di.groups_no_accept;
                        if (g.budgetUncovered)
                            ++di.groups_budget_uncovered;
                        if (g.planEmpty)
                            ++di.groups_plan_empty;
                        DeadEndGroupInfo gi;
                        gi.version = g.vi;
                        gi.orient = g.oi;
                        gi.attempts = g.attempts;
                        gi.accepted = g.accepted;
                        gi.z_exact_generated = g.zExact.size();
                        gi.z_sample_generated = g.zSample.size();
                        gi.xy_generated = g.xys.size();
                        gi.bounds_rejects = g.boundsRejects;
                        gi.height_rejects = g.heightRejects;
                        gi.collision_rejects = g.collisionRejects;
                        gi.contact_rejects = g.contactRejects;
                        gi.initialized = g.initialized;
                        gi.exhausted = g.exhausted;
                        gi.plan_empty = g.planEmpty;
                        gi.no_accept = g.noAccept;
                        gi.truncated = g.truncated;
                        gi.budget_uncovered = g.budgetUncovered;
                        di.group_details.push_back(move(gi));
                    }
                }
                choice.probeInfo.push_back(move(di));
            }
            if (r.cnt.canceled) {
                choice.canceled = true;
                break;
            }
            if (r.candidates.empty())
                continue;
            TypeBranch br;
            br.type = t;
            br.gen = move(r);
            found.push_back(move(br));
        }
        if (!found.empty()) {
            sort(found.begin(), found.end(), [&](const TypeBranch& a, const TypeBranch& b) {
                size_t ca = a.gen.candidates.size(), cb = b.gen.candidates.size();
                if (ca != cb)
                    return ca < cb;
                double va = pb.parts[(size_t)a.type].static_max_bbox_volume,
                       vb = pb.parts[(size_t)b.type].static_max_bbox_volume;
                if (fabs(va - vb) > 1e-12)
                    return va > vb;
                return pb.parts[(size_t)a.type].id < pb.parts[(size_t)b.type].id;
            });
            for (size_t i = 0; i < found.size() && i < maxBranches; ++i)
                choice.branches.push_back(move(found[i]));
            break;
        }
        if (choice.canceled)
            break;
    }
    choice.skipped_by_shortlist = feasible.size() - probed;
    if (choice.skipped_by_shortlist)
        stats.probeTypesSkippedByShortlist.fetch_add(choice.skipped_by_shortlist, memory_order_relaxed);
    return choice;
}

void record_failure_state(const Problem& pb, const State& parent, const TypeChoice& tc,
                          const SearchBudget& budget, Stats& stats) {
    DeadEndRecord rec;
    rec.depth = parent.placements.size();
    rec.phase = parent.phase;
    rec.state_key_b64 = base64_encode(parent.key);
    for (auto& pl : parent.placements) {
        const auto& pt = pb.parts[(size_t)pl.type];
        const auto& v = pt.versions[(size_t)pl.version];
        ostringstream ss;
        ss << pt.id << ":" << v.shape.version_id << ":o" << pl.orient << "@(" << fmt_num(um2mm(pl.x_um))
           << "," << fmt_num(um2mm(pl.y_um)) << "," << fmt_num(um2mm(pl.z_um)) << ")";
        rec.placements.push_back(ss.str());
    }
    bool anyCanceled = false, anyUncovered = false, anyTruncated = false, anyStaticUnfit = false;
    for (size_t t = 0; t < pb.parts.size(); ++t) {
        if (parent.remaining[t] <= 0 || pb.parts[t].phase != parent.phase)
            continue;
        DeadEndTypeInfo di;
        di.type_id = pb.parts[t].id;
        di.remaining = parent.remaining[t];
        di.static_fit_orientation_count = pb.parts[t].static_fit_orientation_count;
        di.placeable_version_count = pb.parts[t].placeable_version_count;
        bool found = false;
        for (auto& x : tc.probeInfo)
            if (x.type_id == di.type_id) {
                di = x;
                found = true;
                break;
            }
        if (!found) {
            di.probed = false;
            di.static_unfit = (di.static_fit_orientation_count == 0 || di.placeable_version_count == 0);
        }
        anyCanceled |= di.canceled;
        anyStaticUnfit |= di.static_unfit;
        anyTruncated |= di.truncated || di.target_reached;
        anyUncovered |= (!di.probed && !di.static_unfit) || di.groups_budget_uncovered > 0 ||
                        (di.probed && !di.all_exhausted && di.accepted == 0);
        rec.remaining_types.push_back(move(di));
    }
    if (budget.expired() || tc.canceled)
        rec.reason = "probe_time_or_deadline_canceled";
    else if (anyUncovered)
        rec.reason = "probe_budget_or_group_coverage_incomplete";
    else if (anyTruncated)
        rec.reason = "probe_candidate_caps_hit_without_accepted_candidate";
    else if (anyStaticUnfit)
        rec.reason = "some_remaining_types_statically_unfit";
    else
        rec.reason = "all_planned_candidates_rejected_by_bounds_height_collision_or_contact";
    if (anyCanceled || anyTruncated || anyUncovered)
        stats.coverageIncompleteFailures.fetch_add(1, memory_order_relaxed);
    stats.recordDeadEnd(move(rec));
}
// ---------------------------------------------------------------------------
// Global de-duplication registry.  Each shard locks a hash bucket and compares
// the complete canonical key; equal hashes alone never merge two states.
// ---------------------------------------------------------------------------
