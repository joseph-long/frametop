// The quick reset's rules (ft-layout reset; vrrecentre.cpp; user, 2026-11-25: "when you reset layouts, it
// actually resets the position of all of your displays. We just want reset layout to recenter things based
// off of where you're looking"). Everything in the room moves in one piece, by one level step: turned about
// the way up and moved, nothing of it nearer to or further from the rest. The step takes where your head was
// when the lead (your main screen) was last placed, facing so that the lead is where the layout has it round
// you, to where your head is now: so the lead is straight ahead again (or where its layout has it), as far
// as you had it; then all of it up or down so the panels you see are, on average, at your eyes (Lift), and
// toward you or away so the lead fills SCREEN_RESET_FILL of your view (FitDistance, Push), each facing your eyes (Raise).
//   M is any type with a float m[3][4] (vr::HmdMatrix34_t in vrrecentre.cpp). Header only, no OpenVR, so
// its test runs anywhere (screens/tests/recentre-test.cpp).
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "posemath.h"

namespace recentre {

constexpr double kFlatM = 0.2;      // nearer than this on the floor, which way it is from you means nothing
constexpr double kGuessM = 1.5;     // not known where you stood: this far in front of the lead
constexpr double kAgree = 0.3;      // panels all round you have no middle (their mean direction is shorter than this)

// Yaw as ft-screens' "head" has it (radians, left positive, 0 facing -Z): of a pose's back (its +Z), and
// the one you face to look along (dx, dz).
template <class M>
double YawOf(const M &m) { return std::atan2(double(m.m[0][2]), double(m.m[2][2])); }
inline double YawAlong(double dx, double dz) { return std::atan2(-dx, -dz); }

// A level frame at a point, facing `yaw`.
template <class M>
M Level(double x, double y, double z, double yaw) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    M m = posemath::Translation<M>(x, y, z);
    m.m[0][0] = float(c), m.m[0][2] = float(s), m.m[2][0] = float(-s), m.m[2][2] = float(c);
    return m;
}
template <class M>
M LevelHead(const M &head) { return Level<M>(head.m[0][3], head.m[1][3], head.m[2][3], YawOf(head)); }

// Where your head was when a panel was last placed or moved (no head pose then: not known).
struct Stood {
    bool known = false;
    float at[3] = {};
    bool unplaced = false;   // made with no head pose, round a pretended head at the floor's middle, and not placed since
};
template <class M>
Stood StoodAt(const M &head, bool unplaced = false) { return {true, {head.m[0][3], head.m[1][3], head.m[2][3]}, unplaced}; }
// The room moved by `j`, and where you stood with it.
template <class M>
Stood Moved(const M &j, const Stood &s) {
    Stood out = StoodAt(posemath::Mul(j, posemath::Translation<M>(s.at[0], s.at[1], s.at[2])), s.unplaced);
    out.known = s.known;
    return out;
}

// The panel the rest go by.
template <class M>
struct Lead {
    M pose{};
    Stood from;             // where your head was when it was last placed
    bool planned = false;   // the layout says where it is round you: `bearing` (radians, left positive)
    double bearing = 0;
};

// Where you stood, as a level frame: `centres` are the panels you see (the lead too), whose middle is
// straight ahead of you when no layout says where the lead is.
template <class M>
M From(const Lead<M> &lead, const M &head, const std::vector<M> &centres) {
    const double own = YawOf(lead.pose);   // (facing the lead's front)
    double p[3] = {lead.pose.m[0][3] + std::sin(own) * kGuessM, head.m[1][3], lead.pose.m[2][3] + std::cos(own) * kGuessM};
    if (lead.from.known)
        for (int k = 0; k < 3; ++k) p[k] = lead.from.at[k];
    double yaw = own;
    const double dx = lead.pose.m[0][3] - p[0], dz = lead.pose.m[2][3] - p[2];
    if (lead.planned) {
        yaw = (std::hypot(dx, dz) < kFlatM ? own : YawAlong(dx, dz)) - lead.bearing;
    } else {
        double x = 0, z = 0;
        int n = 0;
        for (const M &c : centres) {
            const double cx = c.m[0][3] - p[0], cz = c.m[2][3] - p[2], d = std::hypot(cx, cz);
            if (d >= kFlatM) x += cx / d, z += cz / d, ++n;
        }
        if (n && std::hypot(x, z) >= kAgree * n) yaw = YawAlong(x, z);
    }
    return Level<M>(p[0], p[1], p[2], yaw);
}

// The step everything in the room makes.
template <class M>
M Step(const Lead<M> &lead, const M &head, const std::vector<M> &centres) {
    return posemath::Mul(LevelHead(head), posemath::Inverse(From(lead, head, centres)));
}

// After the step: how far everything goes up (metres, down negative) so the panels you see, `centres` (where
// the step put them), have their mean height at your eyes (user, 2026-12-30: "Upon recentering I would like
// the screens to be repositioned such that their mean height equals the eye height reported. This will adjust
// the whole arrangement up or down while retaining relative displacement from eye height"). None seen, 0.
template <class M>
double Lift(const std::vector<M> &centres, const M &head) {
    if (centres.empty()) return 0;
    double y = 0;
    for (const M &c : centres) y += c.m[1][3];
    return head.m[1][3] - y / centres.size();
}

// How far from your eyes a panel w x h metres fills `fill` of the view, `hfov` wide and `vfov` tall (radians):
// whichever of its width and height reaches that first (user, 2026-12-30: the main screen should "subtend an
// angle ~5% under the FOV horizontally or vertically (whichever ends up being the long direction)"; a reset that
// kept how far it was left one carried overhead "a few inches from my face"; then 90% was "still too close for
// comfort", and 60% looked like what was meant: SCREEN_RESET_FILL). Flat, seen square on.
constexpr double kFill = 0.60;
inline double FitDistance(double w, double h, double hfov, double vfov, double fill = kFill) {
    return std::max(w / 2 / std::tan(fill * hfov / 2), h / 2 / std::tan(fill * vfov / 2));
}

// The level move (dx, dz) that puts `at` (a panel's centre) `dist` from your eyes on the floor's plane, along
// the line from them to it (to straight ahead of you when it's right above or below: no line to go along).
template <class M>
void Push(const M &at, const M &head, double dist, double *dx, double *dz) {
    double x = at.m[0][3] - head.m[0][3], z = at.m[2][3] - head.m[2][3];
    double flat = std::hypot(x, z);
    if (flat < kFlatM) {
        const double yaw = YawOf(head);
        x = -std::sin(yaw), z = -std::cos(yaw), flat = 1;   // (straight ahead: -Z turned by yaw)
        *dx = head.m[0][3] + x * dist - at.m[0][3], *dz = head.m[2][3] + z * dist - at.m[2][3];
        return;
    }
    *dx = x / flat * (dist - flat), *dz = z / flat * (dist - flat);
}

// Pose p (where the step put it) moved by (dx, dy, dz), its front pointing at your eyes, upright (user,
// 2026-12-30: "After reset, the normal of the panel should point to the user's eye location"; a reset that kept
// a screen's angle to you kept one it had picked up along the way, and it "came down practically edge-on").
template <class M>
M Raise(const M &p, double dx, double dy, double dz, const M &head) {
    const double at[3] = {p.m[0][3] + dx, p.m[1][3] + dy, p.m[2][3] + dz};
    return posemath::FacingPose(at, head);
}

}  // namespace recentre
