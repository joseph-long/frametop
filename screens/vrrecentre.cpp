// "recentre [N BEARING]": the quick reset (ft-layout reset) on the room's panels, by recentre.h's rules. N
// is the panel they go by, BEARING where the layout has it round you (degrees, left positive); without them
// (no screen of the layout in the room: desktopless) it's the nearest you see, and the middle of what you
// see comes straight ahead. All of the room goes, shown or not: screens, remote displays, floating windows,
// apps' panels, the front slot's home and a stopped remote display's place. Keep in View ends (user,
// 2026-10-23, and again 2026-11-25): a panel pinned to your head is left in the room where you see it then.
// What's pinned to a wrist or the dashboard stays on its pin (the tiles: "tiles recentre", vrtiles.cpp), and
// one held stays in the hand. Where the screens were arranged from (vrarrangedfrom.cpp) is your head now.

#include "vrpanel.h"
#include "recentre.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace ftvr {

double g_resetFill = recentre::kFill * 100;

namespace {
bool Free(int i, const Screen &s) { return s.glueTo < 0 && (!s.floating || s.floatOn) && !HeldElsewhere(s, i); }
bool InRoom(int i, const Screen &s) { return s.pinned == kNone && Free(i, s); }
bool InView(int i, const Screen &s) { return s.pinned == vr::k_unTrackedDeviceIndex_Hmd && Free(i, s); }

// The view both eyes see, measured from its middle out to its nearest edge (radians): (wide, tall). SteamVR's
// raw projection per eye; with none (no headset), the Frame's about 100 x 100 degrees.
void ViewFov(double *hfov, double *vfov) {
    double h = 1e9, v = 1e9;
    for (const vr::EVREye eye : {vr::Eye_Left, vr::Eye_Right}) {
        float l = 0, r = 0, t = 0, b = 0;
        vr::VRSystem()->GetProjectionRaw(eye, &l, &r, &t, &b);   // (tangents: left and top negative)
        h = std::min(h, 2 * std::atan(std::min(std::fabs(double(l)), std::fabs(double(r)))));
        v = std::min(v, 2 * std::atan(std::min(std::fabs(double(t)), std::fabs(double(b)))));
    }
    if (!(h > 0.3 && h < 3) || !(v > 0.3 && v < 3)) h = v = 100 * M_PI / 180;
    *hfov = h, *vfov = v;
}

double FromHead(const Screen &s, const Mat &head) {
    return std::hypot(s.pose.m[0][3] - head.m[0][3], s.pose.m[1][3] - head.m[1][3], s.pose.m[2][3] - head.m[2][3]);
}

// The panel asked for, else the nearest shown (and placed), else the nearest; -1: none in the room.
int LeadOf(int asked, const Mat &head) {
    const auto it = g_screens.find(asked);
    if (it != g_screens.end() && InRoom(asked, it->second)) return asked;
    int best = -1;
    for (const bool shown : {true, false}) {
        double nearest = 0;
        for (const auto &[i, s] : g_screens) {
            if (!InRoom(i, s) || (shown && (!s.visible || s.from.unplaced))) continue;
            const double d = FromHead(s, head);
            if (best < 0 || d < nearest) best = i, nearest = d;
        }
        if (best >= 0) break;
    }
    return best;
}
}  // namespace

void RecentreCommand(const vrcmd::Cmd &c, char *reply, int size) {
    Mat head;
    if (!DevicePose(vr::k_unTrackedDeviceIndex_Hmd, &head))
        return (void)std::snprintf(reply, size, "error no head pose (headset off?)");
    LayoutLetGo("a reset");
    SettleForReset();
    const int lead = LeadOf(c.n - 1, head);
    if (lead >= 0 && lead == c.n - 1 && g_screens.at(lead).from.unplaced)   // (nothing of yours to keep: ft-layout arranges)
        return (void)std::snprintf(reply, size, "error not arranged yet");
    int moved = 0;
    const recentre::Stood here = recentre::StoodAt(head);
    std::vector<int> viewed;   // (before the room moves: they come off your head where they are)
    for (const auto &[i, s] : g_screens)
        if (InView(i, s)) viewed.push_back(i);
    if (lead >= 0) {
        const Screen &l = g_screens.at(lead);
        recentre::Lead<Mat> by;
        by.pose = l.pose;
        by.from = l.from;
        by.planned = lead == c.n - 1;
        by.bearing = c.yaw * M_PI / 180;
        std::vector<Mat> seen;
        for (const auto &[i, s] : g_screens)
            if (s.visible && InRoom(i, s) && !s.from.unplaced) seen.push_back(s.pose);
        const Mat unplaced = recentre::LevelHead(head);   // (made round the floor's middle: the same round you)
        Mat step = l.from.unplaced ? unplaced : recentre::Step(by, head, seen);
        // ...then up or down, all together, so what you see is on average at your eyes; toward you or away, so
        // the lead fills SCREEN_RESET_FILL of your view; each panel facing your eyes (Raise)
        double lift = 0, dx = 0, dz = 0, fit = 0;
        if (!l.from.unplaced) {
            std::vector<Mat> after;
            for (const Mat &v : seen) after.push_back(Mul(step, v));
            lift = recentre::Lift(after, head);
            double hfov, vfov;
            ViewFov(&hfov, &vfov);
            fit = recentre::FitDistance(l.metres, l.heightMetres(), hfov, vfov, g_resetFill / 100);
            recentre::Push(Mul(step, l.pose), head, fit, &dx, &dz);
        }
        for (auto &[i, s] : g_screens) {
            if (!InRoom(i, s)) continue;
            SpinForget(i);   // (turning round where you were: it stays where this puts it)
            SetAbsolute(s, s.from.unplaced ? Mul(unplaced, s.pose) : recentre::Raise(Mul(step, s.pose), dx, lift, dz, head), UniverseNow());
            s.from = here;
            ++moved;
        }
        step.m[0][3] += float(dx), step.m[1][3] += float(lift), step.m[2][3] += float(dz);   // (the places kept for later: with the rest)
        StepPlaces(step, &here);
        std::printf("recentred by screen %d: %d panel(s) moved %.2f m, turned %.0f degrees%s\n", lead + 1, moved,
                    std::hypot(l.pose.m[0][3] - by.pose.m[0][3], l.pose.m[1][3] - by.pose.m[1][3], l.pose.m[2][3] - by.pose.m[2][3]),
                    recentre::YawOf(step) * 180 / M_PI, fit > 0 ? (", " + std::to_string(int(std::lround(lift * 100))) + " cm up (their mean height at your eyes), " +
                    std::to_string(fit).substr(0, 4) + " m away (filling " + std::to_string(int(std::lround(g_resetFill))) + "% of your view)").c_str() : "");
    }
    for (const int i : viewed) {
        Screen &s = g_screens.at(i);
        Mat p;
        if (!ScreenPose(s, &p)) continue;
        SetAbsolute(s, p, UniverseNow());
        s.from = here;
        ++moved;
        std::printf("screen %d: unpinned from the head, left in the room (a reset)\n", i + 1);
    }
    if (moved) {
        ArrangeDesktopSoon();     // KWin's outputs follow where the screens are now
        ArrangedFromHead(head);   // ... and a save is relative to here (in this command: no universe change between)
    }
    std::snprintf(reply, size, "ok %d %.4f %.4f %.4f %.2f", moved, head.m[0][3], head.m[1][3], head.m[2][3],
                  recentre::YawOf(head) * 180 / M_PI);
}

}  // namespace ftvr
