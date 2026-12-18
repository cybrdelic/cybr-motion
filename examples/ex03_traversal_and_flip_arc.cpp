// Example 03 — Analytical Ballistic Flip Arc & Multi-Foot Staircase Traversal.
#include "cybr_motion/flip_arc.hpp"
#include "cybr_motion/session.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace cybr::motion;

namespace {

std::vector<SkeletonJointDesc> buildSkeleton() {
    std::vector<SkeletonJointDesc> j;
    auto add = [&](const char* name, int32_t parent, glm::vec3 t) {
        SkeletonJointDesc d{};
        d.name = name;
        d.parentIndex = parent;
        d.bindTranslation = t;
        d.bindRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        d.bindScale = glm::vec3(1.0f);
        j.push_back(d);
        return static_cast<int32_t>(j.size() - 1);
    };
    int32_t hips   = add("Hips", -1, {0.0f, 0.996f, 0.0f});
    int32_t spine  = add("Spine", hips, {0.0f, 0.12f, 0.0f});
    int32_t spine1 = add("Spine1", spine, {0.0f, 0.14f, 0.0f});
    int32_t spine2 = add("Spine2", spine1, {0.0f, 0.15f, 0.0f});
    int32_t neck   = add("Neck", spine2, {0.0f, 0.16f, 0.0f});
    add("Head", neck, {0.0f, 0.11f, 0.0f});
    int32_t lClav = add("LeftShoulder", spine2, {0.06f, 0.12f, 0.0f});
    int32_t lArm  = add("LeftArm", lClav, {0.11f, 0.0f, 0.0f});
    int32_t lFore = add("LeftForeArm", lArm, {0.18f, -0.22f, 0.0f});
    add("LeftHand", lFore, {0.17f, -0.19f, 0.0f});
    int32_t rClav = add("RightShoulder", spine2, {-0.06f, 0.12f, 0.0f});
    int32_t rArm  = add("RightArm", rClav, {-0.11f, 0.0f, 0.0f});
    int32_t rFore = add("RightForeArm", rArm, {-0.18f, -0.22f, 0.0f});
    add("RightHand", rFore, {-0.17f, -0.19f, 0.0f});
    int32_t lUp = add("LeftUpLeg", hips, {0.10f, -0.05f, 0.0f});
    int32_t lLg = add("LeftLeg", lUp, {0.0f, -0.44f, 0.0f});
    int32_t lFt = add("LeftFoot", lLg, {0.0f, -0.42f, 0.0f});
    add("LeftToeBase", lFt, {0.0f, -0.06f, 0.14f});
    int32_t rUp = add("RightUpLeg", hips, {-0.10f, -0.05f, 0.0f});
    int32_t rLg = add("RightLeg", rUp, {0.0f, -0.44f, 0.0f});
    int32_t rFt = add("RightFoot", rLg, {0.0f, -0.42f, 0.0f});
    add("RightToeBase", rFt, {0.0f, -0.06f, 0.14f});
    return j;
}

bool hasPauseFlag(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--pause") == 0) return true;
    }
    return false;
}

} // namespace

int main(int argc, char** argv) {
    std::printf("=== CYBR-Motion Example 03: Ballistic Flip Arc & Staircase Traversal ===\n");

    // 1. Verify exact constant-gravity ballistic flip arc across 8 tick rates and 5 landing elevations
    constexpr double duration = 1.2, airborne = 0.72, launch = 0.216;
    double maxHeightErr = 0.0, maxVelErr = 0.0;
    for (int hz : {20, 30, 37, 60, 99, 100, 144, 200}) {
        for (double rise : {-0.6, -0.25, 0.0, 0.18, 0.32}) {
            const double v0 = (rise + 0.5 * 9.81 * airborne * airborne) / airborne;
            for (int i = 0; i <= static_cast<int>(std::ceil(hz * duration)); ++i) {
                const double t = std::min(duration, static_cast<double>(i) / hz);
                const double air = std::clamp(t - launch, 0.0, airborne);
                const double yRef = v0 * air - 0.5 * 9.81 * air * air;
                const double phase = t / flip::duration;
                maxHeightErr = std::max(maxHeightErr, std::abs(yRef - flip::lift(phase, rise)));
                if (air > 1e-8 && air < airborne - 1e-8) {
                    maxVelErr = std::max(maxVelErr, std::abs((v0 - 9.81 * air) - flip::verticalSpeed(phase, rise)));
                }
            }
        }
    }
    if (maxHeightErr > 1e-10 || maxVelErr > 1e-10) {
        std::fprintf(stderr, "[FAIL] Flip arc drift height=%.2e vel=%.2e\n", maxHeightErr, maxVelErr);
        return 1;
    }
    std::printf("  [1] Ballistic Flip Arc (peak=%.3f m, airTime=%.2f s): maxHeightErr=%.2e, maxVelErr=%.2e\n",
                flip::peak, flip::airTime, maxHeightErr, maxVelErr);

    // 2. Live NativeCpp multi-height per-foot stair stance & tactical Carbine ADS firing
    MotionSession session;
    session.bindSkeleton("stair_hero", buildSkeleton());
    WorkerLaunchConfig cfg{};
    cfg.backendMode = BackendMode::NativeCpp;
    if (!session.start(glm::vec3(0.0f), 0.0f, cfg)) {
        std::fprintf(stderr, "[FAIL] NativeCpp start failed: %s\n", session.lastError().c_str());
        return 1;
    }

    TerrainSample stairTs{};
    stairTs.floorNormal = glm::vec3(0.0f, 1.0f, 0.0f);
    stairTs.groundY     = 0.085f;
    stairTs.leftFootY   = 0.17f;
    stairTs.rightFootY  = 0.00f;
    stairTs.aheadNearY  = 0.34f;
    stairTs.aheadFarY   = 0.51f;

    MotionCommand cmd{};
    cmd.forwardSpeedMps   = 1.35f;
    cmd.weapon.weaponType = WeaponType::Carbine;
    cmd.weapon.stance     = WeaponStance::Ads;
    cmd.weapon.fire       = true;

    RetargetedPose pose{};
    for (int k = 0; k < 35; ++k) {
        if (!session.updateWithTerrain(0.02f, cmd, stairTs, pose)) {
            std::fprintf(stderr, "[FAIL] Stair traversal step %d failed\n", k);
            return 1;
        }
    }
    const auto tel = session.telemetry();
    if (tel.fractureCount != 0 || tel.isKo) {
        std::fprintf(stderr, "[FAIL] Expected upright zero-fracture stair stance (frac=%d, ko=%d)\n",
                     tel.fractureCount, static_cast<int>(tel.isKo));
        return 1;
    }
    std::printf("  [2] Multi-Foot Stair Stance (+17 cm L/R split) + Carbine ADS: shots=%d, peakStress=%.2f, fractures=%d\n",
                tel.weaponShotsFired, tel.peakStress, tel.fractureCount);

    session.shutdown();
    std::printf("[PASS] ex03_traversal_and_flip_arc\n");
    if (hasPauseFlag(argc, argv)) {
        std::printf("\nPress Enter to close...");
        std::getchar();
    }
    return 0;
}
