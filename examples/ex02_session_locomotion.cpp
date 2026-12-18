// Example 02 — MotionSession Pure C++20 NativeCpp Full-Gravity Locomotion + Projectile KO.
#include "cybr_motion/session.hpp"

#include <chrono>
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
    std::printf("=== CYBR-Motion Example 02: Pure C++20 NativeCpp Locomotion & Projectile KO ===\n");

    MotionSession session;
    session.bindSkeleton("native_hero", buildSkeleton());
    WorkerLaunchConfig cfg{};
    cfg.backendMode = BackendMode::NativeCpp;

    const auto t0 = std::chrono::steady_clock::now();
    if (!session.start(glm::vec3(0.0f), 0.0f, cfg)) {
        std::fprintf(stderr, "[FAIL] NativeCpp start failed: %s\n", session.lastError().c_str());
        return 1;
    }
    const double bootMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    StaticRaycastFn flatPlane = [](const glm::vec3& origin, const glm::vec3& dir, float maxDist) -> RayHit {
        RayHit h{};
        if (dir.y < -0.5f && origin.y >= 0.0f && origin.y <= maxDist) {
            h.hit = true;
            h.distance = origin.y / (-dir.y);
            h.point = glm::vec3(origin.x, 0.0f, origin.z);
            h.normal = glm::vec3(0.0f, 1.0f, 0.0f);
        }
        return h;
    };

    RetargetedPose pose{};
    MotionCommand cmd{};
    cmd.forwardSpeedMps = 1.55f;
    cmd.enableLookAt = true;
    cmd.lookDirWorld = glm::normalize(glm::vec3(0.25f, 0.05f, 0.96f));

    double stepMsSum = 0.0, grfSum = 0.0, extFzSum = 0.0, spdSum = 0.0;
    int spdCount = 0;
    for (int i = 0; i < 100; ++i) {
        const auto s0 = std::chrono::steady_clock::now();
        if (!session.update(0.02f, cmd, flatPlane, pose)) {
            std::fprintf(stderr, "[FAIL] Walk step %d failed\n", i);
            return 1;
        }
        stepMsSum += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
        grfSum    += session.telemetry().totalGrfN;
        extFzSum  += session.lastExtFzN();
        if (i >= 60) {
            spdSum += session.telemetry().speed;
            ++spdCount;
        }
    }

    const float meanWalkSpd = static_cast<float>(spdSum / std::max(spdCount, 1));
    const float meanGrf = static_cast<float>(grfSum / 100.0);
    const double meanExtFz = extFzSum / 100.0;
    const double avgMs = stepMsSum / 100.0;

    if (meanWalkSpd < 1.0f || meanGrf < 450.0f || meanExtFz > 5.0 || session.telemetry().fractureCount != 0) {
        std::fprintf(stderr, "[FAIL] Walk gate failed (spd=%.2f, grf=%.0f N, extFz=%.2f N, frac=%d)\n",
                     meanWalkSpd, meanGrf, meanExtFz, session.telemetry().fractureCount);
        return 1;
    }
    std::printf("  [1] NativeCpp MuJoCo %d booted in %.1f ms | walk=%.2f m/s | avgStep=%.3f ms (%.0f sim FPS)\n",
                session.mujocoVersion(), bootMs, meanWalkSpd, avgMs, 1000.0 / std::max(avgMs, 1e-4));
    std::printf("  [2] Full-Gravity Grounding: meanGRF=%.0f N | ext_Fz=%.2f N | pelvisZ=%.2f m | fractures=%d\n",
                meanGrf, meanExtFz, pose.pelvisWorld.z, session.telemetry().fractureCount);

    // 3. Test 19-body capsule projectile impact -> active ragdoll KO
    ProjectileSphere orb{};
    orb.position = session.latestBodyPose().pos[static_cast<int>(BodyId::Thorax)] + glm::vec3(0.0f, 0.0f, 0.16f);
    orb.velocity = glm::vec3(0.0f, 0.0f, -12.0f);
    orb.radius = 0.21f;
    orb.massKg = 2.4f;
    ProjectileImpact hit = session.testProjectileImpact(orb);
    cmd.forwardSpeedMps = 0.0f;
    for (int k = 0; k < 4; ++k) session.update(0.02f, cmd, flatPlane, pose);
    if (!hit.hit || !hit.triggersKo || !session.telemetry().isKo) {
        std::fprintf(stderr, "[FAIL] Expected projectile KO transition\n");
        return 1;
    }
    std::printf("  [3] Projectile Capsule Impact: impulse=%.0f N -> KO=%s\n",
                hit.impulseN, session.telemetry().isKo ? "TRUE" : "FALSE");

    session.shutdown();
    std::printf("[PASS] ex02_session_locomotion\n");
    if (hasPauseFlag(argc, argv)) {
        std::printf("\nPress Enter to close...");
        std::getchar();
    }
    return 0;
}
