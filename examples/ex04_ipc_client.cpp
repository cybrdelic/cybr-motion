// Example 04 — 852-Byte Shared-Memory IPC ABI, Coordinate Transforms & Live Python Worker Client.
#include "cybr_motion/ipc_client.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace cybr::motion;

namespace {

bool hasPauseFlag(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--pause") == 0) return true;
    }
    return false;
}

} // namespace

int main(int argc, char** argv) {
    std::printf("=== CYBR-Motion Example 04: 852B Shm IPC ABI & MotionWorkerClient ===\n");

    // 1. Compile-time ABI verification & MuJoCo <-> Y-up coordinate round-trip
    static_assert(sizeof(RagdollShmPacket) == 852, "RagdollShmPacket must remain 852 bytes");
    const glm::vec3 pYUp(1.25f, 0.94f, -3.50f);
    const glm::vec3 pMj = yUpToMjPos(pYUp);
    const float raw[3] = {pMj.x, pMj.y, pMj.z};
    const glm::vec3 back = mjToYUpPos(raw);
    const float posErr = glm::length(back - pYUp);

    const float yaw = -glm::half_pi<float>();
    const float qMj[4] = {std::cos(0.5f * yaw), 0.0f, 0.0f, std::sin(0.5f * yaw)};
    const glm::vec3 fwd = mjToYUpQuat(qMj) * glm::vec3(0.0f, 0.0f, 1.0f);
    if (posErr > 1e-5f || std::abs(fwd.x + 1.0f) > 1e-4f || std::abs(fwd.z) > 1e-4f) {
        std::fprintf(stderr, "[FAIL] Axis transform check failed\n");
        return 1;
    }
    std::printf("  [1] RagdollShmPacket ABI = %zu bytes | axis round-trip err=%.2e | yaw(-pi/2)->(%.2f, %.2f, %.2f)\n",
                sizeof(RagdollShmPacket), posErr, fwd.x, fwd.y, fwd.z);

    // 2. Exercise terrain probe helper against a 10% uphill slope raycast callback
    MotionWorkerClient client;
    StaticRaycastFn slopedFloor = [](const glm::vec3& origin, const glm::vec3& dir, float maxDist) -> RayHit {
        RayHit h{};
        if (dir.y < -0.5f) {
            const float floorY = 0.10f * origin.z;
            const float dist = (origin.y - floorY) / (-dir.y);
            if (dist >= 0.0f && dist <= maxDist) {
                h.hit = true;
                h.distance = dist;
                h.point = glm::vec3(origin.x, floorY, origin.z);
                h.normal = glm::normalize(glm::vec3(0.0f, 1.0f, -0.10f));
            }
        }
        return h;
    };

    // 3. Spawn live Win32 Shared-Memory Python worker (`cybr_motion.worker`), step 30 frames & measure IPC latency
    WorkerLaunchConfig cfg{};
    cfg.backendMode = BackendMode::PythonIpc;
    const auto t0 = std::chrono::steady_clock::now();
    if (!client.start(glm::vec3(0.0f, 0.0f, 0.0f), 0.0f, cfg)) {
        std::fprintf(stderr, "[FAIL] MotionWorkerClient start failed: %s\n", client.lastError().c_str());
        return 1;
    }
    const double bootMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    MotionCommand cmd{};
    cmd.forwardSpeedMps = 1.20f;
    BodyPoseSnapshot snap{};
    double stepSumMs = 0.0;
    for (int i = 0; i < 30; ++i) {
        const TerrainSample ts = client.queryWorldTerrain(slopedFloor);
        const auto s0 = std::chrono::steady_clock::now();
        if (!client.step(0.02f, cmd, ts, snap)) {
            std::fprintf(stderr, "[FAIL] IPC step %d failed\n", i);
            client.shutdown();
            return 1;
        }
        stepSumMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
    }

    const auto tel = client.telemetry();
    if (!tel.connected || tel.totalGrfN < 400.0f || tel.fractureCount != 0) {
        std::fprintf(stderr, "[FAIL] IPC telemetry check failed (connected=%d, grf=%.0f N, frac=%d)\n",
                     static_cast<int>(tel.connected), tel.totalGrfN, tel.fractureCount);
        client.shutdown();
        return 1;
    }
    std::printf("  [2] Win32 Shm Worker PID=%u booted in %.1f ms | avgStep=%.3f ms | GRF=%.0f N | phase=%s\n",
                client.workerPid(), bootMs, stepSumMs / 30.0, tel.totalGrfN, tel.phaseLabel.c_str());

    client.shutdown();
    std::printf("[PASS] ex04_ipc_client\n");
    if (hasPauseFlag(argc, argv)) {
        std::printf("\nPress Enter to close...");
        std::getchar();
    }
    return 0;
}
