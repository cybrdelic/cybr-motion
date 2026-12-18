// Example 01 — HumanoidRetargeter: Skeleton Binding, 2-Bone Foot-Lock IK & 0.01-Scale Armature.
#include "cybr_motion/retargeter.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace cybr::motion;

namespace {

std::vector<SkeletonJointDesc> buildAPoseHumanoid() {
    std::vector<SkeletonJointDesc> joints;
    auto add = [&](const char* name, int32_t parent, glm::vec3 t) {
        SkeletonJointDesc d{};
        d.name = name;
        d.parentIndex = parent;
        d.bindTranslation = t;
        d.bindRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        d.bindScale = glm::vec3(1.0f);
        joints.push_back(d);
        return static_cast<int32_t>(joints.size() - 1);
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
    return joints;
}

bool hasPauseFlag(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--pause") == 0) return true;
    }
    return false;
}

} // namespace

int main(int argc, char** argv) {
    std::printf("=== CYBR-Motion Example 01: HumanoidRetargeter & 2-Bone Foot-Lock IK ===\n");

    // 1. Bind a standard metric 22-joint A-pose humanoid skeleton
    auto skel = buildAPoseHumanoid();
    HumanoidRetargeter ret;
    ret.bindSkeleton("example_humanoid", skel);
    if (!ret.isBound() || ret.mappedBodyCount() != 19) {
        std::fprintf(stderr, "[FAIL] Expected 19 mapped bodies, got %d\n", ret.mappedBodyCount());
        return 1;
    }
    std::printf("  [1] Bound %zu joints -> %d/19 MuJoCo bodies (hipsLegScale=%.4f)\n",
                skel.size(), ret.mappedBodyCount(), ret.hipsLegScale());

    // 2. Analytical 2-Bone Foot-Lock IK onto a +11 cm raised stair step
    const glm::vec3 hip(0.10f, 0.96f, 0.0f);
    const glm::vec3 knee(0.10f, 0.52f, 0.06f);
    const glm::vec3 ankle(0.10f, 0.085f, 0.0f);
    const glm::vec3 target(0.10f, 0.195f, 0.0f);
    glm::quat qUp, qLo;
    HumanoidRetargeter::solveTwoBoneLimbIK(hip, knee, ankle, target, 1.0f, qUp, qLo);
    const glm::vec3 newKnee  = hip + qUp * (knee - hip);
    const glm::vec3 newAnkle = newKnee + qLo * (ankle - knee);
    const float ikErr = glm::length(newAnkle - target);
    if (ikErr >= 1e-4f || newKnee.z <= hip.z) {
        std::fprintf(stderr, "[FAIL] 2-Bone IK error=%.6f m kneeZ=%.3f m\n", ikErr, newKnee.z);
        return 1;
    }
    std::printf("  [2] 2-Bone Foot-Lock IK (+11 cm step): ankleErr=%.6f m, kneeZ=%.3f m\n", ikErr, newKnee.z);

    // 3. Centimeter-scaled (0.01) FBX/Mixamo Armature root compensation
    std::vector<SkeletonJointDesc> cmSkel;
    SkeletonJointDesc arm{};
    arm.name = "Armature";
    arm.parentIndex = -1;
    arm.bindRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    arm.bindScale = glm::vec3(0.01f);
    cmSkel.push_back(arm);
    for (auto d : skel) {
        d.parentIndex = (d.parentIndex < 0) ? 0 : (d.parentIndex + 1);
        d.bindTranslation *= 100.0f;
        cmSkel.push_back(d);
    }

    HumanoidRetargeter cmRet;
    cmRet.bindSkeleton("example_cm_armature", cmSkel);
    BodyPoseSnapshot snap{};
    snap.valid = true;
    for (int i = 0; i < kNumBodies; ++i) {
        snap.pos[i] = glm::vec3(0.0f, 0.95f, 0.0f);
        snap.rot[i] = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    }
    Telemetry tel{};
    tel.connected = true;
    tel.leftFootGrfN = 370.0f;
    tel.rightFootGrfN = 370.0f;
    tel.totalGrfN = 740.0f;
    MotionCommand cmd{};
    cmd.enableLookAt = true;
    cmd.lookDirWorld = glm::normalize(glm::vec3(0.35f, 0.05f, 0.93f));
    RetargetConfig cfg{};
    RetargetedPose out{};
    if (!cmRet.retarget(snap, tel, cmd, cfg, out, 0.02f) ||
        out.joints[1].localTranslation.y < 70.0f || out.joints[1].localTranslation.y > 130.0f) {
        std::fprintf(stderr, "[FAIL] 0.01-scaled Armature Hips Y mismatch\n");
        return 1;
    }
    std::printf("  [3] 0.01-Scaled Armature Retarget: Hips localY=%.1f cm, %zu output joints\n",
                out.joints[1].localTranslation.y, out.joints.size());
    std::printf("[PASS] ex01_retargeter\n");

    if (hasPauseFlag(argc, argv)) {
        std::printf("\nPress Enter to close...");
        std::getchar();
    }
    return 0;
}
