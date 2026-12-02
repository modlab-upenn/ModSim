// Private, source-only bridge compiled explicitly against the owning Kit SDK.
#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

#include <carb/ClientUtils.h>
#include <carb/Framework.h>

// IPhysx contains USD-path signatures but does not declare their types. This
// bridge only calls getPhysXPtrFast(ObjectId): no USD object is constructed,
// passed, returned, or linked. An incomplete private namespace suffices for
// those unused declarations without introducing a second USD SDK/runtime.
#define PXR_NS modsim_unused_usd
namespace PXR_NS { class SdfPath; }
#include <omni/physx/IPhysx.h>
#undef PXR_NS

#include <PxConstraint.h>
#include <extensions/PxJoint.h>
#include <foundation/PxPhysicsVersion.h>

CARB_GLOBALS("modsim.native_joint_wrench")

static_assert(PX_PHYSICS_VERSION_MAJOR == 5 && PX_PHYSICS_VERSION_MINOR == 9 &&
              PX_PHYSICS_VERSION_BUGFIX == 2, "Build with the matching PhysX 5.9.2 SDK");

extern "C" __attribute__((visibility("default")))
const char* modsim_joint_wrench_build_id() noexcept
{
    return "modsim-joint-wrench-1;isaacsim-6.2;omni-physx-110.4.4;physx-5.9.2";
}

extern "C" __attribute__((visibility("default")))
int modsim_joint_object_type() noexcept
{
    return static_cast<int>(omni::physx::ePTJoint);
}

// Return 1 for a measured constraint, 0 for a missing native object/constraint,
// or a negative value for an unavailable framework/interface or invalid input.
// Caller must own the application thread and have completed fetch_results().
extern "C" __attribute__((visibility("default")))
int modsim_read_joint_wrench(std::uint64_t objectId, float* output) noexcept
{
    if (!output)
        return -3;
    if (!carb::isFrameworkValid())
        return -1;
    carb::Framework* framework = carb::acquireFramework("modsim.native_joint_wrench");
    if (!framework)
        return -1;
    auto* interface = framework->tryAcquireInterface<omni::physx::IPhysx>();
    if (!interface)
        return -2;
    auto* native = static_cast<physx::PxJoint*>(interface->getPhysXPtrFast(
        static_cast<omni::physx::usdparser::ObjectId>(objectId)));
    int result = 0;
    if (native)
    {
        physx::PxConstraint* constraint = native->getConstraint();
        if (constraint)
        {
            physx::PxVec3 force(0.0f), torque(0.0f);
            constraint->getForce(force, torque);
            const float values[] = {force.x, force.y, force.z, torque.x, torque.y, torque.z};
            result = 1;
            for (int index = 0; index != 6; ++index)
            {
                if (!std::isfinite(values[index]))
                    result = -4;
                output[index] = values[index];
            }
        }
    }
    framework->releaseInterface(interface);
    return result;
}
