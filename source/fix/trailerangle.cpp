#define LOGGER "trailerangle"

#include "fix/trailerangle.hpp"

#include <array>
#include <cstdint>

#include "config.hpp"
#include "ext/logger.hpp"
#include "routines.hpp"

namespace kraken::fix::trailerangle {
    namespace {
        struct FloatPatch {
            uintptr_t address;
            uint32_t expected;
            bool negative;
        };

        // Vehicle::_AttachExistingTrailer configures the LP_TRAIL universal joint with
        // +/-45-degree stops on both axes. Replace those limits from the user config.
        constexpr std::array<FloatPatch, 4> kTrailerStopPatches{{
            {0x005D7F65, 0xBF490FDB, true},  // axis 1 low stop
            {0x005D7F77, 0x3F490FDB, false}, // axis 1 high stop
            {0x005D7F8C, 0xBF490FDB, true},  // axis 2 low stop
            {0x005D7FA1, 0x3F490FDB, false}, // axis 2 high stop
        }};
    }

    void Apply() {
        for (const FloatPatch& patch : kTrailerStopPatches) {
            if (*reinterpret_cast<const uint32_t*>(patch.address) != patch.expected) {
                LOG_ERROR("Trailer joint limit patch skipped: unexpected code at 0x%08X",
                          static_cast<uint32_t>(patch.address));
                return;
            }
        }

        constexpr float kDegreesToRadians = 0.017453292519943295f;
        const kraken::Config& config = kraken::Config::Instance();
        const float angleDegrees = config.trailer_max_articulation_angle.value;
        const float angleRadians = angleDegrees * kDegreesToRadians;

        for (const FloatPatch& patch : kTrailerStopPatches) {
            kraken::routines::OverrideValue(
                reinterpret_cast<void*>(patch.address), patch.negative ? -angleRadians : angleRadians);
        }

        LOG_INFO("Trailer LP_TRAIL articulation limits set to +/-%.1f degrees",
                 angleDegrees);
    }
}
