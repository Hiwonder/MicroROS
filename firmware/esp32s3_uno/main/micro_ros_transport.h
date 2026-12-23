#pragma once

#include <stdint.h>

enum class MicroRosTransportMode : uint8_t {
    WIFI = 0,
    USB_CDC = 1,
};

const char *micro_ros_transport_mode_name(MicroRosTransportMode mode);

bool configure_micro_ros_transport(MicroRosTransportMode mode,
                                        const char *agent_ip,
                                        uint16_t agent_port);
