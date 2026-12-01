"""Static, password-free configuration for the distributed HIL boards."""

HOST_IP = "192.168.1.100"
ROS_MASTER_URI = "http://%s:11311" % HOST_IP

BOARD_CONFIG = {
    # The two NVIDIA boards at .105/.106 replace the two underpowered
    # RK3568 boards for UAV1/UAV2.  UAV3/UAV4 remain on .103/.104.
    "192.168.1.105": {
        "uav_id": 0,
        "uav_name": "UAV1",
        "username": "nvidia",
        "board_type": "NVIDIA",
        "namespace": "/plane_0",
    },
    "192.168.1.106": {
        "uav_id": 1,
        "uav_name": "UAV2",
        "username": "nvidia",
        "board_type": "NVIDIA",
        "namespace": "/plane_1",
    },
    "192.168.1.103": {
        "uav_id": 2,
        "uav_name": "UAV3",
        "username": "nvidia",
        "board_type": "NVIDIA",
        "namespace": "/plane_2",
    },
    "192.168.1.104": {
        "uav_id": 3,
        "uav_name": "UAV4",
        "username": "nvidia",
        "board_type": "NVIDIA",
        "namespace": "/plane_3",
    },
}

UNASSIGNED_IPS = frozenset(("192.168.1.101", "192.168.1.102"))


def board_for_ip(ip_address):
    """Return a defensive copy of the assignment for *ip_address*."""
    config = BOARD_CONFIG.get(str(ip_address))
    return dict(config) if config is not None else None


def board_for_uav(uav_id):
    """Return ``(ip, config)`` for a zero-based UAV id."""
    requested = int(uav_id)
    for ip_address, config in BOARD_CONFIG.items():
        if config["uav_id"] == requested:
            return ip_address, dict(config)
    return None


def validate_uav_id(uav_id):
    requested = int(uav_id)
    if requested < 0 or requested >= len(BOARD_CONFIG):
        raise ValueError("uav_id must be in [0, 3], got %s" % uav_id)
    return requested
