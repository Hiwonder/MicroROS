# Use the standard library json only.
# ujson escapes '/' as '\/', which breaks some mobile rosbridge clients.
import json  # noqa: F401

import bson

try:
    _ = bson.BSON
except AttributeError as exc:
    msg = (
        "BSON installation does not support all necessary features. "
        "Please use the MongoDB BSON implementation. "
        "See: https://github.com/RobotWebTools/rosbridge_suite/issues/198"
    )
    raise Exception(msg) from exc
