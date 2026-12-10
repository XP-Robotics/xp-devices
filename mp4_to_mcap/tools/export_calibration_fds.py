#!/usr/bin/env python3
"""Regenerate schemas/foxglove_CameraCalibration.fds from the installed package.

    python3 tools/export_calibration_fds.py

The other descriptor sets in schemas/ were lifted from a reference recording.
This one has no such source, so it is exported from foxglove_schemas_protobuf
instead. Dependencies are written first, which is the ordering xphi_schemas.py
relies on when it walks the set into a private pool.
"""
import os
from google.protobuf import descriptor_pb2
from foxglove_schemas_protobuf.CameraCalibration_pb2 import CameraCalibration

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                   "schemas", "foxglove_CameraCalibration.fds")

fds = descriptor_pb2.FileDescriptorSet()
seen = set()


def add(fd):
    if fd.name in seen:
        return
    for dep in fd.dependencies:
        add(dep)
    seen.add(fd.name)
    fd.CopyToProto(fds.file.add())


add(CameraCalibration.DESCRIPTOR.file)
data = fds.SerializeToString()
with open(OUT, "wb") as fh:
    fh.write(data)
print(f"wrote {os.path.normpath(OUT)}  ({len(data)} bytes)")
print("files:", ", ".join(f.name for f in fds.file))
print("fields:", ", ".join(f.name for f in CameraCalibration.DESCRIPTOR.fields))
