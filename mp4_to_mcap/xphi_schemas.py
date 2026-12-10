#!/usr/bin/env python3
"""Protobuf schemas for the XP Robotics mcap topics.

The FileDescriptorSet blobs in `schemas/` were lifted verbatim out of an
official xphi-ego-dataset recording, so the schemas written here are
byte-identical to the ones that dataset uses. Nothing is compiled at build
time and `protoc` is not needed -- the descriptors are loaded into a private
pool and message classes are built from them at run time.
"""

import os

from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

SCHEMA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "schemas")

# message name -> file holding its FileDescriptorSet
#
# foxglove.CameraCalibration was not in the reference recording, so its
# descriptor set is generated from the installed foxglove_schemas_protobuf
# package by tools/export_calibration_fds.py rather than lifted from a file.
# It is the schema Foxglove's Image panel reads to undistort and to pair a
# calibration with an image by frame_id.
FILES = {
    "xphi.Imu": "xphi_Imu.fds",
    "xphi.AudioData": "xphi_AudioData.fds",
    "foxglove.CompressedVideo": "foxglove_CompressedVideo.fds",
    "foxglove.CameraCalibration": "foxglove_CameraCalibration.fds",
}


class Schemas:
    """Loads the descriptor sets and hands out message classes + raw bytes."""

    def __init__(self, schema_dir=SCHEMA_DIR):
        self.pool = descriptor_pool.DescriptorPool()
        self.raw = {}
        added = set()
        for name, fname in FILES.items():
            path = os.path.join(schema_dir, fname)
            with open(path, "rb") as fh:
                data = fh.read()
            self.raw[name] = data
            fds = descriptor_pb2.FileDescriptorSet.FromString(data)
            # the set is stored dependency-first, so a plain walk resolves
            for fd in fds.file:
                if fd.name in added:
                    continue          # shared dep (e.g. timestamp.proto)
                self.pool.Add(fd)
                added.add(fd.name)

    def cls(self, name):
        """Message class for a fully-qualified protobuf message name."""
        return message_factory.GetMessageClass(self.pool.FindMessageTypeByName(name))

    def data(self, name):
        """The exact FileDescriptorSet bytes to register as an mcap schema."""
        return self.raw[name]
