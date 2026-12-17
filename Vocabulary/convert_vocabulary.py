#!/usr/bin/env python3
"""Convert ORBvoc.txt to the versioned ORB3VOC1 little-endian .bin format."""

import argparse
from pathlib import Path
import struct


HEADER = struct.Struct("<8sIIIII")  # magic, k, L, scoring, weighting, node count
NODE = struct.Struct("<IB32sd")  # parent id, leaf, 32 descriptor bytes, weight


def convert(source, output):
    if source.resolve() == output.resolve():
        raise ValueError("input and output must be different files")
    if output.exists():
        raise FileExistsError("output already exists: {}".format(output))

    temporary = output.with_name(output.name + ".tmp")
    try:
        with source.open("r", encoding="ascii") as src, temporary.open("wb") as dst:
            first = [int(value) for value in src.readline().split()]
            if len(first) != 4:
                raise ValueError("invalid text vocabulary header")
            k, levels, scoring, weighting = first
            if not (2 <= k <= 20 and 1 <= levels <= 10 and
                    0 <= scoring <= 5 and 0 <= weighting <= 3):
                raise ValueError("invalid text vocabulary parameters")
            dst.write(HEADER.pack(b"ORB3VOC1", k, levels, scoring, weighting, 0))
            node_count = 0
            # Match DBoW2's node ordering: word IDs are assigned to leaves in file order.
            children = bytearray(b"\0")
            leaves = bytearray(b"\0")
            for line_number, line in enumerate(src, start=2):
                fields = line.split()
                if len(fields) != 35:
                    raise ValueError("line {}: expected 35 fields, got {}".format(line_number, len(fields)))
                parent = int(fields[0])
                leaf = int(fields[1])
                if parent < 0 or parent > node_count or leaf not in (0, 1):
                    raise ValueError("line {}: invalid parent or leaf flag".format(line_number))
                descriptor_values = [int(value) for value in fields[2:34]]
                if any(value < 0 or value > 255 for value in descriptor_values):
                    raise ValueError("line {}: descriptor byte outside 0..255".format(line_number))
                weight = float(fields[34])
                if not (-float("inf") < weight < float("inf")):
                    raise ValueError("line {}: invalid weight".format(line_number))
                if leaves[parent]:
                    raise ValueError("line {}: parent is a leaf".format(line_number))
                node_count += 1
                if node_count > 2_000_000:
                    raise ValueError("too many nodes")
                children[parent] = 1
                children.append(0)
                leaves.append(leaf)
                dst.write(NODE.pack(parent, leaf, bytes(descriptor_values), weight))
            if not node_count or any(children[i] == leaves[i] for i in range(1, node_count + 1)):
                raise ValueError("inconsistent leaf flags or empty vocabulary")
            dst.seek(0)
            dst.write(HEADER.pack(b"ORB3VOC1", k, levels, scoring, weighting, node_count))
        temporary.replace(output)
    except BaseException:
        temporary.unlink(missing_ok=True)
        raise
    print("Converted {} nodes to {} ({} bytes)".format(node_count, output, output.stat().st_size))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="ORBvoc.txt")
    parser.add_argument("output", type=Path, help="ORBvoc.bin (must not exist)")
    args = parser.parse_args()
    convert(args.source, args.output)