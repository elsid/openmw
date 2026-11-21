#!/usr/bin/env python3
# /// script
# requires-python = ">=3.9"
# dependencies = [
#     "click",
# ]
# ///

import json
import os
import platform
import shutil
import statistics
import sys
import time

import click

O_BINARY = getattr(os, "O_BINARY", 0)

# new_file: a save into a new slot. overwrite: truncating an existing save. replace: writing a temporary file and
# renaming it over an existing save.
LAYOUTS = ("new_file", "overwrite", "replace")
PHASES = ("open", "write", "fsync", "close", "rename", "total", "flush")


def write_all(fd, data, chunk_size):
    view = memoryview(data)
    for offset in range(0, len(view), chunk_size):
        part = view[offset : offset + chunk_size]
        while part:
            part = part[os.write(fd, part) :]


def flush_to_device(path):
    fd = os.open(path, os.O_RDWR | O_BINARY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def measure(directory, layout, fsync, data, chunk_size, index):
    final = os.path.join(directory, f"{layout}.omwsave")
    if layout == "new_file":
        final = os.path.join(directory, f"{layout}_{index}.omwsave")
    target = final + ".tmp" if layout == "replace" else final
    start = time.perf_counter_ns()
    fd = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | O_BINARY, 0o644)
    opened = time.perf_counter_ns()
    write_all(fd, data, chunk_size)
    written = time.perf_counter_ns()
    if fsync:
        os.fsync(fd)
    synced = time.perf_counter_ns()
    os.close(fd)
    closed = time.perf_counter_ns()
    if layout == "replace":
        os.replace(target, final)
    renamed = time.perf_counter_ns()
    # Untimed by the phases above: waits for the data to reach the device, so the next sample starts without
    # writeback of this one in flight, and shows how fast the device itself is.
    flush_to_device(final)
    flushed = time.perf_counter_ns()
    if layout == "new_file":
        os.remove(final)
    return {
        "open": opened - start,
        "write": written - opened,
        "fsync": synced - written,
        "close": closed - synced,
        "rename": renamed - closed,
        "total": renamed - start,
        "flush": flushed - renamed,
    }


def remove_probe_files(directory):
    for name in os.listdir(directory):
        if name.endswith((".omwsave", ".omwsave.tmp")):
            os.remove(os.path.join(directory, name))


def parse_targets(values):
    targets = []
    for value in values:
        label, separator, path = value.partition("=")
        if not separator or not label or not path:
            raise click.BadParameter(f"expected LABEL=PATH, got {value!r}", param_hint="--target")
        targets.append((label, os.path.abspath(path)))
    return targets


def format_ms(values):
    if not values:
        return "-"
    return f"{statistics.median(values) / 1e6:.2f}/{max(values) / 1e6:.2f}"


def print_table(results):
    columns = ("target", "MiB", "chunk KiB", "layout", "fsync", "n", *PHASES, "MB/s")
    rows = []
    for result in results:
        samples = [v for v in result["samples"] if "error" not in v]
        row = [result["target"], str(result["size_mib"]), str(result["chunk_kib"]), result["layout"]]
        row += ["yes" if result["fsync"] else "no", f"{len(samples)}/{len(result['samples'])}"]
        row += [format_ms([v[phase] for v in samples]) for phase in PHASES]
        if samples:
            total = statistics.median(v["total"] for v in samples)
            row.append(f"{result['size_mib'] * 1024 * 1024 / total * 1e3:.0f}")
        else:
            row.append("-")
        rows.append(row)
    widths = [max(len(column), *(len(row[i]) for row in rows)) for i, column in enumerate(columns)]
    print("Phases are median/max ms; MB/s is size over the median total (open to rename, flush excluded).")
    print("  ".join(column.ljust(width) for column, width in zip(columns, widths)))
    for row in rows:
        print("  ".join(value.ljust(width) for value, width in zip(row, widths)))
    for result in results:
        for sample in result["samples"]:
            if "error" in sample:
                print(f"{result['target']} {result['layout']}: {sample['error']}", file=sys.stderr)


@click.command()
@click.option("--target", "target_values", multiple=True, required=True, help="LABEL=DIRECTORY to write into.")
@click.option("--size_mib", multiple=True, type=int, default=(16, 64), show_default=True)
@click.option("--chunk_kib", multiple=True, type=int, default=(8, 256), show_default=True)
@click.option("--repeats", type=int, default=5, show_default=True)
@click.option("--label", default="", help="Describes the run in the JSON output, e.g. the antivirus state.")
@click.option("--json", "json_path", type=click.Path(dir_okay=False), help="Write every sample into this file.")
def main(target_values, size_mib, chunk_kib, repeats, label, json_path):
    targets = parse_targets(target_values)
    skipped = []
    configs = []
    for target_label, directory in targets:
        os.makedirs(directory, exist_ok=True)
        free = shutil.disk_usage(directory).free
        for size in size_mib:
            # A replace keeps the old file and the temporary one at the same time, leave room for one more.
            if free < 3 * size * 1024 * 1024:
                skipped.append({"target": target_label, "size_mib": size, "free_bytes": free})
                print(f"Skip {size} MiB in {target_label} ({directory}): {free} bytes free", file=sys.stderr)
                continue
            for chunk in chunk_kib:
                for layout in LAYOUTS:
                    for fsync in (False, True):
                        configs.append(
                            {
                                "target": target_label,
                                "path": directory,
                                "size_mib": size,
                                "chunk_kib": chunk,
                                "layout": layout,
                                "fsync": fsync,
                                "samples": [],
                            }
                        )
    data = {size: os.urandom(size * 1024 * 1024) for size in size_mib}
    # The first pass leaves an existing file for overwrite and replace and is not recorded. Later passes alternate the
    # order so a drift of the machine during the run does not favour the configurations that come first.
    for index in range(repeats + 1):
        order = configs if index % 2 == 0 else list(reversed(configs))
        for config in order:
            try:
                sample = measure(
                    directory=config["path"],
                    layout=config["layout"],
                    fsync=config["fsync"],
                    data=data[config["size_mib"]],
                    chunk_size=config["chunk_kib"] * 1024,
                    index=index,
                )
            except OSError as e:
                sample = {"error": f"{type(e).__name__}: {e}"}
            if index > 0:
                config["samples"].append(sample)
    for _, directory in targets:
        remove_probe_files(directory)
    print_table(configs)
    if json_path is not None:
        with open(json_path, "w", encoding="utf-8") as stream:
            json.dump(
                {
                    "label": label,
                    "platform": platform.platform(),
                    "python": sys.version,
                    "cpu_count": os.cpu_count(),
                    "time": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                    "skipped": skipped,
                    "results": configs,
                },
                stream,
                indent=1,
            )


if __name__ == "__main__":
    main()
