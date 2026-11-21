#!/bin/bash

# Describes the storage a Linux CI job writes to and measures how long writing a save-sized file takes there.
#
# Environment:
#   STORAGE_PROBE_OUTPUT     output directory (default: storage_probe_output)
#   STORAGE_PROBE_WORKSPACE  the job's checkout (default: the current directory)
#   STORAGE_PROBE_ARGS       extra arguments for scripts/storage_probe.py

set -uo pipefail

OUTPUT="$(realpath -m "${STORAGE_PROBE_OUTPUT:-storage_probe_output}")"
WORKSPACE="${STORAGE_PROBE_WORKSPACE:-$(pwd)}"
mkdir -p "${OUTPUT}"

section() {
    printf '\n===== %s\n' "$*"
}

show() {
    section "$*"
    "$@" 2>&1 || true
}

inventory() {
    show uname -a
    show cat /etc/os-release
    show id
    show nproc
    show lscpu
    show free -m
    show df -hT
    show lsblk -o NAME,MAJ:MIN,MODEL,VENDOR,TRAN,ROTA,DISC-GRAN,SIZE,TYPE,FSTYPE,MOUNTPOINTS
    show cat /proc/mounts
    for device in /sys/block/*; do
        section "${device}"
        for attribute in device/vendor device/model queue/rotational queue/scheduler queue/write_cache \
            queue/wbt_lat_usec queue/max_sectors_kb queue/nr_requests; do
            if [[ -r "${device}/${attribute}" ]]; then
                printf '%s: %s\n' "${attribute}" "$(cat "${device}/${attribute}")"
            fi
        done
    done
    show sysctl vm.dirty_ratio vm.dirty_background_ratio vm.dirty_bytes vm.dirty_background_bytes \
        vm.dirty_expire_centisecs vm.dirty_writeback_centisecs
    show cat /proc/self/cgroup
    for file in memory.max memory.high memory.current io.max io.weight; do
        if [[ -r "/sys/fs/cgroup/${file}" ]]; then
            printf '%s: %s\n' "/sys/fs/cgroup/${file}" "$(cat "/sys/fs/cgroup/${file}")"
        fi
    done
    show cat /proc/pressure/io
    show cat /proc/pressure/memory
    if command -v curl > /dev/null; then
        # Either is unreachable on the other provider or when the runner blocks the metadata server.
        show curl -sS --max-time 3 -H 'Metadata-Flavor: Google' \
            'http://169.254.169.254/computeMetadata/v1/instance/?recursive=true&alt=json'
        show curl -sS --max-time 3 -H 'Metadata: true' \
            'http://169.254.169.254/metadata/instance?api-version=2021-02-01'
    fi
    show env
}

# Prints the directory to write into under the given root, empty when the job cannot write there.
probe_dir() {
    local dir="$1/storage_probe"
    if mkdir -p "${dir}" 2> /dev/null && [[ -w "${dir}" ]]; then
        echo "${dir}"
    elif command -v sudo > /dev/null && sudo -n mkdir -p "${dir}" 2> /dev/null \
        && sudo -n chown "$(id -u):$(id -g)" "${dir}"; then
        echo "${dir}"
    fi
}

inventory > "${OUTPUT}/inventory.log"
cat "${OUTPUT}/inventory.log"

TARGETS=()
declare -A SEEN=()
add_target() {
    local label="$1" root="$2"
    if [[ -z "${root}" || ! -d "${root}" || -n "${SEEN[${root}]:-}" ]]; then
        return
    fi
    SEEN[${root}]=1
    local dir
    dir="$(probe_dir "${root}")"
    if [[ -n "${dir}" ]]; then
        TARGETS+=(--target "${label}=${dir}")
        section "target ${label}: ${dir}"
        findmnt -T "${dir}" 2>&1 || true
        df -hT "${dir}" 2>&1 || true
    fi
}

add_target workspace "${WORKSPACE}"
add_target runner_temp "${RUNNER_TEMP:-}"
add_target tmp /tmp
add_target dev_shm /dev/shm
add_target mnt /mnt

section 'diskstats before'
cat /proc/diskstats > "${OUTPUT}/diskstats_before.txt"
cat "${OUTPUT}/diskstats_before.txt"

# shellcheck disable=SC2086
python3 scripts/storage_probe.py "${TARGETS[@]}" --label "$(uname -s)" --json "${OUTPUT}/storage_probe.json" \
    ${STORAGE_PROBE_ARGS:-}
STATUS=$?

section 'diskstats after'
cat /proc/diskstats > "${OUTPUT}/diskstats_after.txt"
cat "${OUTPUT}/diskstats_after.txt"

for target in "${TARGETS[@]}"; do
    if [[ "${target}" == *=* ]]; then
        rm -rf "${target#*=}"
    fi
done

exit "${STATUS}"
