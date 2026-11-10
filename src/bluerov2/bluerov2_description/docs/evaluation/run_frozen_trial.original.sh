#!/usr/bin/env bash
set -eo pipefail
trial="${1:?trial number required}"
case "$trial" in
    46|47|48) ;;
    *) echo 'Only frozen trials 46, 47 and 48 are configured' >&2; exit 2 ;;
esac
out="$(cd -- "$(dirname -- "$0")" && pwd)"
repo=/home/qx012/underwater_ws_gitlab_snapshot
package="$repo/src/bluerov2/bluerov2_description"
fixture="$package/docs/integrated_trial_45"
install_root="$(cat "$out/clean_simulation_build_path.txt")"
manifest="$out/frozen_batch_46_48_manifest.json"
python3 "$out/freeze_repetition_batch.py" --check --manifest "$manifest" \
    --repo "$repo" --runtime-package /home/qx012/underwater_ws/src/bluerov2/bluerov2_description \
    --fixture "$fixture" --clean-install "$install_root"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/jazzy/setup.bash
source "$install_root/install/setup.bash"
revision="$(git -C "$repo" rev-parse --short HEAD)"
cd "$out"
set +e
python3 "$fixture/run_vehicle_trim_fixture.py" \
    --package "$package" --output-dir "integrated_trial$trial" \
    --ros-domain-id "$((155 + trial))" --partition "physical_frozen_trial$trial" \
    --revision "$revision" --target-world-xyz 1.54 0.05 -1.15 \
    --camera-tilt 0.147 --camera-noise-stddev 0.0 \
    --water-current-xyz 0 0 0 --grasp-correction-gain 0.75 \
    --jaw-open-angle 0.42
status=$?
set -e
if test -d "integrated_trial$trial"; then
    cp "$manifest" "integrated_trial$trial/frozen_batch_manifest.json"
    python3 "$out/freeze_repetition_batch.py" --check --manifest "$manifest" \
        --repo "$repo" --runtime-package /home/qx012/underwater_ws/src/bluerov2/bluerov2_description \
        --fixture "$fixture" --clean-install "$install_root" \
        > "integrated_trial$trial/frozen_inputs_postrun_check.log"
fi
exit "$status"
