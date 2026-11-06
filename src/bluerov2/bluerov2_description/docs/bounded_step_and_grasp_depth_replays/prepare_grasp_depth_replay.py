"""Change only the pre-transport sphere depth in the validated replay."""
from pathlib import Path

base = Path(__file__).resolve().parent
source = (base / 'run_bounded_step_replay.py').read_text(encoding='utf-8-sig')
changes = {
    "out = base / 'bounded_step_replay_01'": "out = base / 'grasp_depth_replay_01'",
    "    offset = transport['start_offset_m']":
        "    offset = [*transport['start_offset_m'][:2], .185]",
    "    for index, scale in enumerate((1.0, .35, .35, 1.0), 1):\n"
    "        profile = 'full' if scale == 1.0 else 'short'":
        "    for index in (1, 2):\n        scale = 1.0\n        profile = 'nominal_grasp_depth'",
}
for old, new in changes.items():
    if source.count(old) != 1:
        raise RuntimeError(f'Fixture template changed: {old}')
    source = source.replace(old, new)
(base / 'run_grasp_depth_replay.py').write_text(source)
