import glob
import os
import sys

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory


# Map files tried for a track name, in order: our Cartographer map first, then the original F1TENTH map
SLAM_MAP = 'cartographer_map.yaml'
MAP_NAMES = (SLAM_MAP, 'map.yaml')


# Return the arcsf1tenth_tracks folder in the source tree, or the installed one as a fallback.
def tracks_dir():
    try:
        prefix = get_package_prefix('arcsf1tenth_tracks')
    except PackageNotFoundError:
        sys.exit('arcsf1tenth_tracks not found: build it and source install/setup.bash')
    source = os.path.join(os.path.dirname(os.path.dirname(prefix)), 'src', 'arcsf1tenth_tracks')
    if os.path.isdir(source):
        return source
    share = get_package_share_directory('arcsf1tenth_tracks')
    print(f'warning: source tree not found, using installed tracks in {share}', file=sys.stderr)
    return share


# Return (map_yaml, default start pose [x, y, yaw]) from a map path or a track name.
def resolve_map(arg):
    if os.path.isfile(arg):
        return arg, None

    name = os.path.basename(arg)
    name = name[:-len('.yaml')] if name.endswith('.yaml') else name
    root = tracks_dir()
    matches = glob.glob(os.path.join(root, '*', name, 'track.yaml'))
    if not matches:
        available = sorted(os.path.basename(os.path.dirname(p)) for p in glob.glob(os.path.join(root, '*', '*', 'track.yaml')))
        sys.exit(f"'{arg}' is neither a map file nor a track. Tracks: {', '.join(available)}")

    track_dir = os.path.dirname(matches[0])
    # Simulation map first, then the one built on the real car (maps/real)
    for kind in ('sim', 'real'):
        for map_name in MAP_NAMES:
            map_yaml = os.path.join(track_dir, 'maps', kind, map_name)
            if os.path.isfile(map_yaml):
                break
        else:
            continue
        break
    else:
        sys.exit(f"Track '{name}' has no {' or '.join(MAP_NAMES)} in {track_dir}/maps/sim or maps/real")

    if map_name == SLAM_MAP:
        start = [0.0, 0.0, 0.0]
    else:
        with open(matches[0]) as f:
            pose = yaml.safe_load(f)['start_pose']
        start = [float(pose['x']), float(pose['y']), float(pose['yaw'])]
    print(f'track {name}: {map_yaml} (start {start[0]:g} {start[1]:g} {start[2]:g})')
    return map_yaml, start
