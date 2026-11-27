"""Save deployment identities in ~/.openflex and copy them into package parameters.

Navigation (openflex_rtabmap) reads ~/.openflex directly at launch. Every other
system keeps its own parameter file inside its package; after ~/.openflex is
saved, the SN/IP values there are overwritten in place. Installed packages hold
copies of those files, so the workspace must be rebuilt afterwards.
"""

import argparse
import ipaddress
import json
import os
from pathlib import Path
import re
import tempfile

import yaml


CAMERA_ROLES = ('right_wrist', 'left_wrist', 'head', 'base')
DEFAULT_WORKSPACE_SRC = Path(__file__).resolve().parent.parent

# Package parameter files that receive deployment values. Paths are relative to
# the workspace src/; a missing file means that module is not installed here.
CAMERA_PACKAGE_TARGETS = (
    # Head D435i and both wrist D405 (head/wrist VR streaming launches).
    'openflex_head/openarmx_head_visio_h264/config/camera_serials.yaml',
    # Chassis D435 for swerve_bringup d435.launch.py and swerve_navigation mapping.
    'openflex_chassis/system_bringup_layer/swerve_bringup/config/camera_serials.yaml',
    'openflex_chassis/navigation_layer/swerve_navigation/config/camera_serials.yaml',
    # VLA / LeRobot camera inventories (the targets of the earlier sync).
    'openflex_vla/config/cameras/cameras_config.yaml',
    'openflex_vla/config/cameras/cameras_config_30fps.yaml',
)
LIDAR_PACKAGE_TARGETS = (
    'openflex_chassis/hardware_sensor_layer/livox_ros_driver2/config/MID360_config.json',
)
LIVOX_HOST_IP_KEYS = ('cmd_data_ip', 'push_msg_ip', 'point_data_ip', 'imu_data_ip', 'log_data_ip')


def read_config(path):
    try:
        data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'Cannot read {path}: {error}') from error
    if not isinstance(data, dict):
        raise ValueError(f'{path} must contain a YAML mapping')
    return data


def _mapping(parent, key):
    value = parent.setdefault(key, {})
    if not isinstance(value, dict):
        raise ValueError(f'{key} must be a YAML mapping')
    return value


def _serial(value):
    value = str(value or '').strip()
    if value and not re.fullmatch(r'[A-Za-z0-9]+', value):
        raise ValueError(f'Invalid SN: {value!r}')
    return value


def _replace_text(path, text):
    """Replace a file only after serialization succeeded; no backup files."""
    path = Path(path).resolve()
    fd, temporary = tempfile.mkstemp(prefix=f'.{path.name}.', dir=path.parent)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            stream.write(text)
        os.chmod(temporary, path.stat().st_mode & 0o777)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def _save(path, document, dry_run=False):
    if dry_run:
        print(f'Would save {path}:')
        print(yaml.safe_dump(document, allow_unicode=True, sort_keys=False), end='')
        return
    _replace_text(path, yaml.safe_dump(document, allow_unicode=True, sort_keys=False))
    print(f'Saved {Path(path).resolve()}')


def _targets(workspace_src, relative_paths):
    for relative in relative_paths:
        path = Path(workspace_src) / relative
        if path.is_file():
            yield path
        else:
            print(f'Skip {relative}: module not present in this workspace')


def _indent(line):
    return len(line) - len(line.lstrip())


def _replace_yaml_serials(text, updates, path):
    """Rewrite only cameras.<role>.serial_no lines; comments and layout are kept."""
    lines = text.splitlines(keepends=True)
    cameras_at = next((i for i, line in enumerate(lines)
                       if re.fullmatch(r'cameras:\s*(#.*)?', line.strip())), None)
    if cameras_at is None:
        raise ValueError(f'{path} has no cameras mapping')
    cameras_indent = _indent(lines[cameras_at])

    def block(start, parent_indent):
        end = start + 1
        while end < len(lines):
            stripped = lines[end].strip()
            if stripped and not stripped.startswith('#') and _indent(lines[end]) <= parent_indent:
                break
            end += 1
        return range(start + 1, end)

    for role, serial in updates.items():
        role_at = next((i for i in block(cameras_at, cameras_indent)
                        if re.fullmatch(rf'{re.escape(role)}:\s*(#.*)?', lines[i].strip())
                        and _indent(lines[i]) > cameras_indent), None)
        if role_at is None:
            raise ValueError(f'{path} has no cameras.{role}')
        role_indent = _indent(lines[role_at])
        for i in block(role_at, role_indent):
            match = re.match(r'^(\s*serial_no:\s*)([\'"]?)[^\'"#\s]*\2(\s*(#.*)?)(\r?\n?)$', lines[i])
            if match and _indent(lines[i]) > role_indent:
                quote = match.group(2) or "'"
                lines[i] = f'{match.group(1)}{quote}{serial}{quote}{match.group(3)}{match.group(5)}'
                break
        else:
            raise ValueError(f'{path} has no cameras.{role}.serial_no')
    return ''.join(lines)


def apply_cameras_to_packages(config_path, workspace_src=DEFAULT_WORKSPACE_SRC, *, dry_run=False):
    """Overwrite cameras.<role>.serial_no already present in package files.

    Only roles a package already lists are touched, and an empty deployment SN
    leaves the package value alone. Only the serial_no lines change, so the
    rest of each file (comments, topics, resolutions) is kept byte for byte.
    Returns the files that changed.
    """
    cameras = read_config(config_path).get('cameras') or {}
    changed = []
    for path in _targets(workspace_src, CAMERA_PACKAGE_TARGETS):
        document = read_config(path)
        package_cameras = document.get('cameras')
        if not isinstance(package_cameras, dict):
            raise ValueError(f'{path} must contain a cameras mapping')
        updates = {}
        for role, camera in package_cameras.items():
            if not isinstance(camera, dict) or not isinstance(cameras.get(role), dict):
                continue
            serial = _serial(cameras[role].get('serial_no'))
            if serial and str(camera.get('serial_no', '')) != serial:
                updates[role] = serial
        if not updates:
            print(f'Unchanged {path}')
            continue
        text = _replace_yaml_serials(path.read_text(encoding='utf-8'), updates, path)
        expected = yaml.safe_load(path.read_text(encoding='utf-8'))
        for role, serial in updates.items():
            expected['cameras'][role]['serial_no'] = serial
        if yaml.safe_load(text) != expected:
            raise ValueError(f'Refusing to write {path}: the edit changed more than serial_no')
        _write_package_file(path, text, updates, dry_run)
        changed.append(path)
    return changed


def apply_lidar_to_packages(config_path, workspace_src=DEFAULT_WORKSPACE_SRC, *, dry_run=False):
    """Overwrite host/device IPs in each package's Livox MID-360 JSON."""
    data = read_config(config_path)
    host_ip = _ip((data.get('host_network') or {}).get('ip'))
    device_ip = _ip(((data.get('lidars') or {}).get('mid360') or {}).get('device_ip'))
    if host_ip == device_ip:
        raise ValueError('Host and lidar IPs must be different')
    changed = []
    for path in _targets(workspace_src, LIDAR_PACKAGE_TARGETS):
        try:
            document = json.loads(path.read_text(encoding='utf-8'))
        except (OSError, ValueError) as error:
            raise ValueError(f'Cannot read {path}: {error}') from error
        section = document.get('Mid360s') or document.get('MID360') if isinstance(document, dict) else None
        host_info = section.get('host_net_info') if isinstance(section, dict) else None
        lidars = document.get('lidar_configs') if isinstance(document, dict) else None
        if not isinstance(host_info, dict) or not isinstance(lidars, list) or len(lidars) != 1 \
                or not isinstance(lidars[0], dict):
            raise ValueError(f'{path} must define MID-360 host_net_info and exactly one lidar_configs entry')
        updates = {}
        for key in LIVOX_HOST_IP_KEYS:
            # An empty log_data_ip keeps device logging disabled.
            if host_info.get(key) and host_info[key] != host_ip:
                updates[f'host_net_info.{key}'] = host_ip
                host_info[key] = host_ip
        if lidars[0].get('ip') != device_ip:
            updates['lidar_configs[0].ip'] = device_ip
            lidars[0]['ip'] = device_ip
        if not updates:
            print(f'Unchanged {path}')
            continue
        _write_package_file(path, json.dumps(document, indent=2) + '\n', updates, dry_run)
        changed.append(path)
    return changed


def _write_package_file(path, text, updates, dry_run):
    summary = ', '.join(f'{key}={value}' for key, value in updates.items())
    if dry_run:
        print(f'Would overwrite {path}: {summary}')
        return
    _replace_text(path, text)
    print(f'Overwrote {path}: {summary}')


def save_cameras(path, serials, *, dry_run=False):
    if len(serials) != len(CAMERA_ROLES):
        raise ValueError('Expected right_wrist, left_wrist, head, base serials')
    data = read_config(path)
    cameras = _mapping(data, 'cameras')
    seen = {}
    for role, requested in zip(CAMERA_ROLES, serials):
        camera = _mapping(cameras, role)
        serial = _serial(requested) or _serial(camera.get('serial_no'))
        if serial and serial in seen:
            raise ValueError(f'Duplicate camera SN: {role} and {seen[serial]}')
        if serial:
            seen[serial] = role
        camera['serial_no'] = serial
    _save(path, data, dry_run)


def _ip(value):
    try:
        ip = ipaddress.IPv4Address(str(value).strip())
    except ipaddress.AddressValueError as error:
        raise ValueError(f'Invalid IPv4 address: {value!r}') from error
    if ip.is_unspecified or ip.is_multicast or str(ip) == '255.255.255.255':
        raise ValueError(f'Invalid unicast IPv4 address: {value!r}')
    return str(ip)


def save_lidar(path, host_last, lidar_sn, *, dry_run=False):
    data = read_config(path)
    host = _mapping(data, 'host_network')
    lidar = _mapping(_mapping(data, 'lidars'), 'mid360')
    host_last, lidar_sn = host_last.strip(), lidar_sn.strip()
    if host_last:
        if not re.fullmatch(r'[0-9]{1,3}', host_last) or not 1 <= int(host_last) <= 254:
            raise ValueError('Host IP suffix must be between 1 and 254')
        host['ip'] = f'192.168.1.{int(host_last)}'
    if lidar_sn:
        if re.fullmatch(r'[0-9]{1,2}', lidar_sn):
            suffix = int(lidar_sn)
            # A suffix alone does not identify the full device serial.
            existing = _serial(lidar.get('serial_no'))
            if existing and (not existing[-2:].isdigit() or int(existing[-2:]) != suffix):
                lidar.pop('serial_no', None)
        else:
            serial = _serial(lidar_sn)
            if len(serial) <= 2 or not serial[-2:].isdigit():
                raise ValueError('Enter the full MID-360 SN ending in two digits, or its last two digits')
            suffix = int(serial[-2:])
            lidar['serial_no'] = serial
        lidar['device_ip'] = f'192.168.1.{100 + suffix}'
    host['ip'] = _ip(host.get('ip'))
    lidar['device_ip'] = _ip(lidar.get('device_ip'))
    if host['ip'] == lidar['device_ip']:
        raise ValueError('Host and lidar IPs must be different')
    _save(path, data, dry_run)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('device', choices=('camera', 'lidar'))
    parser.add_argument('--config-dir', type=Path, default=Path.home() / '.openflex')
    parser.add_argument('--workspace-src', type=Path, default=DEFAULT_WORKSPACE_SRC,
                        help='Workspace src/ whose package parameter files receive the values')
    parser.add_argument('--show', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--serials', nargs=4, default=[''] * 4)
    parser.add_argument('--host-last', default='')
    parser.add_argument('--lidar-sn', default='')
    args = parser.parse_args()
    path = args.config_dir.expanduser() / (
        'cameras_config.yaml' if args.device == 'camera' else 'lidar_config.yaml')
    try:
        if args.show:
            print(f'{path}:')
            print(yaml.safe_dump(read_config(path), allow_unicode=True, sort_keys=False), end='')
        elif args.device == 'camera':
            save_cameras(path, args.serials, dry_run=args.dry_run)
            if not args.dry_run:
                apply_cameras_to_packages(path, args.workspace_src)
        else:
            save_lidar(path, args.host_last, args.lidar_sn, dry_run=args.dry_run)
            if not args.dry_run:
                apply_lidar_to_packages(path, args.workspace_src)
    except (ValueError, OSError) as error:
        parser.exit(1, f'ERROR: {error}\n')


if __name__ == '__main__':
    main()
