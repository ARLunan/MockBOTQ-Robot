"""Helpers shared by base.launch.py and robot.launch.py."""
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import LogInfo
from launch.substitutions import LaunchConfiguration


def installed(package):
    try:
        get_package_share_directory(package)
        return True
    except PackageNotFoundError:
        return False


def switch_on(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def wanted(context, switch, packages, log, launch_file):
    """True if the switch is on and every package is installed; otherwise say why in `log`."""
    if not switch_on(context, switch):
        return False
    missing = [p for p in packages if not installed(p)]
    for p in missing:
        log.append(LogInfo(msg=f'[{launch_file}] {switch}: package {p} not found, skipping'))
    return not missing
