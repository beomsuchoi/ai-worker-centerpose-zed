"""Conservative fully-qualified ROS service names, independent of ROS imports."""
import re

KINDS = ('capture', 'execute', 'cancel')


def normalize_namespace(value):
    """Trim whitespace/outer slashes; empty (including '/') means disconnected."""
    if not isinstance(value, str):
        raise ValueError('Namespace must be text.')
    value = value.strip().strip('/')
    if not value:
        return ''
    if any(not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', part) for part in value.split('/')):
        raise ValueError('Invalid ROS name: use letters, digits and underscores; each segment must start with a letter or underscore. Empty segments are not allowed.')
    target = '/' + value
    if any(len(target + '/' + kind) > 256 for kind in KINDS):
        raise ValueError('Service name is too long (maximum 256 characters).')
    return target


def service_names(value):
    target = normalize_namespace(value)
    return {kind: target + '/' + kind for kind in KINDS} if target else {}


def discover_task_namespaces(services):
    """Find complete Trigger interfaces without object-specific naming rules."""
    candidates = {}
    for name, types in services:
        if set(types) != {'std_srvs/srv/Trigger'}:
            continue
        prefix, separator, kind = name.rpartition('/')
        if not separator or kind not in KINDS or not prefix:
            continue
        try:
            if normalize_namespace(prefix) != prefix:
                continue
        except ValueError:
            continue
        candidates.setdefault(prefix, set()).add(kind)
    return sorted(prefix for prefix, kinds in candidates.items() if kinds == set(KINDS))
