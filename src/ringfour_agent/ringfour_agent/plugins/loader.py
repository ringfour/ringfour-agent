"""Selected-only entry point discovery with actionable startup failures."""
from importlib import metadata
from .interfaces.slam import SlamPlugin
from .interfaces.navigation import NavigationPlugin

BUILTINS = {
    'slam': {
        'slam_toolbox': 'ringfour_agent.plugins.slam_toolbox:SlamToolboxPlugin',
        'rtabmap': 'ringfour_agent.plugins.rtabmap:RtabmapPlugin',
    },
    'navigation': {'nav2': 'ringfour_agent.plugins.nav2:Nav2Plugin'},
}


class PluginLoadError(ValueError):
    pass


def discover(category):
    if category not in BUILTINS:
        raise PluginLoadError(f'unknown plugin category {category!r}')
    group = f'ringfour_agent.{category}'
    found = {}
    for entry in metadata.entry_points(group=group):
        if entry.name in found:
            raise PluginLoadError(f'duplicate {group} identifier {entry.name!r}; remove the conflicting installation')
        found[entry.name] = entry
    # Same entry points when running directly from a source checkout.
    for name, value in BUILTINS[category].items():
        if name in found and found[name].value != value:
            raise PluginLoadError(f'{group} identifier {name!r} conflicts with a built-in plugin')
        found.setdefault(name, metadata.EntryPoint(name=name, value=value, group=group))
    return found


def load_plugin(category, identifier, config, runtime):
    plugin = None
    try:
        entries = discover(category)
        if identifier not in entries:
            raise ValueError(f'plugin not installed; available: {", ".join(sorted(entries))}')
        implementation = entries[identifier].load()
        base = {'slam': SlamPlugin, 'navigation': NavigationPlugin}[category]
        if not isinstance(implementation, type) or not issubclass(implementation, base):
            raise ValueError(f'entry point must implement {base.__name__}')
        if implementation.interface_version != 1:
            raise ValueError(f'interface version {implementation.interface_version!r} is incompatible; expected 1')
        if implementation.identifier != identifier or implementation.category != category:
            raise ValueError('entry point identifier/category does not match the implementation')
        validated = implementation.validate_config(config)
        plugin = implementation()
        plugin.initialize(runtime, validated)
        return plugin
    except Exception as exc:
        if plugin is not None:
            try:
                plugin.close()
            except Exception:
                import logging
                logging.getLogger(__name__).exception('plugin cleanup after initialization failure')
        hint = ' Install the selected backend ROS interface packages.' if isinstance(exc, ImportError) else ''
        raise PluginLoadError(f'{category} plugin {identifier!r} failed: {exc}.{hint}') from exc
