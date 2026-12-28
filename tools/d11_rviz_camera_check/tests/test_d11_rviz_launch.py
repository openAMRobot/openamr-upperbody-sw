# SPDX-License-Identifier: MIT
"""The D11 launch wrapper: the default stays Build 1's own RViz file, the combined one is opt-in. No ROS install needed (launch modules are stubbed)."""
import importlib.util
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(HERE, "..", "launch", "d11_rviz.launch.py")


class Declared:
    def __init__(self, name, default_value=None, **kwargs):
        self.name, self.default_value, self.kwargs = name, default_value, kwargs


def load():
    stubs = {
        "ament_index_python": types.ModuleType("ament_index_python"),
        "ament_index_python.packages": types.SimpleNamespace(get_package_share_directory=lambda name: "/share/" + name),
        "launch": types.SimpleNamespace(LaunchDescription=lambda actions: list(actions)),
        "launch.actions": types.SimpleNamespace(DeclareLaunchArgument=Declared, OpaqueFunction=lambda function: function),
        "launch.substitutions": types.SimpleNamespace(LaunchConfiguration=lambda name: name),
        "launch_ros": types.ModuleType("launch_ros"),
        "launch_ros.actions": types.SimpleNamespace(Node=lambda **kwargs: kwargs),
    }
    saved = {k: sys.modules.get(k) for k in stubs}
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location("d11_rviz_launch", LAUNCH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        for key, value in saved.items():
            if value is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = value


def test_the_default_rviz_config_is_build1s_own_file():
    module = load()
    declared = {a.name: a for a in module.generate_launch_description() if isinstance(a, Declared)}
    assert declared["rviz_config"].default_value == "build1"
    assert module.rviz_config_path("build1", "/share/openamrobot_build1_scene") == "/share/openamrobot_build1_scene/rviz/build1.rviz"


def test_combined_is_opt_in_and_the_file_exists():
    module = load()
    path = module.rviz_config_path("combined", "/share/openamrobot_build1_scene")
    assert path.endswith(os.path.join("d11_rviz_camera_check", "rc2_combined.rviz"))
    assert os.path.isfile(path)


def test_any_other_value_is_a_path_and_a_missing_file_is_refused():
    module = load()
    assert module.rviz_config_path("/tmp/x.rviz", "/share/x") == "/tmp/x.rviz"
    context = types.SimpleNamespace()
    module.LaunchConfiguration = lambda name: types.SimpleNamespace(perform=lambda ctx: {"rviz_config": "/nonexistent/x.rviz", "moveit": "false"}[name])
    try:
        module.launch_setup(context)
    except RuntimeError as error:
        assert "is not a file" in str(error)
    else:
        raise AssertionError("a missing rviz_config file must be refused")
