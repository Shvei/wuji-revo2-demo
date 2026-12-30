#!/usr/bin/python3
"""Save selected running ROS parameters to a backend-specific YAML, preserving comments."""

import argparse
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
import yaml

DEFAULT_FILE = Path(__file__).resolve().parents[1] / 'src/wuji_revo2_bringup/config/demo.yaml'
AGX_CONTROL_FILE = Path(__file__).resolve().parents[1] / 'src/wuji_revo2_agx_retarget/config/revo2_control.yaml'
AGX_ALGORITHM_FILE = Path(__file__).resolve().parents[1] / 'src/wuji_revo2_agx_retarget/config/agx.yaml'


def read_params(node_name, names):
    rclpy.init(args=[])
    node = rclpy.create_node('save_demo_params', start_parameter_services=False)
    try:
        client = node.create_client(GetParameters, f'{node_name.rstrip("/")}/get_parameters')
        if not client.wait_for_service(timeout_sec=3.):
            raise ValueError(f'找不到节点 {node_name} 的参数服务，请检查节点名称和 ROS_DOMAIN_ID')
        future = client.call_async(GetParameters.Request(names=names))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
        if not future.done():
            raise ValueError('读取参数超时')
        return {name: parameter_value_to_python(v) for name, v in zip(names, future.result().values, strict=True)}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def update_yaml(text, changes):
    """Replace only named single-line scalar/array values under the wildcard section."""
    def entries(mapping):
        return {k.value: v for k, v in mapping.value}

    expected = yaml.safe_load(text)
    values = expected['/**']['ros__parameters']
    nodes = entries(entries(entries(yaml.compose(text))['/**'])['ros__parameters'])
    edits = []
    for name, value in changes.items():
        if name not in values or value is None:
            raise ValueError(f'{name}: 配置文件或运行中的节点没有此参数')
        old = values[name]
        if type(old) is not type(value) or type(old) not in (float, int, list, str):
            raise ValueError(f'{name}: 仅支持与原配置类型相同的数值、字符串或数组')
        if isinstance(value, str) and ("\n" in value or "\r" in value):
            raise ValueError(f"{name}: 不支持多行字符串")
        if old != value:
            n = nodes[name]
            if n.start_mark.line != n.end_mark.line:
                raise ValueError(f'{name}: 请手动编辑多行值，以保留注释')
            literal = yaml.safe_dump(value, default_flow_style=True, width=10000).splitlines()[0]
            edits.append((n.start_mark.index, n.end_mark.index, literal))
            values[name] = value
    for start, end, literal in sorted(edits, reverse=True):
        text = text[:start] + literal + text[end:]
    if yaml.safe_load(text) != expected:
        raise ValueError('未写入：此配置结构不适合自动合并')
    return text


def default_file(backend, names):
    if backend == 'current':
        return DEFAULT_FILE
    algorithm = [name.startswith('agx_') for name in names]
    if any(algorithm) and not all(algorithm):
        raise ValueError('AGX 算法参数和行程/速度参数属于不同文件，请分两次保存，或显式指定 --file')
    return AGX_ALGORITHM_FILE if all(algorithm) else AGX_CONTROL_FILE


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('node', help='例如 /revo2_demo/live/right/bridge')
    parser.add_argument('names', nargs='+', help='只保存列出的参数')
    parser.add_argument('--backend', choices=['current', 'agx'], default='current',
                        help='只选择默认保存文件，不切换/修改运行中的算法；默认 current')
    parser.add_argument('--file', type=Path, help='显式指定待更新文件，优先于 --backend 的默认文件')
    args = parser.parse_args(argv)
    try:
        path = (args.file or default_file(args.backend, args.names)).resolve()
        changes = read_params(args.node, args.names)
        original = path.read_text(encoding='utf-8')
        updated = update_yaml(original, changes)
        if updated != original:
            with NamedTemporaryFile(dir=path.parent, delete=False) as f:
                tmp = Path(f.name)
            try:
                tmp.write_text(updated, encoding='utf-8')
                tmp.chmod(path.stat().st_mode)
                os.replace(tmp, path)
            finally:
                tmp.unlink(missing_ok=True)
        print(f'{path}: ' + ', '.join(f'{k}={v}' for k, v in changes.items()))
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        parser.exit(1, f'未保存：{exc}\n')


if __name__ == '__main__':
    main()
