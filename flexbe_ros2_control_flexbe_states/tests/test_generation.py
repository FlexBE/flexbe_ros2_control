# Copyright 2026 Capable Humanitarian Robotics and Intelligent Systems Lab (CHRISLab),
# Christopher Newport University
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Generate import-only FlexBE state test descriptors in a writable workspace."""

import ast
from pathlib import Path


def _find_state_class(module_path):
    """Return the top-level state class defined by the given module."""
    module_ast = ast.parse(module_path.read_text(encoding='utf-8'), filename=str(module_path))
    class_names = []
    for node in module_ast.body:
        if isinstance(node, ast.ClassDef):
            class_names.append(node.name)
            if node.name.endswith('State'):
                return node.name
    if class_names:
        return class_names[0]
    raise ValueError(f'No state class found in {module_path.name}')


def _iter_state_modules(package_dir):
    """Yield top-level state modules for the package in a stable order."""
    for module_path in sorted(package_dir.glob('*.py')):
        if module_path.name == '__init__.py':
            continue
        yield module_path


def generate_import_only_tests(package_dir, output_dir):
    """Generate import-only test descriptors outside the source tree."""
    package_dir = Path(package_dir).resolve()
    output_dir = Path(output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    package_name = package_dir.name
    test_names = []

    for module_path in _iter_state_modules(package_dir):
        base_name = module_path.stem
        class_name = _find_state_class(module_path)
        test_name = f'{base_name}_import_only'
        descriptor_path = output_dir / f'{test_name}.test'
        descriptor_path.write_text(
            f'path: {package_name}.{base_name}\n'
            f'class: {class_name}\n\n'
            'import_only: true\n',
            encoding='utf-8',
        )
        test_names.append(test_name)

    test_list_path = output_dir / 'test_list.txt'
    test_list_path.write_text(
        ''.join(f"testcases += join(path, '{test_name}.test') + '\\n'\n" for test_name in test_names),
        encoding='utf-8',
    )

    return test_names
