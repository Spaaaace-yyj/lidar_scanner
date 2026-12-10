#!/usr/bin/env python3
"""Regression tests for Conda contamination and non-destructive ABI migration."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

SCRIPTS = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('scanner_build_support', SCRIPTS / 'build_support.py')
support = importlib.util.module_from_spec(spec)
spec.loader.exec_module(support)


class BuildEnvironmentTests(unittest.TestCase):
    def test_python38_install_is_incompatible_with_system310(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'install/livox_ros_driver2/lib/python3.8/site-packages/livox_ros_driver2'
            path.mkdir(parents=True)
            self.assertTrue(support.incompatible_artifacts(root, '/usr/bin/python3', '3.10'))

    def test_wrong_extension_abi_is_detected_even_inside_correct_directory(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'install/livox_ros_driver2/lib/python3.10/site-packages/livox_ros_driver2'
            path.mkdir(parents=True)
            (path / 'livox_ros_driver2_s__rosidl_typesupport_c.cpython-38-x86_64-linux-gnu.so').touch()
            self.assertTrue(support.incompatible_artifacts(root, '/usr/bin/python3', '3.10'))

    def test_cached_conda_interpreter_requires_fresh_configuration(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'build/livox_ros_driver2/CMakeCache.txt'
            path.parent.mkdir(parents=True)
            path.write_text('_Python3_EXECUTABLE:INTERNAL=/tmp/scanner-conda/bin/python3\n')
            self.assertTrue(support.incompatible_artifacts(root, '/usr/bin/python3', '3.10'))

    def test_compatible_build_and_install_are_kept(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'build/livox_ros_driver2/CMakeCache.txt'
            path.parent.mkdir(parents=True)
            path.write_text('Python3_EXECUTABLE:FILEPATH=/usr/bin/python3\n')
            path = Path(root) / 'install/livox_ros_driver2/lib/python3.10/site-packages/livox_ros_driver2'
            path.mkdir(parents=True)
            (path / 'livox_ros_driver2_s__rosidl_typesupport_c.cpython-310-aarch64-linux-gnu.so').touch()
            self.assertEqual(support.incompatible_artifacts(root, '/usr/bin/python3', '3.10'), [])

    def test_archive_preserves_all_outputs_and_leaves_projects_in_place(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            for name in ['build', 'install', 'log', 'projects']:
                (root / name).mkdir()
                (root / name / 'data').write_bytes(b'original contents')
            destination = support.archive_outputs(root, ['Python 3.8'])
            for name in ['build', 'install', 'log']:
                self.assertFalse((root / name).exists())
                self.assertEqual((destination / name / 'data').read_bytes(), b'original contents')
            self.assertEqual((root / 'projects/data').read_bytes(), b'original contents')
            self.assertTrue((root / 'build-backups/COLCON_IGNORE').exists())
            self.assertEqual(json.loads((destination / 'backup.json').read_text())['reasons'], ['Python 3.8'])

    def test_archived_python38_files_do_not_trigger_another_backup(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'install/livox_ros_driver2/lib/python3.8/site-packages'
            path.mkdir(parents=True)
            support.archive_outputs(root, ['old ABI'])
            self.assertEqual(support.incompatible_artifacts(root, '/usr/bin/python3', '3.10'), [])
            self.assertIsNone(support.archive_outputs(root, ['fresh empty workspace']))

    def test_environment_isolated_in_child_and_ros_domain_preserved(self):
        with tempfile.TemporaryDirectory() as root:
            environment = dict(os.environ, CONDA_PREFIX=root + '/conda/envs/vision',
                CONDA_PREFIX_1=root + '/conda', VIRTUAL_ENV=root + '/venv',
                PYTHONHOME=root + '/bad-python', PYTHONPATH=root + '/python38',
                CMAKE_PREFIX_PATH=root + '/conda', AMENT_PREFIX_PATH='/old/ros/install',
                LD_LIBRARY_PATH=root + '/conda/envs/vision/lib:' + root + '/conda/lib:/usr/local/cuda/lib64',
                ROS_DOMAIN_ID='79')
            command = '''source "$1/system_ros_env.sh"
scanner_prepare_system_environment
/usr/bin/python3 -c 'import json,os; print(json.dumps(dict(os.environ)))'
'''
            result = subprocess.run(['/bin/bash', '-eu', '-c', command, 'scanner-test', str(SCRIPTS)],
                                    env=environment, text=True, capture_output=True, check=True)
            actual = json.loads(result.stdout)
            for name in ['PYTHONHOME', 'PYTHONPATH', 'CONDA_PREFIX', 'VIRTUAL_ENV',
                         'CMAKE_PREFIX_PATH', 'AMENT_PREFIX_PATH']:
                self.assertNotIn(name, actual)
            self.assertEqual(actual['PYTHONNOUSERSITE'], '1')
            self.assertEqual(actual['ROS_DOMAIN_ID'], '79')
            self.assertEqual(actual['LD_LIBRARY_PATH'], '/usr/local/cuda/lib64')
            self.assertEqual(environment['CONDA_PREFIX'], root + '/conda/envs/vision')


if __name__ == '__main__':
    unittest.main(verbosity=2)
