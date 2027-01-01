import unittest

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_testing.actions import GTest, ReadyToTest
from launch_testing.asserts import assertExitCodes


def generate_test_description():
    def extract_value(namespace, path):
        return Node(
            package='key_value_tree',
            executable='extract_value',
            namespace=namespace,
            parameters=[{'path': path}],
        )

    test = GTest(path=LaunchConfiguration('test_executable'), timeout=30.0)
    return LaunchDescription([
        DeclareLaunchArgument('test_executable'),
        extract_value('int32_test', 'number/int32/positive'),
        extract_value('float64_test', 'number/float64/negative'),
        extract_value('string_test', 'string/positive'),
        test,
        ReadyToTest(),
    ]), {'test': test}


class TestExtractValue(unittest.TestCase):

    def test_gtest_passes(self, proc_info, test):
        proc_info.assertWaitForShutdown(process=test, timeout=30.0)
        assertExitCodes(proc_info, process=test)
