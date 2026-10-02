"""
datatools/tests 的 pytest 配置。

排除「脚本式」套件
------------------
``test_converters.py`` / ``test_ros1_parser.py`` / ``test_source_ros1.py`` /
``test_rosbag1_source.py`` / ``test_rosbag2_source.py`` / ``test_e2e.py`` 是
**独立脚本**，不是 pytest 用例：它们的 ``test_*(check)`` 形参是自建的
``_Checker`` 对象而不是 fixture，模块末尾还有 ``if __name__ == "__main__"``
调度器。它们由 ``run_ctest.sh``（CTest 入口）逐个执行。

pytest 默认会把 ``test_*`` 函数收进来并试图把 ``check`` 当 fixture 查找，
于是产生一堆 ``fixture 'check' not found`` 的**假错误**。这里显式排除。
"""

collect_ignore = [
    "test_converters.py",
    "test_ros1_parser.py",
    "test_source_ros1.py",
    "test_rosbag1_source.py",
    "test_rosbag2_source.py",
    "test_e2e.py",
]
