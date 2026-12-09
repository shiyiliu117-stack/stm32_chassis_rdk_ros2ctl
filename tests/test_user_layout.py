#!/usr/bin/env python3
"""仅检查目录和构建约定；不连接硬件，不宣称IMU硬件已经接入。"""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
USER = ROOT / "User"


class UserLayout(unittest.TestCase):
    def test_only_layers_and_build_entry_at_user_root(self):
        """防止后续再次把业务文件或备份平铺到User根目录。"""
        self.assertEqual({p.name for p in USER.iterdir() if p.is_file()},
                         {"CMakeLists.txt"})
        self.assertEqual({p.name for p in USER.iterdir() if p.is_dir()},
                         {"app", "config", "control", "communication", "drivers", "bsp"})

    def test_explicit_sources_match_enabled_modules(self):
        """已实现的.c显式登记，包含主循环IMU服务和纯解析器。"""
        cmake = (USER / "CMakeLists.txt").read_text(encoding="utf-8")
        # 去掉注释再取源码清单，避免注释中的文件名误通过测试。
        active = re.sub(r"#[^\n]*", "", cmake)
        sources = re.findall(r"\$\{CMAKE_CURRENT_SOURCE_DIR\}/([^\s)]+\.c)", active)
        if "${CMAKE_CURRENT_SOURCE_DIR}/${imu_service_source}" in active:
            sources += re.findall(r"set\(imu_service_source\s+([^\s)]+\.c)\)", active)
        expected = {p.relative_to(USER).as_posix() for p in USER.rglob("*.c")}
        self.assertEqual(len(sources), len(set(sources)), "不能重复编译同一个.c")
        self.assertEqual(set(sources), expected)
        self.assertNotRegex(active, r"(?i)\bGLOB(?:_RECURSE)?\b")
        top = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertRegex(top, r"add_subdirectory\(User\)")
        self.assertNotIn("archive/", active)

    def test_project_includes_are_qualified_and_resolvable(self):
        """User头文件必须带模块路径，不能靠搜索路径顺序选中同名头。"""
        headers = {p.name for p in USER.rglob("*.h")}
        self.assertEqual(len(headers), len(list(USER.rglob("*.h"))), "模块头文件存在重名")
        prefixes = ("app/", "config/", "control/", "communication/", "drivers/", "bsp/")
        for folder in (USER, ROOT / "Core", ROOT / "tests"):
            for path in folder.rglob("*"):
                if path.suffix not in (".c", ".h"):
                    continue
                text = path.read_text(encoding="utf-8")
                for include in re.findall(r'^\s*#\s*include\s*"([^"]+)"', text, re.M):
                    with self.subTest(path=str(path.relative_to(ROOT)), include=include):
                        self.assertNotIn(include, headers, "User头文件仍使用旧的裸文件名")
                        if include.startswith(prefixes):
                            self.assertTrue((USER / include).is_file(), "模块头文件不存在")
                        elif include.startswith("../User/"):
                            self.assertTrue((path.parent / include).is_file(), "测试实现引用失效")

    def test_backups_are_outside_active_source_tree(self):
        """历史副本保留，但不能混入业务驱动目录。"""
        for path in USER.rglob("*"):
            self.assertNotIn(".bak_", path.name)
            self.assertFalse(path.name.endswith(".orig"))
        for name in ("probe_lift_motor.h.orig",
                     "sbus_remote.c.bak_20261013_before_ch5_gear",
                     "sbus_remote.c.bak_20261013_before_failsafe"):
            self.assertTrue((ROOT / "archive" / "User" / name).is_file())


if __name__ == "__main__":
    unittest.main()
