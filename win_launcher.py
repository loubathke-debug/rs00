#!/usr/bin/env python3
"""
RobStride 00 (RS00) Windows 一键启动 / 打包引导脚本 (纯标准库，兼容 Python 3.7 ~ 3.13)

解决 Windows 笔记本上常见问题：
  1. 老版本 Python 3.7/3.8 自带 pip 19.x 导致 PyQt5 下载源码包并报 pytoml TomlError
  2. 上一次安装失败留下半成品 .venv 导致双击启动直接报错退出
  3. 中文批处理括号/编码导致的 .bat 闪退
  4. libusb 在旧 Python 版本上无 wheel 导致 PCAN 也被连带阻断
"""
from __future__ import annotations

import os
import platform
import re
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path
from typing import List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
VENV_DIR = SCRIPT_DIR / ".venv"

MIRRORS = [
    ("清华源", "https://pypi.tuna.tsinghua.edu.cn/simple", "pypi.tuna.tsinghua.edu.cn"),
    ("阿里云", "https://mirrors.aliyun.com/pypi/simple", "mirrors.aliyun.com"),
    ("PyPI 官方", "https://pypi.org/simple", "pypi.org"),
]


def setup_utf8_console() -> None:
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def run_cmd(cmd: List[str], check: bool = False) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, cwd=str(SCRIPT_DIR), check=check)


def get_python_info(py_exe: str) -> Optional[Tuple[int, int, int, int]]:
    """返回 (major, minor, micro, bits)，失败返回 None。"""
    code = (
        "import sys, struct; "
        "v = sys.version_info; "
        "print(f'{v[0]}.{v[1]}.{v[2]}.{struct.calcsize(\"P\")*8}')"
    )
    try:
        r = subprocess.run(
            [py_exe, "-c", code],
            capture_output=True,
            text=True,
            timeout=10,
        )
        if r.returncode != 0:
            return None
        parts = r.stdout.strip().splitlines()[-1].split(".")
        return int(parts[0]), int(parts[1]), int(parts[2]), int(parts[3])
    except Exception:
        return None


def find_best_python() -> Tuple[str, Tuple[int, int, int, int]]:
    """如果当前 Python 偏旧 (<3.10)，自动在 Windows 上查找已安装的更新 64 位 Python。"""
    cur_info = get_python_info(sys.executable) or (
        sys.version_info[0],
        sys.version_info[1],
        sys.version_info[2],
        64 if sys.maxsize > 2**32 else 32,
    )
    candidates: List[Tuple[Tuple[int, int, int, int], str]] = [(cur_info, sys.executable)]

    if os.name == "nt":
        try:
            r = subprocess.run(["py", "-0p"], capture_output=True, text=True, timeout=8)
            if r.returncode == 0:
                for line in r.stdout.splitlines():
                    m = re.search(r"([A-Za-z]:\\[^\r\n]+python\.exe)", line, re.IGNORECASE)
                    if m:
                        path = m.group(1).strip()
                        if os.path.isfile(path) and "WindowsApps" not in path:
                            info = get_python_info(path)
                            if info:
                                candidates.append((info, path))
        except Exception:
            pass

    # 优先选 64 位且版本在 3.10~3.12 的 Python；否则选最高版本 64 位
    def rank(item: Tuple[Tuple[int, int, int, int], str]) -> Tuple[int, int, int, int, int]:
        maj, min_, mic, bits = item[0]
        is_64 = 1 if bits == 64 else 0
        sweet_spot = 1 if (maj == 3 and 10 <= min_ <= 12) else 0
        ge_38 = 1 if (maj == 3 and min_ >= 8) else 0
        return (is_64, sweet_spot, ge_38, maj * 100 + min_, mic)

    best_info, best_exe = max(candidates, key=rank)
    return best_exe, best_info


def get_venv_python() -> Path:
    if os.name == "nt":
        return VENV_DIR / "Scripts" / "python.exe"
    return VENV_DIR / "bin" / "python"


def check_imports(py_exe: Path, modules: List[str]) -> bool:
    code = "import " + ", ".join(modules)
    try:
        r = subprocess.run([str(py_exe), "-c", code], capture_output=True, timeout=15)
        return r.returncode == 0
    except Exception:
        return False


def get_pip_version(py_exe: Path) -> Tuple[int, int]:
    try:
        r = subprocess.run(
            [str(py_exe), "-c", "import pip; print(pip.__version__)"],
            capture_output=True,
            text=True,
            timeout=10,
        )
        if r.returncode == 0:
            nums = r.stdout.strip().split(".")
            return int(nums[0]), int(nums[1]) if len(nums) > 1 else 0
    except Exception:
        pass
    return (0, 0)


def pip_install_with_fallback(
    py_exe: Path,
    args: List[str],
    desc: str,
    fatal: bool = True,
) -> bool:
    for name, url, host in MIRRORS:
        print(f"  -> 使用 [{name}] {desc}...")
        cmd = [
            str(py_exe),
            "-m",
            "pip",
            "install",
            "--disable-pip-version-check",
            "-i",
            url,
            "--trusted-host",
            host,
        ] + args
        r = run_cmd(cmd)
        if r.returncode == 0:
            return True
        print(f"  [提示] [{name}] 失败，尝试下一个镜像源...")
    if fatal:
        print(f"\n[错误] {desc} 失败，所有镜像源均无法完成安装。")
    return False


def ensure_venv_and_deps(need_build: bool) -> Optional[Path]:
    best_exe, best_info = find_best_python()
    maj, min_, mic, bits = best_info
    print(f"[环境] 检测到 Python {maj}.{min_}.{mic} ({bits}-bit)")
    print(f"       路径: {best_exe}")

    if (maj, min_) < (3, 7):
        print("\n[错误] 当前 Python 版本过低 (< 3.7)，不支持运行本工具。")
        print("请安装 Python 3.11 (64-bit)，安装时务必勾选 Add Python to PATH：")
        print("  国内高速下载: https://registry.npmmirror.com/-/binary/python/3.11.9/python-3.11.9-amd64.exe")
        print("  官方下载地址: https://www.python.org/downloads/windows/")
        return None

    venv_py = get_venv_python()
    req_mods = ["PyQt5", "can", "matplotlib", "numpy"]
    if need_build:
        req_mods.append("PyInstaller")

    # 检查现有 .venv 是否已经完好且可用
    if venv_py.is_file():
        v_info = get_python_info(str(venv_py))
        if v_info and v_info[:2] == best_info[:2] and check_imports(venv_py, req_mods):
            print("[环境] 本地虚拟环境 .venv 已就绪，跳过安装。")
            return venv_py
        if not v_info or v_info[:2] != best_info[:2]:
            print("[环境] 检测到旧版或损坏的 .venv，正在清理重建...")
            shutil.rmtree(VENV_DIR, ignore_errors=True)
        else:
            print("[环境] 检测到 .venv 缺少部分依赖，正在自动补齐...")

    if not venv_py.is_file():
        print("[1/3] 正在创建独立虚拟环境 .venv ...")
        r = run_cmd([best_exe, "-m", "venv", str(VENV_DIR)])
        if r.returncode != 0 or not venv_py.is_file():
            print("[错误] 创建 .venv 失败。请确认 Python 安装完整。")
            return None

    # 强制先升级老旧 pip (彻底解决 pip 19.2.3 的 pytoml TomlError)
    pip_ver = get_pip_version(venv_py)
    print(f"[2/3] 当前虚拟环境 pip 版本: {pip_ver[0]}.{pip_ver[1]}")
    if pip_ver < (23, 0):
        print("      检测到旧版 pip，先单独升级 pip（防止 PyQt5 解析 pyproject.toml 报错）...")
        pip_spec = "pip==24.0" if (maj, min_) == (3, 7) else "pip>=23,<25"
        ok = pip_install_with_fallback(
            venv_py,
            ["--upgrade", pip_spec],
            f"升级 pip ({pip_spec})",
            fatal=False,
        )
        new_pip_ver = get_pip_version(venv_py)
        print(f"      升级后 pip 版本: {new_pip_ver[0]}.{new_pip_ver[1]}")
        if not ok or new_pip_ver < (21, 0):
            print("\n[错误] 无法升级旧版 pip，建议安装 Python 3.11 (64-bit) 后重试：")
            print("  国内高速下载: https://registry.npmmirror.com/-/binary/python/3.11.9/python-3.11.9-amd64.exe")
            return None

    # 按 Python 版本选择 100% 有预编译二进制 wheel 的包版本，严禁本机编译 C++/Qt
    if (maj, min_) >= (3, 10):
        core_pkgs = ["PyQt5", "matplotlib", "numpy", "python-can", "uptime"]
        build_pkgs = ["pyinstaller"]
    elif (maj, min_) >= (3, 8):
        core_pkgs = ["PyQt5==5.15.11", "matplotlib<3.8", "numpy<1.25", "python-can<4.5", "uptime"]
        build_pkgs = ["pyinstaller<6.12"]
    else:
        # Python 3.7
        core_pkgs = ["PyQt5==5.15.10", "matplotlib<3.6", "numpy<1.22", "python-can<4.4", "uptime"]
        build_pkgs = ["pyinstaller==5.13.2"]

    install_list = core_pkgs + (build_pkgs if need_build else [])
    print(f"[3/3] 安装核心依赖（仅使用预编译二进制包，无需本机编译）:")
    print(f"      {' '.join(install_list)}")

    ok = pip_install_with_fallback(
        venv_py,
        ["--prefer-binary", "--only-binary=PyQt5,matplotlib,numpy"] + install_list,
        "安装核心依赖",
        fatal=True,
    )
    if not ok:
        print("\n[建议] 若您的笔记本 Python 偏旧或为 32 位，请安装 Python 3.11 (64-bit)：")
        print("  国内高速下载: https://registry.npmmirror.com/-/binary/python/3.11.9/python-3.11.9-amd64.exe")
        print("  或直接推送到 GitHub，让 GitHub Actions 云端自动打包 RS00_Tool.exe。")
        return None

    # gs-usb / libusb 作为可选组件单独安装（避免旧 Python 上 libusb 阻断 PCAN 使用）
    if not check_imports(venv_py, ["gs_usb"]):
        print("[可选] 尝试安装 gs-usb / libusb (仅开源 gs_usb 刷固件卡需要)...")
        gs_ok = pip_install_with_fallback(
            venv_py,
            ["--prefer-binary", "gs-usb", "libusb"],
            "安装 gs-usb/libusb",
            fatal=False,
        )
        if not gs_ok:
            print("[提示] gs-usb/libusb 未能安装，但不影响主力【紫色隔离 PCAN】的正常使用与打包。")

    if not check_imports(venv_py, req_mods):
        print("[错误] 依赖自检未通过，请查看上方报错信息。")
        return None

    return venv_py


def do_run() -> int:
    print("========================================================")
    print("  RobStride 00 (RS00) Windows 一键启动 (PCAN / gs_usb)")
    print("========================================================")
    venv_py = ensure_venv_and_deps(need_build=False)
    if not venv_py:
        return 1

    print("\n[启动] 正在打开 RobStride 00 测试上位机 (默认: pcan / PCAN_USBBUS1)...")
    print("[提示] 使用紫色隔离 PCAN 请先按 README_WINDOWS.txt 安装 PEAK 官方驱动！")
    r = run_cmd([str(venv_py), str(SCRIPT_DIR / "rs00_gui.py")])
    return r.returncode


def do_build() -> int:
    print("========================================================")
    print("  打包 Windows 免安装独立程序 (RS00_Tool.exe)")
    print("========================================================")
    venv_py = ensure_venv_and_deps(need_build=True)
    if not venv_py:
        return 1

    cmd = [
        str(venv_py),
        "-m",
        "PyInstaller",
        "--noconfirm",
        "--clean",
        "--windowed",
        "--name",
        "RS00_Tool",
        "--hidden-import=can.interfaces.pcan",
        "--hidden-import=can.interfaces.gs_usb",
        "--hidden-import=can.interfaces.socketcan",
        "--collect-all=can",
    ]
    if check_imports(venv_py, ["gs_usb"]):
        cmd.append("--collect-all=gs_usb")
    if check_imports(venv_py, ["usb"]):
        cmd.append("--collect-all=usb")
    cmd.append(str(SCRIPT_DIR / "rs00_gui.py"))

    print("\n[打包] 正在运行 PyInstaller 生成 dist\\RS00_Tool\\RS00_Tool.exe ...")
    r = run_cmd(cmd)
    if r.returncode != 0:
        print("\n[错误] PyInstaller 打包失败，请查看上方报错。")
        return r.returncode

    dist_dir = SCRIPT_DIR / "dist" / "RS00_Tool"
    for doc_name in ("README_WINDOWS.txt", "使用说明书_RS00测试上位机.md"):
        src = SCRIPT_DIR / doc_name
        if src.is_file():
            shutil.copy2(src, dist_dir / doc_name)

    zip_path = SCRIPT_DIR / "dist" / "RS00_Tool_Windows.zip"
    print(f"[打包] 正在压缩生成分发包: {zip_path} ...")
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for file_path in dist_dir.rglob("*"):
            if file_path.is_file():
                arcname = Path("RS00_Tool") / file_path.relative_to(dist_dir)
                zf.write(file_path, arcname.as_posix())

    print("\n========================================================")
    print(f"[完成] 独立程序: {dist_dir / 'RS00_Tool.exe'}")
    print(f"[完成] 成品压缩包: {zip_path}")
    print("")
    print("发给别人使用的方法:")
    print("  1. 直接把 dist\\RS00_Tool_Windows.zip 发给对方")
    print("  2. 对方完全不需要装 Python，解压后按 README_WINDOWS.txt 装一次驱动，")
    print("     双击 RS00_Tool.exe 即可直接测试电机！")
    print("========================================================")
    return 0


def main() -> int:
    setup_utf8_console()
    mode = sys.argv[1].lower() if len(sys.argv) > 1 else "run"
    if mode == "build":
        return do_build()
    return do_run()


if __name__ == "__main__":
    sys.exit(main())
