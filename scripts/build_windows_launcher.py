"""Compile a branded console-free Windows AerodynamicsLab.exe launcher with custom app icon."""

from __future__ import annotations

from pathlib import Path
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def write_ico_from_png(png_path: Path, ico_path: Path) -> None:
    """Wrap an existing square RGBA PNG inside a standard Windows ICO container."""
    png_bytes = png_path.read_bytes()
    header = struct.pack("<HHH", 0, 1, 1)
    entry = struct.pack("<BBBBHHII", 128, 128, 0, 0, 1, 32, len(png_bytes), 22)
    ico_path.write_bytes(header + entry + png_bytes)


def build_launcher() -> Path:
    out_dir = ROOT / ".local" / "release"
    out_dir.mkdir(parents=True, exist_ok=True)
    ico_path = out_dir / "aerodynamics_lab.ico"
    rc_path = out_dir / "launcher.rc"
    res_path = out_dir / "launcher.res"
    cpp_path = out_dir / "launcher.cpp"
    exe_path = out_dir / "AerodynamicsLab.exe"

    write_ico_from_png(ROOT / "apps" / "desktop" / "icon.png", ico_path)
    rc_path.write_text('1 ICON "aerodynamics_lab.ico"\n', encoding="utf-8")
    cpp_path.write_text(
        r'''#include <windows.h>
#include <string>

int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {
    wchar_t exeBuf[MAX_PATH];
    GetModuleFileNameW(nullptr, exeBuf, MAX_PATH);
    std::wstring exeDir(exeBuf);
    exeDir = exeDir.substr(0, exeDir.find_last_of(L"\\/"));
    std::wstring root = exeDir + L"\\..\\..";
    std::wstring candidates[4] = {
        exeDir + L"\\bin\\AerodynamicsLab.exe",
        exeDir + L"\\AerodynamicsLabNative.exe",
        root + L"\\apps\\native\\build\\AerodynamicsLab.exe",
        root + L"\\apps\\native\\build\\Release\\AerodynamicsLab.exe",
    };
    std::wstring target;
    for (const auto &c : candidates) {
        DWORD attr = GetFileAttributesW(c.c_str());
        if (attr != INVALID_FILE_ATTRIBUTES && !(attr & FILE_ATTRIBUTE_DIRECTORY)) {
            target = c;
            break;
        }
    }
    if (target.empty()) {
        MessageBoxW(nullptr, L"Could not locate standalone AerodynamicsLab native executable.", L"Aerodynamics Lab", MB_ICONERROR);
        return 1;
    }
    std::wstring cmd = L"\"" + target + L"\"";
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    PROCESS_INFORMATION pi{};
    std::wstring workDir = target.substr(0, target.find_last_of(L"\\/"));
    if (!CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, 0, nullptr, workDir.c_str(), &si, &pi)) {
        MessageBoxW(nullptr, L"Could not launch Aerodynamics Lab runtime.", L"Aerodynamics Lab", MB_ICONERROR);
        return 1;
    }
    CloseHandle(pi.hProcess);
    CloseHandle(pi.hThread);
    return 0;
}
''',
        encoding="utf-8",
    )
    subprocess.run(["windres", str(rc_path), "-O", "coff", "-o", str(res_path)], check=True, cwd=out_dir)
    subprocess.run(["g++", "-O2", "-mwindows", "-static", str(cpp_path), str(res_path), "-o", str(exe_path)], check=True, cwd=out_dir)
    return exe_path


if __name__ == "__main__":
    built = build_launcher()
    print(f"Built {built} ({built.stat().st_size} bytes)")
