# PlatformIO pre-script: compile the project's own sources (src/, sil/, bench/) with clang, against
# the GCC toolchain's C and C++ libraries. The framework and libraries still build with GCC, and GCC
# links, so the cores, their linker scripts and newlib stay as they are. clang++ 19+ on PATH (Damp's floor).
import functools
import os
import subprocess

Import("env")  # noqa: F821

OURS    = tuple(os.path.join(env.subst("$PROJECT_DIR"), d) + os.sep for d in ("src", "sil", "bench"))  # noqa: F821
RENAMED = {  # cxx_flags.py's GCC spellings
    "-fconstexpr-ops-limit=1073741824": "-fconstexpr-steps=1073741824",
    "-Wno-volatile": "-Wno-deprecated-volatile",
}


@functools.cache
def target_flags():  # once the platform's script has set the CPU flags, after this pre-script
    if env["PIOPLATFORM"] == "native":  # noqa: F821
        return ["--target=x86_64-w64-mingw32"]  # Windows clang targets MSVC; this finds g++'s libstdc++ on PATH
    sysroot = os.path.join(env.PioPlatform().get_package_dir("toolchain-gccarmnoneeabi"), "arm-none-eabi")  # noqa: F821
    gcc     = os.path.join(os.path.dirname(sysroot), "bin", "arm-none-eabi-gcc")
    cpu     = [f for f in env.subst("$CCFLAGS").split() if f.startswith(("-mcpu", "-mfloat-abi", "-mfpu", "-mthumb"))]  # noqa: F821
    multi   = subprocess.check_output([gcc, *cpu, "-print-multi-directory"], text=True).strip()  # e.g. thumb/v8-m.main+fp/hard
    cxx     = os.path.join(sysroot, "include", "c++", subprocess.check_output([gcc, "-dumpversion"], text=True).strip())
    return ["--target=arm-none-eabi", f"--sysroot={sysroot}", "-isystem", cxx, "-isystem", os.path.join(cxx, "arm-none-eabi", multi)]


def with_clang(env, node):
    if not node.srcnode().get_abspath().startswith(OURS):
        return node
    cxxflags = [RENAMED.get(str(f), f) for f in env["CXXFLAGS"]]
    return env.Object(node, CXX="clang++", CXXFLAGS=cxxflags, CCFLAGS=env["CCFLAGS"] + target_flags())


env.AddBuildMiddleware(with_clang)  # noqa: F821
