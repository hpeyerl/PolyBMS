# Injects GIT_REV (git describe) as a compile-time macro for the boot banner.
Import("env")  # noqa: F821
import subprocess

try:
    rev = subprocess.check_output(
        ["git", "describe", "--tags", "--always", "--dirty"],
        stderr=subprocess.DEVNULL,
    ).strip().decode()
except Exception:
    rev = "unknown"

env.Append(CPPDEFINES=[("GIT_REV", env.StringifyMacro(rev))])
print("GIT_REV = %s" % rev)
