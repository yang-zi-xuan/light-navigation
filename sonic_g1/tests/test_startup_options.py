"""Exercise the model self-check choice up to socket validation, before hardware I/O."""
import subprocess
import sys


def main():
    binary, config, geometry = sys.argv[1:]
    # ControlSocket rejects relative paths before opening a socket. Even if that
    # changes, this interface name exceeds the Linux limit and cannot be live.
    socket = ["--control-socket", "relative-path"]
    run = ["--run", "--interface", "invalid-interface-for-no-io-test"]
    live = run + socket + ["--arm-geometry", geometry, "--end-effector", "inspire_dfq"]

    def rejected(args, expected):
        result = subprocess.run([binary, "--config-dir", config, *args], capture_output=True,
                                text=True, timeout=25)
        assert result.returncode == 1 and expected in result.stderr, (args, result)
        return result.stdout

    passed = "first planner inference, three-point target and release passed."
    skipped = "Skipping startup model self-check (--no-dry-run)."
    normal = rejected(live, "Invalid SONIC control socket path")
    assert passed in normal and skipped not in normal, normal
    fast = rejected(live + ["--no-dry-run", "--release-motion"], "Invalid SONIC control socket path")
    assert skipped in fast and passed not in fast, fast

    for other in ([], ["--check-only"], ["--shadow", *socket], run,
                  [*live, "--check-hardware-gate"], ["--check-only", *live]):
        rejected([*other, "--no-dry-run"], "--no-dry-run requires integrated hardware mode")

    for other in (["--shadow", *socket], [*live, "--domain", "1"],
                  [*live, "--check-hardware-gate"], ["--check-only", *live]):
        rejected([*other, "--release-motion"], "--release-motion requires live --run on domain 0")


if __name__ == "__main__":
    main()
