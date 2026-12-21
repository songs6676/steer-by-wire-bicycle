"""Build/test/package locally. Does not open serial ports, flash, or control motors."""
from __future__ import annotations
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess

HERE = Path(__file__).resolve().parent
BOARD = HERE.parent
ROOT = BOARD.parent


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def find_program(name: str, bundle: str = "") -> Path:
    found = shutil.which(name)
    if found:
        return Path(found)
    if bundle:
        base = Path(os.environ.get("LOCALAPPDATA", "")) / "stm32cube/bundles" / bundle
        candidates = sorted(base.glob(f"*/bin/{name}"))
        if candidates:
            return candidates[-1]
    fallback = Path("C:/msys64/ucrt64/bin") / name
    if fallback.is_file():
        return fallback
    raise RuntimeError(f"Required program not found: {name}; add it to PATH")


def check_image(binary: Path, ihex: Path) -> dict:
    data = binary.read_bytes()
    assert 8 <= len(data) <= 256 * 1024
    msp, reset = struct.unpack_from("<II", data)
    assert msp == 0x2000C000 and reset & 1
    assert 0x08000000 <= (reset & ~1) < 0x08000000 + len(data)
    memory = {}
    upper = 0
    eof = False
    for line in ihex.read_text(encoding="ascii").splitlines():
        assert line.startswith(":")
        record = bytes.fromhex(line[1:])
        size, address, kind = record[0], int.from_bytes(record[1:3], "big"), record[3]
        assert len(record) == size + 5 and sum(record) % 256 == 0
        payload = record[4:-1]
        if kind == 4:
            upper = int.from_bytes(payload, "big") << 16
        elif kind == 0:
            for offset, byte in enumerate(payload):
                location = upper + address + offset
                assert 0x08000000 <= location < 0x08040000 and location not in memory
                memory[location] = byte
        elif kind == 1:
            eof = True
        else:
            assert kind == 5  # Start linear address.
    assert eof and min(memory) == 0x08000000
    assert max(memory) - 0x08000000 + 1 == len(data)
    # objcopy's default binary gap fill is zero.
    assert bytes(memory.get(0x08000000 + i, 0) for i in range(len(data))) == data
    return {"bytes": len(data), "flash_start": "0x08000000", "initial_sp": hex(msp), "reset": hex(reset)}


def main() -> None:
    cmake = find_program("cmake.exe", "cmake")
    arm = find_program("arm-none-eabi-gcc.exe", "gnu-tools-for-stm32")
    ninja = find_program("ninja.exe", "ninja")
    host = find_program("gcc.exe")
    env = os.environ.copy()
    env["PATH"] = os.pathsep.join([str(arm.parent), str(ninja.parent), str(host.parent), env.get("PATH", "")])
    release = ROOT / "output/firmware" / dt.datetime.now().strftime("integrated-latency-%Y%m%d-%H%M%S")
    release.mkdir(parents=True, exist_ok=False)
    log_lines: list[str] = []

    def run(args: list[object]) -> str:
        # MinGW's linker cannot reliably round-trip non-ASCII absolute paths.
        # The working directory is already ROOT; relative project arguments work.
        command = [str(x.relative_to(ROOT)) if isinstance(x, Path) and x.is_relative_to(ROOT)
                   else str(x) for x in args]
        result = subprocess.run(command, cwd=ROOT, env=env, capture_output=True, text=True, encoding="utf-8", errors="replace")
        output = result.stdout + result.stderr
        log_lines.extend([subprocess.list2cmdline(command), output])
        (release / "verification.log").write_text("\n".join(log_lines), encoding="utf-8")
        if result.returncode:
            raise RuntimeError(output)
        return output

    versions = {"arm": run([arm, "--version"]).splitlines()[0], "host": run([host, "--version"]).splitlines()[0]}
    tests = HERE / "tests"
    host_build = BOARD / "build-latency-host"
    host_build.mkdir(exist_ok=True)
    pure_sources = [HERE / "steering.c", HERE / "dm_protocol.c", BOARD / "Bringup/inputs_math.c"]
    flags = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-I", HERE, "-I", BOARD / "Bringup"]
    run([host, *flags, "-O2", tests / "control_test.c", *pure_sources, "-lm", "-o", host_build / "control_test.exe"])
    control_results = run([host_build / "control_test.exe"])
    run([host, *flags, "-O2", BOARD / "Bringup/tests/inputs_math_test.c", pure_sources[-1], "-o", host_build / "inputs_math_test.exe"])
    input_results = run([host_build / "inputs_math_test.exe"])
    for source in pure_sources:
        run([host, *flags, "-O0", "-fanalyzer", "-c", source, "-o", host_build / (source.stem + ".analysis.o")])
    artifacts = {}
    nm = arm.parent / "arm-none-eabi-nm.exe"
    for pins, directory in [("PA11_PA12", "build-pa11"), ("PB8_PB9", "build-pb8")]:
        build = BOARD / ("build-latency-" + directory)
        run([cmake, "-S", HERE, "-B", build, "-G", "Ninja", f"-DSTEER_CAN_PINS={pins}"])
        run([cmake, "--build", build])
        info = check_image(build / "bicycle_integrated.bin", build / "bicycle_integrated.hex")
        symbols = run([nm, "-g", build / "bicycle_integrated.elf"])
        assert "steering_tick" in symbols and "dm_torque_encode" in symbols and "RobotTask" not in symbols
        hashes = {}
        for suffix in ["elf", "hex", "bin"]:
            destination = release / f"bicycle_integrated_{pins}.{suffix}"
            shutil.copy2(build / f"bicycle_integrated.{suffix}", destination)
            hashes[destination.name] = sha(destination)
        artifacts[pins] = {**info, "sha256": hashes}
    # Check the existing Cube root entry also excludes the old auto-enable application.
    build = BOARD / "build-latency-root"
    run([cmake, "-S", BOARD, "-B", build, "-G", "Ninja",
         "-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake",
         "-DSTEER_CAN_PINS=PA11_PA12"])
    run([cmake, "--build", build])
    root_symbols = run([nm, "-g", build / "Integrated/bicycle_integrated.elf"])
    assert "RobotTask" not in root_symbols and "steering_tick" in root_symbols
    source_files = [*HERE.glob("*.c"), *HERE.glob("*.h"), HERE / "CMakeLists.txt", Path(__file__).resolve(),
                    tests / "control_test.c", BOARD / "CMakeLists.txt", BOARD / "Bringup/inputs_math.c",
                    BOARD / "Bringup/inputs_math.h", BOARD / "STM32F103xx_FLASH.ld"]
    for item in json.loads((HERE / "vendor-sources.json").read_text(encoding="utf-8")):
        assert sha(ROOT / item["path"]) == item["sha256"]
    manifest = {"created": dt.datetime.now().astimezone().isoformat(), "hardware_tested": False,
                "flashed": False, "purpose": "finite-time reference bench commissioning; hold-to-run; not riding firmware",
                "versions": versions, "artifacts": artifacts,
                "source_sha256": {str(p.relative_to(ROOT)): sha(p) for p in source_files},
                "verification": {"controller": control_results.splitlines(), "inputs": input_results.splitlines(),
                                 "gcc_analyzer": "passed for pure controller, protocol, inputs math",
                                 "arm_builds": "both CAN variants and root default passed with warnings as errors",
                                 "image_check": "vector addresses, HEX checksums, HEX/BIN parity; no legacy RobotTask"},
                "not_verified": ["physical CAN pin assignment and transceiver", "PC8/PC9 board key wiring",
                                 "physical stopping time and current/torque limits", "mechanical travel/gear ratio",
                                 "actual motor watchdog response", "IMU, physical emergency stop, battery monitoring"]}
    (release / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    shutil.copy2(HERE / "README.md", release / "README.md")
    print(control_results + input_results)
    print(f"PACKAGED: {release}\nNo hardware ports were opened.")


if __name__ == "__main__":
    main()
