"""CubeIDE의 종료 코드와 이번 빌드에서 생성한 ARM 실행 파일을 함께 확인한다."""
from pathlib import Path
import struct
import subprocess
import sys
import time


def signature(path):
    if path.is_symlink() or not path.is_file():
        return None
    info = path.stat()
    return info.st_ino, info.st_ctime_ns, info.st_mtime_ns


def arm_executable(data):
    if len(data) < 52 or data[:7] != b'\x7fELF\x01\x01\x01':
        return False
    kind, machine, version, entry, ph, sh, _, size, step, count, shstep, shcount, _ = (
        struct.unpack_from('<HHIIIIIHHHHHH', data, 16))
    if (kind, machine, version, size, step) != (2, 40, 1, 52, 32):
        return False
    if ph < size or ph + step * count > len(data):
        return False
    if shcount and (shstep != 40 or sh < size or sh + shstep * shcount > len(data)):
        return False
    executable = False
    for index in range(count):
        segment, offset, address, _, length, memory, flags, _ = struct.unpack_from(
            '<8I', data, ph + index * step)
        if offset + length > len(data):
            return False
        if segment == 1:  # PT_LOAD
            if length > memory:
                return False
            # Thumb 진입점은 주소의 하위 비트가 설정된다.
            if flags & 1 and address <= (entry & ~1) < address + length:
                executable = True
    return executable


def main(path, command):
    previous = signature(path)
    started = time.time_ns()
    status = subprocess.run(command).returncode
    if status:
        return status
    current = signature(path)
    if (not current or current == previous or not started <= current[2] <= time.time_ns()
            or not arm_executable(path.read_bytes()) or signature(path) != current):
        print(f'STM32 build did not produce a fresh ARM ELF: {path}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(Path(sys.argv[1]), sys.argv[2:]))
