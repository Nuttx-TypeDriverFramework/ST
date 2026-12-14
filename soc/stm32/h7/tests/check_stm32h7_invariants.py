#!/usr/bin/env python3
"""Static invariant verification for STM32H7 native drivers and host tests.

Enforces:
  1. S4-BUG-8: Every `nxsem_init(<sem>, 0, 0)` under modules/ST/soc/stm32/h7/native/
     is paired with `nxsem_set_protocol(<sem>, SEM_PRIO_NONE)` within 15 lines.
  2. S3-BUG-1 / S4-BUG-4 / S4-BUG-5: Zero raw unchecked `nxmutex_lock(...)` calls
     (must check return value; never bare `nxmutex_lock(...);` or `(void)nxmutex_lock(...)`).
  3. Pure LF line endings (zero CR / `\\r` bytes) across native/ and tests/.
  4. Zero parent-relative `#include "../..."` or `..\\` across native/ and tests/.
  5. Zero `OS_TYPED_HOST_TEST` guards anywhere under modules/ST/soc/stm32/h7/native/.
"""

from __future__ import annotations

import pathlib
import re
import sys


RE_SEM_INIT_ZERO = re.compile(
    r"\bnxsem_init\s*\(\s*([^,]+?)\s*,\s*0u?\s*,\s*0u?\s*\)"
)
RE_MUTEX_LOCK = re.compile(r"\bnxmutex_lock\s*\(")
RE_MUTEX_CHECKED = re.compile(
    r"(?:=|\bif\s*\(|\bwhile\s*\(|\breturn\b)\s*[^;]*\bnxmutex_lock\s*\("
)
RE_MUTEX_VOID_CAST = re.compile(r"\(\s*void\s*\)\s*nxmutex_lock\s*\(")
RE_REL_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"][^>"]*\.\.[/\\]')
RE_HOST_TEST_GUARD = re.compile(r"\bOS_TYPED_HOST_TEST\b")


def strip_line_comment(line: str) -> str:
    idx = line.find("//")
    return line[:idx] if idx >= 0 else line


def check_file_common(path: pathlib.Path, errors: list[str]) -> list[str]:
    raw = path.read_bytes()
    if b"\r" in raw:
        errors.append(f"CRLF line ending found: {path}")

    text = raw.decode("utf-8", errors="replace")
    lines = text.splitlines()
    for lineno, line in enumerate(lines, 1):
        if RE_REL_INCLUDE.search(line):
            errors.append(f"Parent-relative #include forbidden: {path}:{lineno}: {line.strip()}")
    return lines


def main() -> int:
    tests_dir = pathlib.Path(__file__).resolve().parent
    h7_root = tests_dir.parent
    native_dir = h7_root / "native"

    if not native_dir.is_dir():
        print(f"ERROR: native dir not found: {native_dir}", file=sys.stderr)
        return 2

    errors: list[str] = []
    isr_sem_verified = 0
    mutex_calls_verified = 0
    native_c_count = 0

    for path in sorted(native_dir.rglob("*")):
        if path.suffix not in (".c", ".h"):
            continue

        lines = check_file_common(path, errors)
        for lineno, raw_line in enumerate(lines, 1):
            if RE_HOST_TEST_GUARD.search(raw_line):
                errors.append(
                    f"OS_TYPED_HOST_TEST forbidden in production native/: {path}:{lineno}: {raw_line.strip()}"
                )
        if path.suffix != ".c":
            continue

        native_c_count += 1
        for idx, raw_line in enumerate(lines):
            lineno = idx + 1
            code = strip_line_comment(raw_line)

            # Invariant 1 (S4-BUG-8): Every nxsem_init(<sem>, 0, 0) must pair with SEM_PRIO_NONE
            m = RE_SEM_INIT_ZERO.search(code)
            if m:
                sem_expr = re.sub(r"\s+", "", m.group(1))
                window = "\n".join(lines[idx : min(len(lines), idx + 16)])
                proto_re = re.compile(
                    r"\bnxsem_set_protocol\s*\(\s*"
                    + re.escape(sem_expr)
                    + r"\s*,\s*SEM_PRIO_NONE\s*\)"
                )
                if not proto_re.search(re.sub(r"[ \t]+", "", window)):
                    errors.append(
                        f"S4-BUG-8 violation: {path}:{lineno} initializes ISR-posted "
                        f"semaphore '{m.group(1).strip()}' without paired "
                        f"nxsem_set_protocol(..., SEM_PRIO_NONE)"
                    )
                else:
                    isr_sem_verified += 1

            # Invariant 2: Zero raw unchecked nxmutex_lock() calls
            if RE_MUTEX_LOCK.search(code):
                if RE_MUTEX_VOID_CAST.search(code) or not RE_MUTEX_CHECKED.search(code):
                    errors.append(
                        f"Unchecked nxmutex_lock() violation: {path}:{lineno}: {raw_line.strip()}"
                    )
                else:
                    mutex_calls_verified += 1

    # Also enforce pure LF and zero '../' across tests/ itself (.c, .h, .py)
    for path in sorted(tests_dir.rglob("*")):
        if path.suffix in (".c", ".h"):
            check_file_common(path, errors)
        elif path.suffix == ".py":
            if b"\r" in path.read_bytes():
                errors.append(f"CRLF line ending found: {path}")

    if native_c_count == 0:
        errors.append(f"No .c files scanned under {native_dir}")
    if isr_sem_verified < 5:
        errors.append(
            f"Expected >= 5 verified ISR-posted semaphores (S4-BUG-8), found {isr_sem_verified}"
        )

    if errors:
        for err in errors:
            print(f"FAIL: {err}", file=sys.stderr)
        return 1

    print(
        f"check_stm32h7_invariants: PASS "
        f"(scanned {native_c_count} native .c files, "
        f"{isr_sem_verified} ISR-posted SEM_PRIO_NONE semaphores, "
        f"{mutex_calls_verified} checked nxmutex_lock calls, "
        f"0 OS_TYPED_HOST_TEST in native/, 0 CRLF, 0 '../' includes)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
