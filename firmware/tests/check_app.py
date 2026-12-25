"""Validate the actual BL702 app and the call sites that must survive optimization."""
from pathlib import Path
import re
import subprocess
import sys


def check_button_off(asm):
    # Flash is unavailable until reset. Check the linked code after LTO,
    # including any helper the compiler outlines from the sampling loop.
    functions = {}
    for block in asm.split("\n\n"):
        header, _, body = block.partition("\n")
        match = re.fullmatch(r"([0-9a-f]+) <([^>]+)>:", header)
        if match:
            functions[int(match[1], 16)] = (match[2], body)
    pending = [addr for addr, (name, _) in functions.items() if name == "off_loop"]
    if not pending or not all(re.search(r"\bwfi\b", functions[addr][1]) for addr in pending):
        raise SystemExit("BL702S button sleep loop or WFI missing")
    seen = set()
    while pending:
        addr = pending.pop()
        if addr in seen:
            continue
        seen.add(addr)
        name, body = functions[addr]
        if not 0x22014000 <= addr < 0x22030000:
            raise SystemExit(f"Button sleep calls {name} outside instruction RAM")
        # The SDK reads the boot header before it sends flash power-down.
        if name == "HBN_Power_Down_Flash":
            continue
        # XIP at 0x23000000..0x230fffff, either an address in objdump's
        # comments / branch operands or the upper 20 bits loaded by LUI.
        if re.search(r"(?:\b0x230[0-9a-f]{2}\b|\b230[0-9a-f]{5} <)", body):
            raise SystemExit(f"Button sleep has an XIP dependency in {name}")
        for target in re.findall(r"\b(?:jal|j)\s+([0-9a-f]+) <", body):
            dest = int(target, 16)
            if dest in functions:
                pending.append(dest)


def check(binary, role, board, objdump):
    image = Path(binary)
    size = image.stat().st_size
    if not 4096 < size <= 0x58000:
        raise SystemExit(f"{role} image of {size} bytes exceeds app slot bounds")
    payload = image.read_bytes()
    product = f"DangoFBT-{role.title()}"
    # The USB product is a complete string. The console banner continues with the version.
    for label in (product + "\0", f"{product} BL702 (SlimeVR Compatible) "):
        if label.encode() not in payload:
            raise SystemExit(f"Missing product identification in {image.name}: {label}")
    elf = image.with_suffix(".elf")
    asm = subprocess.check_output([objdump, "-d", elf], text=True)
    if role == "tracker" and board == "bl702s":
        check_button_off(asm)
    for symbol in ["bflb_flash_write", "bflb_flash_erase"] + (
        ["vqf_update_gyro", "vqf_update_accel", "filterVec", "__muldf3", "__subdf3", "vqf_quot", "__adddf3", "__truncdfsf2"] if role == "tracker" else []
    ):
        # LTO may emit multiple local clones. Each one must stay in instruction RAM.
        locations = re.findall(rf"^([0-9a-f]+) <{symbol}(?:\.[^>]+)?>:", asm, re.M)
        if not locations or not all(0x22014000 <= int(addr, 16) < 0x22030000 for addr in locations):
            raise SystemExit(f"{symbol} missing from instruction RAM")
    wrappers = ["interrupt_entry"]
    if role == "receiver" and board == "pcb2":
        wrappers.append("bflb_gpio_uart_init")
    for name in wrappers:
        if not re.search(rf"\b(?:jal|j)\s+[0-9a-f]+ <__wrap_{name}>", asm):
            raise SystemExit(f"No linked call to __wrap_{name}")
    if board == "pcb2" and re.search(r"\bjal\s+[0-9a-f]+ <bflb_gpio_uart_init>", asm):
        raise SystemExit("Direct UART initialization bypasses PCB2 TXEN guard")


if __name__ == "__main__":
    check(*sys.argv[1:])
