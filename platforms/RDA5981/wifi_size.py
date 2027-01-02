"""PR 2379 size experiments only. Run from the built SDK. Never flash these links."""
import hashlib
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

out = Path(sys.argv[1]).resolve()
out.mkdir(exist_ok=True)
lib = Path("wifi/lib/TOOLCHAIN_GCC_ARM/libwifi_sta_ap.a")
if hashlib.sha256(lib.read_bytes()).hexdigest() != "fbe49d32698f7e56ab47608e17b3b36ad22794b7fee1d8c357237a1ef6cabd3d":
    sys.exit("Unexpected radio library")
arm = "arm-none-eabi-"
run = subprocess.check_call
read = subprocess.check_output
dry = read(["make", "-n", "-W", lib, "APP_VERSION=rda-size", "OBK_VARIANT=0",
            "bin/app.elf"], text=True)
link = shlex.split(dry.splitlines()[-1])
assert link.count("-lwifi_sta_ap") == 1 and link[-2:] == ["-o", "bin/app.elf"]

# The measured ROM accepts state and one 64-byte block. SHA1 also needs
# 80 words of scratch. Preserve AAPCS stack alignment across that call.
for alg, code in {
    "md5": "ldr r3, =0x9205; bx r3",
    "sha1": """push {r4,lr}
        sub sp, #320
        mov r2, sp
        ldr r3, =0x8fb1
        blx r3
        add sp, #320
        pop {r4,pc}"""
}.items():
    obj = out / ("wpa_" + alg + ".o")
    obj.write_bytes(read([arm+"ar", "p", lib, obj.name]))
    asm = out / (alg + ".s")
    asm.write_text(".syntax unified\n.thumb\n.text\n" + code + "\n")
    stub = asm.with_suffix(".o")
    raw = asm.with_suffix(".bin")
    run([arm+"as", "-mcpu=cortex-m4", asm, "-o", stub])
    run([arm+"objcopy", "-O", "binary", "-j", ".text", stub, raw])
    # Only the section bytes are replaced. Original ELF symbol sizes are
    # stale, so measure the raw image and OTA, never nm's transform sizes.
    run([arm+"objcopy", "--strip-debug", "--update-section",
         f".text.{alg.upper()}Transform={raw}", obj])

members = read([arm+"ar", "t", lib], text=True).splitlines()
wps = [m for m in members if "wps" in m.lower()]
print("WPS members:", *wps)
rows = ["| Link only | app.bin | OTA |", "|---|---:|---:|"]
for name in ["control", "no-wps", "md5", "sha1", "both"]:
    archive = out / (name + ".a")
    shutil.copyfile(lib, archive)
    if name == "no-wps":
        run([arm+"ar", "d", archive, *wps])
    elif name != "control":
        for alg in (["md5", "sha1"] if name == "both" else [name]):
            run([arm+"ar", "rcs", archive, out / ("wpa_" + alg + ".o")])
    elf = archive.with_suffix(".elf")
    binary = archive.with_suffix(".bin")
    ota = archive.with_suffix(".img")
    args = link.copy()
    args[args.index("-lwifi_sta_ap")] = archive
    args[args.index("-Wl,-Map=build/output.map")] = "-Wl,-Map=" + str(archive.with_suffix(".map"))
    args[-1] = elf
    run(args)
    run([arm+"objcopy", "-O", "binary", "-S", elf, binary])
    run([sys.executable, "ota_lzma/ota_pack_image_lzma.py", binary, ota])
    rows.append(f"| {name} | {binary.stat().st_size} | {ota.stat().st_size} |")
    print(rows[-1], hashlib.sha256(binary.read_bytes()).hexdigest(), flush=True)
    if name == "no-wps":
        print("WPS byte-identical:", binary.read_bytes() == (out / "control.bin").read_bytes())
(out / "summary.md").write_text("\n".join(rows) + "\n")
