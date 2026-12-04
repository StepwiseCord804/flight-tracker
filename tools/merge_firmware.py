# PlatformIO post-build step: combines bootloader, partition table and app into
# one image (firmware/<env>.bin) that can be flashed at address 0x0 from a
# browser-based flasher - no toolchain needed.
Import("env")
import os


def merge_bin(source, target, env):
    out_dir = os.path.join(env.subst("$PROJECT_DIR"), "firmware")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, env.subst("$PIOENV") + ".bin")

    images = []
    for offset, image in env.get("FLASH_EXTRA_IMAGES", []):
        images += [offset, env.subst(image)]
    images += [env.subst("$ESP32_APP_OFFSET"), str(target[0])]

    cmd = ['"$PYTHONEXE"', '"$OBJCOPY"', "--chip", "esp32", "merge_bin",
           "-o", '"%s"' % out, "--flash_mode", "dio", "--flash_freq", "40m",
           "--flash_size", "4MB"] + ['"%s"' % i for i in images]
    env.Execute(" ".join(cmd))
    print("Merged image for browser flashing: %s" % out)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_bin)
