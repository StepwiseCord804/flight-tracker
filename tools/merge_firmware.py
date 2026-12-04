# PlatformIO post-build step. Writes two files for browser flashing:
#   firmware/<env>.bin         full image (bootloader + partitions + app) at 0x0,
#                              for the first install - this wipes saved settings
#   firmware/<env>-update.bin  just the app, at 0x10000 - keeps WiFi and settings
Import("env")
import os
import shutil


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

    update = os.path.join(out_dir, env.subst("$PIOENV") + "-update.bin")
    shutil.copyfile(str(target[0]), update)
    print("Update image (flash at 0x10000, keeps settings): %s" % update)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_bin)
