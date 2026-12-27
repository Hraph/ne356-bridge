"""PlatformIO post-build script (extra_scripts = post:tools/post_build.py).

After firmware.bin is built, writes to dist/:
  ne356_ota.bin      the application image, for the OTA page
  ne356_factory.bin  bootloader + partitions + boot_app0 + application merged
                     into one image to flash at 0x0 (esptool-js in Chrome)

Image paths and offsets come from the SCons environment (FLASH_EXTRA_IMAGES,
ESP32_APP_OFFSET); esptool is the one of the PlatformIO package tool-esptoolpy.
"""
import os
import shutil
import subprocess

Import("env")  # noqa: F821


def _post(source, target, env):  # noqa: ARG001
    project = env.subst("$PROJECT_DIR")
    dist = os.path.join(project, "dist")
    os.makedirs(dist, exist_ok=True)
    app = env.subst("$BUILD_DIR/${PROGNAME}.bin")
    ota = os.path.join(dist, "ne356_ota.bin")
    factory = os.path.join(dist, "ne356_factory.bin")
    shutil.copyfile(app, ota)

    images = []
    for offset, path in env.get("FLASH_EXTRA_IMAGES", []):
        images += [env.subst(offset), env.subst(path)]
    images += [env.subst("$ESP32_APP_OFFSET"), app]
    for p in images[1::2]:
        if not os.path.isfile(p):
            raise SystemExit(f"post_build: missing image {p}")

    esptool = os.path.join(env.PioPlatform().get_package_dir("tool-esptoolpy"), "esptool.py")
    cmd = [
        env.subst("$PYTHONEXE"), esptool, "--chip", "esp32", "merge_bin", "-o", factory,
        "--flash_mode", "dio", "--flash_freq", "40m", "--flash_size", "4MB",
    ] + images
    print("post_build: " + " ".join(cmd))
    subprocess.run(cmd, check=True)
    print(f"post_build: {ota} ({os.path.getsize(ota)} B), {factory} ({os.path.getsize(factory)} B)")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", _post)  # noqa: F821
